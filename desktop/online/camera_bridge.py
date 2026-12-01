"""Single-camera RealSense worker. Commands and responses use UTF-8 lines."""
import base64
import math
import struct
import sys
from tempfile import NamedTemporaryFile
from pathlib import Path


def write_bmp(frame, target):
    width, height = frame.get_width(), frame.get_height()
    stride = frame.get_stride_in_bytes()
    row_bytes = width * 3
    if frame.get_bytes_per_pixel() != 3 or stride < row_bytes:
        raise ValueError("彩色帧格式不是 BGR8。")
    pixels = bytes(frame.get_data())
    if len(pixels) == row_bytes * height:
        stride = row_bytes
    if len(pixels) != stride * height:
        raise ValueError("彩色帧长度与图像尺寸不符。")
    padding = b"\0" * (-row_bytes % 4)
    image_bytes = (row_bytes + len(padding)) * height
    with open(target, "xb") as output:
        output.write(struct.pack("<2sIHHI", b"BM", 54 + image_bytes, 0, 0, 54))
        output.write(struct.pack("<IiiHHIIiiII", 40, width, -height, 1, 24,
                                 0, image_bytes, 0, 0, 0, 0))
        for offset in range(0, len(pixels), stride):
            output.write(pixels[offset:offset + row_bytes])
            output.write(padding)


def fit_opencv_distortion(rs, intrinsics):
    """Fit OpenCV's forward Brown-Conrady polynomial to the SDK mapping."""
    def samples(count):
        for row in range(count):
            for col in range(count):
                u = col * (intrinsics.width - 1) / (count - 1)
                v = row * (intrinsics.height - 1) / (count - 1)
                x, y, z = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], 1.0)
                x, y = x / z, y / z
                r2 = x*x + y*y
                yield ([x*r2, x*r2**2, 2*x*y, r2 + 2*x*x, x*r2**3],
                       (u - intrinsics.ppx) / intrinsics.fx - x, intrinsics.fx)
                yield ([y*r2, y*r2**2, r2 + 2*y*y, 2*x*y, y*r2**3],
                       (v - intrinsics.ppy) / intrinsics.fy - y, intrinsics.fy)

    system = [[0.0] * 6 for _ in range(5)]
    for terms, offset, focal in samples(25):
        for i, a in enumerate(terms):
            for j, b in enumerate(terms + [offset]):
                system[i][j] += a * b * focal**2
    for i in range(5):
        pivot = max(range(i, 5), key=lambda row: abs(system[row][i]))
        system[i], system[pivot] = system[pivot], system[i]
        diagonal = system[i][i]
        if abs(diagonal) < 1e-12:
            raise ValueError("无法将 D405 的畸变转换为 OpenCV 模型。")
        system[i] = [value / diagonal for value in system[i]]
        for row in range(5):
            if row != i:
                multiplier = system[row][i]
                system[row] = [a - multiplier * b for a, b in zip(system[row], system[i])]
    coefficients = [row[-1] for row in system]
    errors = [(sum(a*b for a, b in zip(terms, coefficients)) - offset) * focal
              for terms, offset, focal in samples(41)]
    maximum = max(math.hypot(x, y) for x, y in zip(errors[::2], errors[1::2]))
    if not math.isfinite(maximum) or maximum > 0.5:
        raise ValueError(f"当前畸变转换的最大偏差为 {maximum:.3f} px，请使用棋盘图像重算内参。")
    return coefficients, maximum


def export_intrinsics(rs, stream_profile, target):
    intrinsics = stream_profile.as_video_stream_profile().get_intrinsics()
    focal = [intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy]
    if not all(math.isfinite(value) for value in focal) or min(focal[:2]) <= 0:
        raise ValueError("D405 返回了无效的彩色流内参。")
    model = intrinsics.model
    maximum = None
    if model == rs.distortion.none:
        coefficients = [0.0] * 5
    elif model == rs.distortion.brown_conrady:
        coefficients = list(intrinsics.coeffs)
    elif model == rs.distortion.inverse_brown_conrady:
        coefficients, maximum = fit_opencv_distortion(rs, intrinsics)
    else:
        raise ValueError(f"D405 当前畸变模型 {model} 无法导出为五项 OpenCV 畸变参数，请用棋盘图像重算内参。")
    if not all(math.isfinite(value) for value in coefficients):
        raise ValueError("D405 返回了无效的畸变参数。")

    fx, fy, cx, cy = focal
    def matrix(name, rows, cols, values):
        data = ", ".join(format(value, ".17g") for value in values)
        return f"{name}: !!opencv-matrix\n   rows: {rows}\n   cols: {cols}\n   dt: d\n   data: [ {data} ]\n"

    text = "%YAML:1.0\n---\n"
    text += f"# D405 BGR8 {intrinsics.width}x{intrinsics.height} @ {stream_profile.fps()} FPS\n"
    if maximum is not None:
        text += f"# Converted from inverse Brown-Conrady; max sampled model deviation {maximum:.4f} px\n"
    text += matrix("cameraIntrinsics", 3, 3, [fx, 0, cx, 0, fy, cy, 0, 0, 1])
    text += matrix("cameraDistCoeffs", 5, 1, coefficients)
    pending = None
    try:
        with NamedTemporaryFile(mode="w", encoding="ascii", dir=target.parent, delete=False) as output:
            pending = Path(output.name)
            output.write(text)
        pending.replace(target)
    finally:
        if pending is not None:
            pending.unlink(missing_ok=True)
    return "" if maximum is None else f"畸变模型转换采样最大偏差 {maximum:.3f} px"


def run():
    import pyrealsense2 as rs

    pipeline = None
    try:
        for request in sys.stdin:
            fields = request.rstrip("\r\n").split("\t")
            try:
                if fields[0] == "OPEN" and len(fields) == 5 and pipeline is None:
                    serial, width, height, fps = fields[1], *map(int, fields[2:])
                    context = rs.context('{"inherit":false,"dds":{"enabled":false}}')
                    cameras = [device for device in context.query_devices()
                               if "D405" in device.get_info(rs.camera_info.name)
                               and (not serial or serial == device.get_info(rs.camera_info.serial_number))]
                    if len(cameras) != 1:
                        raise RuntimeError("未找到指定的 D405。" if not cameras else "检测到多台 D405，请填写序列号。")
                    device = cameras[0]
                    serial = device.get_info(rs.camera_info.serial_number)
                    config = rs.config()
                    config.enable_device(serial)
                    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
                    opened = rs.pipeline(context)
                    profile = opened.start(config)
                    pipeline = opened
                    for _ in range(4):
                        pipeline.wait_for_frames(2000)
                    print(f"OK\t{serial}\tD405 {serial} · {width}×{height} · {fps} FPS", flush=True)
                elif fields[0] == "FRAME" and len(fields) == 2 and pipeline is not None:
                    target = Path(base64.b64decode(fields[1], validate=True).decode("utf-8"))
                    pipeline.poll_for_frames()
                    frame = pipeline.wait_for_frames(2000).get_color_frame()
                    if not frame:
                        raise RuntimeError("D405 未返回彩色帧。")
                    write_bmp(frame, target)
                    print("OK", flush=True)
                elif fields[0] == "INTRINSICS" and len(fields) == 2 and pipeline is not None:
                    target = Path(base64.b64decode(fields[1], validate=True).decode("utf-8"))
                    details = export_intrinsics(rs, profile.get_stream(rs.stream.color), target)
                    print("OK\t" + details, flush=True)
                elif fields == ["CLOSE"]:
                    break
                else:
                    raise ValueError("无效的相机采集命令。")
            except Exception as error:
                report_error(error)
    finally:
        if pipeline is not None:
            pipeline.stop()


def report_error(error):
    print("ERROR\t" + str(error).replace("\r", " ").replace("\n", " ").replace("\t", " "), flush=True)


if __name__ == "__main__":
    try:
        run()
    except Exception as error:
        report_error(error)
