# 手眼标定桌面工具

Windows x64 界面通过独立进程调用本项目的 C++ 标定算法，支持眼在手上和眼在手外。

## 快速开始

运行环境为 64 位 Windows 10／11 和 .NET Framework 4.8 或更高版本。 [Microsoft 运行环境说明](https://learn.microsoft.com/dotnet/framework/get-started/system-requirements)

1. 将 ZIP 完整解压到本地文件夹。标定程序和运行时 DLL 与桌面程序位于同一目录。
2. 双击 `HandEyeCalibration.Desktop.exe`。
3. 点击 **载入示例**，选择 **眼在手上** 或 **眼在手外**，再点击 **开始标定**。完成后，在 **标定结果** 区查看矩阵及误差。
4. 使用自己的数据时，在界面选择图像目录和 TXT／CSV 位姿文件，核对配对后按下文设置棋盘格和标定模式。

两套示例各有 15 组图像与位姿，均预设 **11 列 × 8 行**内角点和 **20 mm** 方格边长。眼在手上示例从棋盘图像重算内参，眼在手外示例读取随包的 `intrinsics.yml`。 [眼在手上示例位姿](sample/SampleData/EyeInHand/pose_log.txt) · [眼在手外示例位姿](sample/SampleData/pose.txt)

## 手眼标定步骤

### 1. 安装相机和棋盘格

| 安装方式 | 相机安装 | 棋盘格安装 | 输出矩阵方向 |
| --- | --- | --- | --- |
| 眼在手上（Eye-in-Hand） | 刚性固定在机器人末端，随末端运动 | 固定在工作台或其他静止位置 | 相机 → 机器人末端 |
| 眼在手外（Eye-to-Hand） | 固定在静止支架上 | 刚性固定在机器人末端，随末端运动 | 相机 → 机器人基座 |

数出棋盘格的横向和纵向**内角点**，并测量一个方格的实际边长（mm）。例如，12 列 × 9 行方格对应 11 列 × 8 行内角点。采集各组数据时，保持相机和棋盘格与各自支架连接牢固，并使用相同的相机焦距设置和图像分辨率。 [OpenCV 手眼标定说明](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)

### 2. 采集并整理图像与位姿

1. 将机器人移动到第一个采集姿态，停稳后保存一张能看清完整棋盘格的图像，同时记录该姿态的**机器人末端相对于基座的位姿**。每组数据使用相同的基座坐标系和末端坐标系（如控制器选定的 TCP）。
2. 继续采集多个姿态，同时改变位置和朝向。让棋盘格以不同的倾角出现在画面的不同区域，并让机器人绕不同方向的轴转动。程序至少需要 3 组检出角点的样本，实际采集时可从约 15 组开始。 [OpenCV 对采样姿态的要求](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
3. 将图像放在同一目录，按采集顺序命名，例如 `img_001.png`、`img_002.png`、`img_003.png`。程序读取所选目录当前层的 BMP、PNG、JPEG、TIFF，按文件名自然排序，例如 `img_2.png` 排在 `img_10.png` 之前。所有图像尺寸须一致。
4. 把位姿按排序后的图像顺序写入同一个 TXT 或 CSV。第一条位姿配第一张图、第二条配第二张图，以此类推。有效位姿记录数须与图像数相等。

每条位姿依次写 `x y z rx ry rz`，其中 `x y z` 是毫米。数值可用空格、Tab 或逗号分隔，小数点使用 `.`。支持可选表头 `x,y,z,rx,ry,rz` 和以 `#` 开头的注释。

下面三条记录依次配对 `calib_001.bmp`、`calib_002.bmp`、`calib_003.bmp`。 [查看完整示例位姿文件](sample/SampleData/pose.txt)

```text
-902.265 100.337 94.905 4.182 -12.311 -3.993
-889.446 13.769 67.790 30.839 -17.665 12.509
-872.795 197.700 75.552 -26.329 -15.693 -23.285
```

### 3. 导入数据和设置参数

1. 点击 **标定图像目录** 和 **机械臂位姿 TXT / CSV** 旁的 **浏览**，分别选择采集目录和位姿文件。在 **样本配对** 表中选中记录，预览图像并核对文件名与对应的六个数值。
2. 按实际安装方式选择 **眼在手上** 或 **眼在手外**。按控制器导出的格式选择 **旋转表示** 和 **角度单位**。**XYZ 欧拉角** 使用 `R = Rz(rz) × Ry(ry) × Rx(rx)`。**轴角（旋转向量）** 的 `rx ry rz` 是旋转向量的三个分量，其模长是旋转角。输入单位选择 **角度（°）** 或 **弧度（rad）**。
3. 在 **棋盘格内角点与方格尺寸** 中填入 **横向列数**、**纵向行数** 和 **单格边长（mm）**。
4. 在 **相机内参** 中，选择 **读取已有内参** 并浏览到对应相机和图像分辨率的 YAML 文件，或选择 **从棋盘图像重算内参**，用本次采集的图像计算内参。

使用已有内参时，在 YAML 中填写两个 `!!opencv-matrix`。内参的四个像素量分别是水平焦距 `fx`、竖直焦距 `fy` 和主点坐标 `cx`、`cy`。 [查看示例 YAML](sample/SampleData/intrinsics.yml)

| YAML 字段 | 矩阵尺寸 | `data` 填写顺序 |
| --- | --- | --- |
| `cameraIntrinsics` | 3×3 | `[fx, 0, cx, 0, fy, cy, 0, 0, 1]` |
| `cameraDistCoeffs` | 5×1 或 1×5 | `[k1, k2, p1, p2, k3]`，其中 `k` 为径向畸变，`p` 为切向畸变 |

### 4. 运行标定并检查结果

1. 点击 **开始标定**。标定结束后，配对表的 **角点** 列会标记 **已使用** 和 **未检出**。若有效组数过少，先核对棋盘格内角点行列数，再补拍棋盘完整、清晰的图像及对应位姿。
2. 查看 **平均重投影误差**（px）以及各轴的 **最大**、**平均** 误差。平移误差以毫米显示，转角误差以度显示。若结果偏大，逐项核对图像和位姿的配对顺序、旋转表示和单位、方格边长、内参以及采集时的固定方式。
3. 确认结果区的输出方向与使用场景一致。若有实测参考点，可取一组独立姿态，把该点的相机坐标用标定矩阵变换到末端或基座坐标系，再与参考坐标比较，按任务容差判断是否可用。

每个旋转轴的最大误差取样本间最短角差的最大值，平均误差取各样本到该轴圆周均值的平均绝对角差。例如，`179.9°` 与 `−179.9°` 的最短角差是 `0.2°`。

### 5. 导出 4×4 矩阵

点击 **导出矩阵**，在保存对话框选择 **文本矩阵 (*.txt)**、**INI 矩阵 (*.ini)** 或 **二进制矩阵 (*.dat)**。也可以点击 **复制矩阵**。

TXT 文件按显示顺序保存四行四列，同一行的相邻元素用一个空格分隔。左上 3×3 是旋转矩阵，最后一列前三项 `tx`、`ty`、`tz` 是平移量（mm）。

```text
r11 r12 r13 tx
r21 r22 r23 ty
r31 r32 r33 tz
0 0 0 1
```

INI 和 DAT 兼容 SDK。DAT 按行保存 16 个双精度数值，共 128 字节。

## 在线采集与标定

在线版包含独立的采集窗口。机械臂使用 myCobot Pro 630 的 RoboFlow TCP 接口，默认端口为 `5001`。RealSense D405 通过 USB 接到运行桌面程序的 Windows 电脑。在线 ZIP 自带相机运行时。 [Pro 630 TCP 接口](https://docs.elephantrobotics.com/docs/pro630-en/6-SDKDevelopment/python/Socket_API_EN.html) · [RealSense SDK](https://github.com/realsenseai/librealsense)

1. 按安装方式固定棋盘格和相机，在 RoboFlow 上启用 TCP 服务。点动前请在控制器上完成上电和启用，确认作业区留有移动空间，并保持实体急停可用。
2. 启动在线版，点击 **在线采集**。填写控制器 IPv4 和端口，选择 D405 彩色图像分辨率。连接多台 D405 时填写目标相机的序列号。选择保存目录并点击 **连接设备**。
3. 选择 J1～J6 中的一轴，设置步长（0.5°～5°）和控制器速度值，再点击 **− 单步** 或 **+ 单步**。也可以在控制器上移动机械臂。**停止运动** 向控制器发送软件停止指令。点击 **刷新预览** 检查棋盘格是否完整入镜。
4. 待机械臂停稳后点击 **记录点位**。程序在拍照前后分别读取末端位姿并检查运动状态，两次读数的平移差超过 0.5 mm 或任一角度差超过 0.2° 时，请停稳后重拍。每组图像和位姿保存在保存目录下以 `HandEye-` 开头的会话文件夹中。
5. 采集多个不同位置和朝向后，点击 **导入本次采集**。程序会整理出 `dataset/images` 和 `dataset/pose.txt`，并载入标定主界面。导入预设 XYZ 欧拉角（度）和从棋盘图像重算内参。核对实际安装方式、棋盘格尺寸及控制器的末端坐标设置后，点击 **开始标定**。

### 导出 D405 内参

选择与标定图像一致的彩色流分辨率，点击 **导出 D405 内参**。只接 USB 相机时也可导出。回到标定主界面后，在 **读取已有内参** 中选择导出的 YAML，其字段为 `cameraIntrinsics` 和 `cameraDistCoeffs`。

对于反向 Brown–Conrady 模型，程序根据 RealSense SDK 的像素映射拟合 OpenCV 正向五项畸变参数。YAML 注释记录分辨率和模型转换的采样最大偏差。偏差超过 0.5 px 时可使用 **从棋盘图像重算内参**。 [RealSense 畸变模型说明](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)

## 构建

需要 Windows x64、CMake、C++17 编译器、.NET Framework 4.8 以及 OpenCV、Eigen、Ceres。

如果使用原项目的 OpenCV 4.10 和 Ceres 目录结构，在项目目录运行以下命令。将路径替换成本机实际目录。

```powershell
cmake -S . -B build/msvc -A x64 `
  -DOPENCV=D:/Proj/3rdParty/opencv410/build `
  -DEIGEN=D:/Proj/3rdParty/Eigen/eigen3 `
  -DCERES=D:/Proj/3rdParty/Ceres
cmake --build build/msvc --config Release --target HandEyeCalibrationDesktop
.\build\msvc\bin\Release\HandEyeCalibration.Desktop.exe
```

对于提供 CMake 包配置的依赖，设置 `CMAKE_PREFIX_PATH`（或依赖管理器的 `CMAKE_TOOLCHAIN_FILE`），省略上述三个旧目录参数。使用不同编译器或依赖时选择新的构建目录。运行时依赖 DLL 可放在程序目录或加入 `PATH`。

仅编译界面可以运行以下命令。界面会在同目录或仓库默认 CMake 输出目录查找 `HandEyeCalibrationRunner.exe`。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\desktop\Build-Desktop.ps1
.\build\desktop\HandEyeCalibration.Desktop.exe
```

## 打包

使用本机 MSYS2 UCRT64 的 Release 构建时，在项目目录执行以下命令。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\desktop\Package-Desktop.ps1
```

压缩包位于 `build/dist/HandEyeCalibration-win-x64.zip`。解压后，可按同目录 `README.md` 的快速开始步骤运行程序。

如果使用其他 MSYS2 UCRT64 构建目录，可用 `-BinaryDirectory` 指定界面程序和标定程序所在目录，并用 `-MsysRoot` 指定构建时使用的 MSYS2 根目录。首次打包如果无法访问 Ceres 官网仓库，可用 `-CeresLicensePath` 指定与所用版本对应的 LICENSE 文件。

包内的 `third-party` 目录包含依赖许可证，`third-party/packages.csv` 列出 DLL 对应的软件包版本、许可及源码归档链接。对外分发前，按所含依赖的许可条款准备分发材料。当前 MSYS2 构建包含 JBIG-KIT 和 SuiteSparse 等带有 GPL／LGPL 条款的组件。 [JBIG-KIT 包信息](https://packages.msys2.org/packages/mingw-w64-ucrt-x86_64-jbigkit) · [SuiteSparse 包信息](https://packages.msys2.org/packages/mingw-w64-ucrt-x86_64-suitesparse)

使用 MSYS2 UCRT64 编译好算法后，可单独生成在线 ZIP。首次运行会从 Python 官网和 PyPI 获取运行时，并校验下载文件。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\desktop\Build-Online.ps1
```

在线压缩包位于 `build/dist/HandEyeCalibration-online-win-x64.zip`，离线压缩包位于 `build/dist/HandEyeCalibration-win-x64.zip`。

