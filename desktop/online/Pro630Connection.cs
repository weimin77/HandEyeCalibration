using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace HandEyeDesktop
{
    internal sealed class Pro630Connection : IDisposable
    {
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;
        private static readonly double[] Minimum = { -180, -270, -150, -260, -168, -174 };
        private static readonly double[] Maximum = { 180, 90, 150, 80, 168, 174 };
        private static readonly double[] InvalidPose = { -1, -2, -3, -4, -1, -1 };
        private readonly object wire = new object();
        private volatile TcpClient socket;

        public Pro630Connection(string address, int port)
        {
            IPAddress ip;
            if (!IPAddress.TryParse(address, out ip) || ip.AddressFamily != AddressFamily.InterNetwork)
                throw new ArgumentException("请输入控制器的 IPv4 地址。");

            socket = new TcpClient(AddressFamily.InterNetwork)
            {
                NoDelay = true, ReceiveTimeout = 2000, SendTimeout = 2000
            };
            try
            {
                var pending = socket.BeginConnect(ip, port, null, null);
                using (var finished = pending.AsyncWaitHandle)
                {
                    if (!finished.WaitOne(3000))
                        throw new IOException("控制器连接超时，请检查 IP、端口及 RoboFlow TCP 服务。");
                    socket.EndConnect(pending);
                }
                ReadVector("get_angles");
                ReadPose();
                IsMoving();
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        public bool Connected
        {
            get { return socket != null; }
        }

        public double[] ReadPose()
        {
            return ReadVector("get_coords");
        }

        public bool IsMoving()
        {
            return ReadFlag("check_running");
        }

        public void Stop()
        {
            Acknowledge("task_stop", "", CancellationToken.None);
        }

        public double[] StepJoint(int joint, double increment, int speed, CancellationToken cancel)
        {
            if (joint < 0 || joint >= Minimum.Length || Math.Abs(increment) < 0.5 || Math.Abs(increment) > 5
                || double.IsNaN(increment) || speed < 20 || speed > 300)
                throw new ArgumentOutOfRangeException("increment", "点动参数超出范围。");
            if (!ReadFlag("state_check"))
                throw new InvalidOperationException("请先在控制器上确认机器人已上电并启用。");

            var angles = ReadVector("get_angles");
            var target = angles[joint] + increment;
            if (target < Minimum[joint] || target > Maximum[joint])
                throw new InvalidOperationException("本次点动将超过 Pro 630 的关节软限位。");
            if (IsMoving())
                throw new InvalidOperationException("机械臂正在运动，请等它停稳后再点动。");

            var parameters = string.Format(Invariant, "J{0},{1:F3},{2}", joint + 1, target, speed);
            Acknowledge("set_angle", parameters, cancel);
            var elapsed = Stopwatch.StartNew();
            while (elapsed.ElapsedMilliseconds < 8000)
            {
                if (cancel.WaitHandle.WaitOne(150))
                    cancel.ThrowIfCancellationRequested();
                if (!IsMoving() && Math.Abs(ReadVector("get_angles")[joint] - target) <= 0.25)
                    return ReadPose();
            }
            cancel.ThrowIfCancellationRequested();
            Stop();
            throw new InvalidOperationException("点动到位超时，已发送停止指令。请在控制器上确认状态。");
        }

        private bool ReadFlag(string operation)
        {
            var response = Request(operation, "", CancellationToken.None);
            if (response == "0" || response == "1")
                return response == "1";
            throw new IOException(operation + " 返回无效状态：" + response);
        }

        private double[] ReadVector(string operation)
        {
            var response = Request(operation, "", CancellationToken.None);
            if (!response.StartsWith("[", StringComparison.Ordinal) || !response.EndsWith("]", StringComparison.Ordinal))
                throw new IOException(operation + " 返回无效数据：" + response);
            var parts = response.Substring(1, response.Length - 2).Split(',');
            var values = new double[6];
            if (parts.Length != values.Length)
                throw new IOException(operation + " 返回无效数据：" + response);
            for (int i = 0; i < values.Length; ++i)
            {
                if (!double.TryParse(parts[i], NumberStyles.Float, Invariant, out values[i]) ||
                    double.IsNaN(values[i]) || double.IsInfinity(values[i]))
                    throw new IOException(operation + " 返回无效数值。");
            }
            if (values.SequenceEqual(InvalidPose))
                throw new IOException("控制器返回无效位姿，请检查机器人状态。");
            return values;
        }

        private void Acknowledge(string operation, string parameters, CancellationToken cancel)
        {
            var response = Request(operation, parameters, cancel);
            if (!string.Equals(response.Trim('[', ']'), "ok", StringComparison.OrdinalIgnoreCase))
                throw new IOException(operation + " 未获控制器确认：" + response);
        }

        private string Request(string operation, string parameters, CancellationToken cancel)
        {
            // A stop may interleave between commands, but only one reply is read at a time.
            lock (wire)
            {
                cancel.ThrowIfCancellationRequested();
                if (socket == null)
                    throw new IOException("机械臂连接已断开，请重新连接。");
                try
                {
                    var stream = socket.GetStream();
                    var command = Encoding.ASCII.GetBytes(operation + "(" + parameters + ")\n");
                    stream.Write(command, 0, command.Length);
                    var prefix = operation + ":";
                    var response = new StringBuilder();
                    var buffer = new byte[512];
                    var elapsed = Stopwatch.StartNew();
                    while (response.Length < 4096 && elapsed.ElapsedMilliseconds < 2200)
                    {
                        var count = stream.Read(buffer, 0, buffer.Length);
                        if (count == 0)
                            break;
                        response.Append(Encoding.UTF8.GetString(buffer, 0, count));
                        var text = response.ToString().TrimStart();
                        if (text.Length < prefix.Length)
                            continue;
                        if (!text.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                            throw new IOException("控制器回复与请求不匹配：" + text.Trim());
                        var payload = text.Substring(prefix.Length).Trim();
                        if (payload.Length != 0 && (!payload.StartsWith("[") || payload.EndsWith("]")))
                            return payload;
                    }
                    throw new IOException("控制器回复超时或不完整。");
                }
                catch (IOException error)
                {
                    Dispose();
                    throw new IOException("与 Pro 630 的通信中断，请在控制器上确认状态后重新连接。\n" + error.Message, error);
                }
            }
        }

        public void Dispose()
        {
            lock (wire)
            {
                if (socket != null)
                {
                    socket.Close();
                    socket = null;
                }
            }
        }
    }
}
