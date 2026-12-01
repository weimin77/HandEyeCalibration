using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;

namespace HandEyeDesktop
{
    internal sealed class D405Camera : IDisposable
    {
        private Process worker;

        public string Description { get; private set; }
        public string SerialNumber { get; private set; }

        public bool Connected
        {
            get { return worker != null && !worker.HasExited; }
        }

        public D405Camera(string serial, int width, int height, int fps)
        {
            if (serial.IndexOfAny(new[] { '\t', '\r', '\n' }) >= 0)
                throw new ArgumentException("相机序列号包含无效字符。");
            var onlineDirectory = Path.Combine(Path.GetDirectoryName(typeof(D405Camera).Assembly.Location), "online");
            var executable = Path.Combine(onlineDirectory, "python", "python.exe");
            var script = Path.Combine(onlineDirectory, "camera_bridge.py");
            if (!File.Exists(executable) || !File.Exists(script))
                throw new FileNotFoundException("缺少在线采集运行时。请完整解压在线版 ZIP。");

            var start = new ProcessStartInfo(executable, "-X utf8 -B -u \"" + script + "\"")
            {
                WorkingDirectory = onlineDirectory, UseShellExecute = false, CreateNoWindow = true,
                RedirectStandardInput = true, RedirectStandardOutput = true, RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8, StandardErrorEncoding = Encoding.UTF8
            };
            worker = Process.Start(start);
            worker.BeginErrorReadLine();
            try
            {
                var opened = Exchange(string.Format(CultureInfo.InvariantCulture,
                    "OPEN\t{0}\t{1}\t{2}\t{3}", serial, width, height, fps), 15000).Split(new[] { '\t' }, 2);
                if (opened.Length != 2 || string.IsNullOrEmpty(opened[0]))
                    throw new IOException("D405 未返回序列号。");
                SerialNumber = opened[0];
                Description = opened[1];
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        public void SaveFrame(string path)
        {
            Exchange("FRAME\t" + Convert.ToBase64String(Encoding.UTF8.GetBytes(path)), 5000);
            if (!File.Exists(path))
                throw new IOException("采集进程未保存图像。");
        }

        public string SaveIntrinsics(string path)
        {
            return Exchange("INTRINSICS\t" + Convert.ToBase64String(Encoding.UTF8.GetBytes(path)), 5000);
        }

        private string Exchange(string request, int timeout)
        {
            if (!Connected)
                throw new IOException("D405 采集进程已退出，请重新连接。");
            worker.StandardInput.WriteLine(request);
            worker.StandardInput.Flush();
            var reply = worker.StandardOutput.ReadLineAsync();
            if (!reply.Wait(timeout))
            {
                if (!worker.HasExited)
                    worker.Kill();
                throw new IOException("D405 等待响应超时，请检查相机后重新连接。");
            }
            var line = reply.Result;
            if (line == "OK")
                return "";
            if (line != null && line.StartsWith("OK\t", StringComparison.Ordinal))
                return line.Substring(3);
            if (line != null && line.StartsWith("ERROR\t", StringComparison.Ordinal))
                throw new IOException(line.Substring(6));
            throw new IOException("D405 采集进程返回异常，请检查相机连接。");
        }

        public void Dispose()
        {
            if (worker == null)
                return;
            try
            {
                if (!worker.HasExited)
                {
                    try { worker.StandardInput.WriteLine("CLOSE"); worker.StandardInput.Flush(); }
                    catch (IOException) { }
                    if (!worker.WaitForExit(1500))
                        worker.Kill();
                }
            }
            finally
            {
                worker.Dispose();
                worker = null;
            }
        }
    }
}
