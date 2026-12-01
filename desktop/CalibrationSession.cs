using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;

namespace HandEyeDesktop
{
    internal sealed class Sample
    {
        public readonly string ImagePath;
        public readonly double[] Pose;

        public Sample(string imagePath, double[] pose)
        {
            ImagePath = imagePath;
            Pose = pose;
        }
    }

    internal sealed class CalibrationSettings
    {
        public bool EyeToHand, AxisAngle, Degrees, Optimize, Recalculate;
        public int Columns, Rows;
        public double SquareSize;
        public string Intrinsics;
    }

    internal sealed class CalibrationResult
    {
        public double[] Matrix, MaximumError, MeanError;
        public double Reprojection;
        public HashSet<int> ValidSamples;
        public string Error;
    }

    internal static class CalibrationSession
    {
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;
        private static readonly Regex NumberParts = new Regex("([0-9]+)");
        private static readonly Regex Whitespace = new Regex(@"\s+");
        private static readonly string[] ImageExtensions = { ".bmp", ".png", ".jpg", ".jpeg", ".tif", ".tiff" };
        private static readonly string ApplicationDirectory = Path.GetDirectoryName(typeof(CalibrationSession).Assembly.Location);

        public static string FindSampleDirectory(string relativePosePath)
        {
            for (var directory = new DirectoryInfo(ApplicationDirectory);
                 directory != null; directory = directory.Parent)
            {
                var candidate = Path.Combine(directory.FullName, "sample", "SampleData");
                if (File.Exists(Path.Combine(candidate, relativePosePath)))
                    return candidate;
            }
            return null;
        }

        public static string FindRunner()
        {
            var executable = "HandEyeCalibrationRunner.exe";
            var adjacent = Path.Combine(ApplicationDirectory, executable);
            if (File.Exists(adjacent))
                return adjacent;

            for (var directory = new DirectoryInfo(ApplicationDirectory); directory != null; directory = directory.Parent)
            {
                if (!File.Exists(Path.Combine(directory.FullName, "desktop", "Build-Desktop.ps1")))
                    continue;
                return new[] { "Release", "", "Debug" }
                    .Select(config => Path.Combine(directory.FullName, "build", "bin", config, executable))
                    .FirstOrDefault(File.Exists);
            }
            return null;
        }

        public static List<Sample> Load(string directory, string posePath)
        {
            var names = Directory.EnumerateFiles(directory)
                .Where(path => ImageExtensions.Contains(Path.GetExtension(path), StringComparer.OrdinalIgnoreCase))
                .ToList();
            names.Sort(CompareImageNames);

            var poses = new List<double[]>();
            var lineNumber = 0;
            foreach (var raw in File.ReadLines(posePath))
            {
                ++lineNumber;
                var line = raw.Trim();
                if (line.Length == 0 || line.StartsWith("#", StringComparison.Ordinal))
                    continue;

                var fields = line.Contains(",") ? line.Split(',').Select(value => value.Trim()).ToArray()
                                               : Whitespace.Split(line);
                if (poses.Count == 0 && fields.SequenceEqual(
                    new[] { "x", "y", "z", "rx", "ry", "rz" }, StringComparer.OrdinalIgnoreCase))
                    continue;

                var pose = new double[6];
                if (fields.Length != pose.Length)
                    throw new FormatException("位姿文件第 " + lineNumber + " 行需要 6 个值。");
                for (int i = 0; i < fields.Length; ++i)
                {
                    if (!double.TryParse(fields[i], NumberStyles.Float, Invariant, out pose[i]) ||
                        double.IsNaN(pose[i]) || double.IsInfinity(pose[i]))
                        throw new FormatException("位姿文件第 " + lineNumber + " 行第 " + (i + 1) + " 列需要有限数值。");
                }
                poses.Add(pose);
            }

            if (names.Count != poses.Count)
                throw new FormatException("发现 " + names.Count + " 张图像和 " + poses.Count + " 条位姿，数量需要一致。");
            if (names.Count < 3)
                throw new FormatException("至少需要 3 组图像与位姿。");
            return names.Select((path, index) => new Sample(path, poses[index])).ToList();
        }

        private static int CompareImageNames(string first, string second)
        {
            first = Path.GetFileName(first);
            second = Path.GetFileName(second);
            var left = NumberParts.Split(first);
            var right = NumberParts.Split(second);
            for (int i = 0; i < Math.Min(left.Length, right.Length); ++i)
            {
                int order;
                if (i % 2 == 1)
                {
                    var a = left[i].TrimStart('0');
                    var b = right[i].TrimStart('0');
                    order = a.Length.CompareTo(b.Length);
                    if (order == 0)
                        order = StringComparer.Ordinal.Compare(a, b);
                }
                else
                {
                    order = StringComparer.OrdinalIgnoreCase.Compare(left[i], right[i]);
                }
                if (order != 0)
                    return order;
            }
            var lengthOrder = left.Length.CompareTo(right.Length);
            return lengthOrder != 0 ? lengthOrder : StringComparer.Ordinal.Compare(first, second);
        }

        public static CalibrationResult Run(string runner, CalibrationSettings settings, IList<Sample> samples)
        {
            var startInfo = new ProcessStartInfo(runner)
            {
                WorkingDirectory = Path.GetDirectoryName(runner),
                CreateNoWindow = true,
                UseShellExecute = false,
                RedirectStandardInput = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            try
            {
                using (var process = Process.Start(startInfo))
                {
                    var stdout = process.StandardOutput.ReadToEndAsync();
                    var stderr = process.StandardError.ReadToEndAsync();
                    try
                    {
                        using (var input = new StreamWriter(process.StandardInput.BaseStream, new UTF8Encoding(false)))
                            WriteRequest(input, settings, samples);
                    }
                    catch (IOException)
                    {
                        // The runner can report a validation failure before reading all input.
                    }
                    process.WaitForExit();
                    return ReadResult(stdout.GetAwaiter().GetResult(), stderr.GetAwaiter().GetResult(),
                                      process.ExitCode, samples.Count);
                }
            }
            catch (Win32Exception error)
            {
                throw new InvalidOperationException("无法启动标定程序。请检查 C++ 标定程序和依赖 DLL。\n" + error.Message, error);
            }
        }

        private static void WriteRequest(TextWriter input, CalibrationSettings settings, IList<Sample> samples)
        {
            input.WriteLine(string.Format(Invariant, "{0} {1} {2} {3} {4} {5} {6:R} {7}",
                Convert.ToInt32(settings.EyeToHand), Convert.ToInt32(settings.AxisAngle),
                Convert.ToInt32(settings.Degrees), Convert.ToInt32(settings.Optimize),
                settings.Columns, settings.Rows, settings.SquareSize, Convert.ToInt32(settings.Recalculate)));
            input.WriteLine(settings.Intrinsics ?? "");
            input.WriteLine(samples.Count.ToString(Invariant));
            foreach (var sample in samples)
            {
                input.WriteLine(string.Join(" ", sample.Pose.Select(value => value.ToString("R", Invariant))));
                input.WriteLine(sample.ImagePath);
            }
        }

        private static CalibrationResult ReadResult(string stdout, string stderr, int exitCode, int sampleCount)
        {
            var result = new CalibrationResult();
            var hasReprojection = false;
            using (var reader = new StringReader(stdout))
            {
                string line;
                while ((line = reader.ReadLine()) != null)
                {
                    if (!line.StartsWith("HEC\t", StringComparison.Ordinal))
                        continue;
                    var fields = line.Split('\t');
                    var values = fields.Skip(2).ToArray();
                    switch (fields[1])
                    {
                        case "VALID":
                            result.ValidSamples = new HashSet<int>(values.Select(value => int.Parse(value, Invariant)));
                            if (result.ValidSamples.Any(index => index < 0 || index >= sampleCount))
                                throw new InvalidDataException("标定程序返回了无效的图像索引。");
                            break;
                        case "MATRIX":
                            result.Matrix = ParseValues(values, 16);
                            break;
                        case "MAX":
                            result.MaximumError = ParseValues(values, 6);
                            break;
                        case "MEAN":
                            result.MeanError = ParseValues(values, 6);
                            break;
                        case "REPROJECTION":
                            result.Reprojection = ParseValues(values, 1)[0];
                            hasReprojection = true;
                            break;
                        case "ERROR":
                            result.Error = string.Join(" ", values);
                            break;
                    }
                }
            }
            if (exitCode != 0 && string.IsNullOrWhiteSpace(result.Error))
            {
                var status = "标定程序异常退出（0x" + exitCode.ToString("X8", Invariant) + "）。";
                result.Error = string.IsNullOrWhiteSpace(stderr)
                    ? status + (exitCode == unchecked((int)0xC0000135) ? " 缺少 C++ 运行依赖 DLL。" : "")
                    : status + "\n" + stderr.Trim();
            }
            if (string.IsNullOrWhiteSpace(result.Error) &&
                (result.Matrix == null || result.MaximumError == null || result.MeanError == null ||
                 result.ValidSamples == null || result.ValidSamples.Count < 3 || !hasReprojection))
                result.Error = "标定程序返回的结果不完整。";
            return result;
        }

        private static double[] ParseValues(string[] values, int count)
        {
            if (values.Length != count)
                throw new InvalidDataException("标定程序返回的数值数量不正确。");
            var numbers = new double[count];
            for (int i = 0; i < count; ++i)
            {
                if (!double.TryParse(values[i], NumberStyles.Float, Invariant, out numbers[i]) ||
                    double.IsNaN(numbers[i]) || double.IsInfinity(numbers[i]))
                    throw new InvalidDataException("标定结果包含无效数值，请检查位姿配对及姿态变化。");
            }
            return numbers;
        }

        public static string FormatMatrix(double[] matrix, string separator = "\t")
        {
            return string.Join(Environment.NewLine, Enumerable.Range(0, 4).Select(row =>
                string.Join(separator, matrix.Skip(row * 4).Take(4).Select(value => value.ToString("G17", Invariant)))));
        }

        public static void SaveMatrix(string path, double[] matrix)
        {
            var extension = Path.GetExtension(path);
            if (string.Equals(extension, ".txt", StringComparison.OrdinalIgnoreCase))
            {
                File.WriteAllText(path, FormatMatrix(matrix, " ") + Environment.NewLine, Encoding.ASCII);
                return;
            }
            if (string.Equals(extension, ".dat", StringComparison.OrdinalIgnoreCase))
            {
                using (var writer = new BinaryWriter(File.Create(path)))
                    foreach (var value in matrix)
                        writer.Write(value);
                return;
            }
            if (!string.Equals(extension, ".ini", StringComparison.OrdinalIgnoreCase))
                throw new ArgumentException("文件扩展名需要为 .ini、.dat 或 .txt。");

            using (var writer = new StreamWriter(path, false, Encoding.ASCII))
            {
                writer.WriteLine("[Matrix]");
                for (int index = 0; index < matrix.Length; ++index)
                    writer.WriteLine("Element{0}{1}={2}", index / 4, index % 4, matrix[index].ToString("F6", Invariant));
            }
        }
    }
}
