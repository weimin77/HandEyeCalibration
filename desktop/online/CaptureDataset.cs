using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace HandEyeDesktop
{
    internal sealed class CaptureDataset
    {
        public readonly string DirectoryPath;
        private readonly List<Sample> samples = new List<Sample>();

        public CaptureDataset(string parent)
        {
            var name = "HandEye-" + DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture)
                + "-" + Guid.NewGuid().ToString("N").Substring(0, 8);
            DirectoryPath = Directory.CreateDirectory(Path.Combine(parent, name)).FullName;
        }

        public int Count { get { return samples.Count; } }

        public Sample Capture(Pro630Connection robot, D405Camera camera)
        {
            if (robot.IsMoving())
                throw new InvalidOperationException("请等机械臂停稳后再记录点位。");
            var before = robot.ReadPose();
            var pending = CreatePendingDirectory();
            try
            {
                var image = Path.Combine(pending, "image.bmp");
                camera.SaveFrame(image);
                var after = robot.ReadPose();
                if (robot.IsMoving() || !PoseIsStable(before, after))
                    throw new InvalidOperationException("拍照期间检测到末端位姿变化，请停稳后重新记录。");

                File.WriteAllLines(Path.Combine(pending, "pose.txt"), new[] { FormatPose(before) }, Encoding.ASCII);
                var destination = Path.Combine(DirectoryPath, (Count + 1).ToString("D6", CultureInfo.InvariantCulture));
                Directory.Move(pending, destination);
                var recorded = new Sample(Path.Combine(destination, "image.bmp"), before);
                samples.Add(recorded);
                return recorded;
            }
            finally
            {
                if (Directory.Exists(pending))
                    Directory.Delete(pending, true);
            }
        }

        public string ExportForCalibration()
        {
            if (Count < 3)
                throw new InvalidOperationException("至少记录 3 组点位后才能导入标定。");
            var pending = CreatePendingDirectory();
            try
            {
                var images = Directory.CreateDirectory(Path.Combine(pending, "images")).FullName;
                for (int i = 0; i < samples.Count; ++i)
                {
                    var name = (i + 1).ToString("D6", CultureInfo.InvariantCulture) + ".bmp";
                    File.Copy(samples[i].ImagePath, Path.Combine(images, name));
                }
                File.WriteAllLines(Path.Combine(pending, "pose.txt"), samples.Select(sample => FormatPose(sample.Pose)), Encoding.ASCII);
                var destination = Path.Combine(DirectoryPath, "dataset");
                Directory.Move(pending, destination);
                return destination;
            }
            finally
            {
                if (Directory.Exists(pending))
                    Directory.Delete(pending, true);
            }
        }

        private string CreatePendingDirectory()
        {
            return Directory.CreateDirectory(Path.Combine(DirectoryPath, ".pending-" + Guid.NewGuid().ToString("N"))).FullName;
        }

        private static bool PoseIsStable(double[] before, double[] after)
        {
            double translation = 0;
            for (int axis = 0; axis < 3; ++axis)
            {
                var difference = after[axis] - before[axis];
                translation += difference * difference;
                if (Math.Abs(Math.IEEERemainder(after[axis + 3] - before[axis + 3], 360.0)) > 0.2)
                    return false;
            }
            return translation <= 0.5 * 0.5;
        }

        private static string FormatPose(double[] pose)
        {
            return string.Join(" ", pose.Select(value => value.ToString("G17", CultureInfo.InvariantCulture)));
        }
    }
}
