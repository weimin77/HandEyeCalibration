using System;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace HandEyeDesktop
{
    internal sealed class OnlineCaptureWindow : Form
    {
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;
        private static readonly string[] Axes = { "X", "Y", "Z", "Rx", "Ry", "Rz" };
        private readonly TextBox address = new TextBox { Width = 126, AccessibleName = "Pro 630 IPv4 地址" };
        private readonly NumericUpDown port = new NumericUpDown { Minimum = 1, Maximum = 65535, Value = 5001, Width = 68 };
        private readonly TextBox serial = new TextBox { Width = 125, AccessibleName = "D405 序列号" };
        private readonly ComboBox resolution = Choices("640 × 480 / 30 FPS", "1280 × 720 / 15 FPS");
        private readonly ComboBox joint = Choices("J1", "J2", "J3", "J4", "J5", "J6");
        private readonly NumericUpDown step = new NumericUpDown { Minimum = 0.5m, Maximum = 5, Value = 1, Increment = 0.5m, DecimalPlaces = 1, Width = 60 };
        private readonly NumericUpDown speed = new NumericUpDown { Minimum = 20, Maximum = 300, Value = 100, Increment = 20, Width = 60 };
        private readonly TextBox folder = new TextBox { ReadOnly = true, Width = 385, AccessibleName = "采集保存目录" };
        private readonly Button browse = Action("浏览");
        private readonly Button connect = Action("连接设备");
        private readonly Button exportIntrinsics = Action("导出 D405 内参");
        private readonly Button decrement = Action("− 单步");
        private readonly Button increment = Action("+ 单步");
        private readonly Button stop = Action("停止运动");
        private readonly Button preview = Action("刷新预览");
        private readonly Button record = Action("记录点位");
        private readonly Button import = Action("导入本次采集");
        private readonly PictureBox image = new PictureBox { Dock = DockStyle.Fill, BackColor = Color.FromArgb(17, 32, 53), SizeMode = PictureBoxSizeMode.Zoom };
        private readonly Label pose = TextLabel("末端位姿  —");
        private readonly Label status = TextLabel("输入 Pro 630 的 IP，连接 D405 后开始采集。");
        private readonly DataGridView points = new DataGridView
        {
            Dock = DockStyle.Fill, ReadOnly = true, RowHeadersVisible = false,
            AllowUserToAddRows = false, AllowUserToDeleteRows = false, MultiSelect = false,
            SelectionMode = DataGridViewSelectionMode.FullRowSelect, AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill
        };
        private Pro630Connection robot;
        private D405Camera camera;
        private CaptureDataset dataset;
        private CancellationTokenSource movement;
        private bool busy;
        private bool stopping;

        public string ExportDirectory { get; private set; }

        public OnlineCaptureWindow()
        {
            Text = "在线采集 · myCobot Pro 630 / RealSense D405";
            ClientSize = new Size(1100, 735);
            MinimumSize = new Size(1000, 670);
            StartPosition = FormStartPosition.CenterParent;
            AutoScaleMode = AutoScaleMode.Dpi;
            Font = new Font("Microsoft YaHei UI", 9);
            BackColor = Color.FromArgb(239, 243, 249);
            folder.Text = Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments);
            resolution.Width = 165;
            joint.Width = 63;
            stop.ForeColor = Color.Firebrick;
            record.BackColor = Color.FromArgb(36, 88, 202);
            record.ForeColor = Color.White;
            record.FlatStyle = FlatStyle.Flat;

            var layout = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 6, Padding = new Padding(12) };
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            layout.Controls.Add(Bar(TextLabel("Pro 630 IP"), address, TextLabel("端口"), port,
                TextLabel("D405 序列号（选填）"), serial, resolution, connect), 0, 0);
            layout.Controls.Add(Bar(TextLabel("保存目录"), folder, browse, exportIntrinsics), 0, 1);
            layout.Controls.Add(Bar(TextLabel("关节"), joint, TextLabel("步长（°）"), step, TextLabel("控制器速度"), speed,
                decrement, increment, stop), 0, 2);

            var center = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, RowCount = 1, Margin = Padding.Empty };
            center.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 52));
            center.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 48));
            points.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "序号", MinimumWidth = 47, FillWeight = 80 });
            foreach (var axis in Axes)
                points.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = axis, SortMode = DataGridViewColumnSortMode.NotSortable });
            points.Columns[0].SortMode = DataGridViewColumnSortMode.NotSortable;
            center.Controls.Add(image, 0, 0);
            center.Controls.Add(points, 1, 0);
            layout.Controls.Add(center, 0, 3);
            layout.Controls.Add(Bar(preview, record, import, pose), 0, 4);
            layout.Controls.Add(Bar(status), 0, 5);
            Controls.Add(layout);

            browse.Click += delegate { ChooseFolder(); };
            connect.Click += async delegate { await ExecuteAsync(ToggleConnection); };
            exportIntrinsics.Click += async delegate { await ExecuteAsync(ExportIntrinsics); };
            decrement.Click += async delegate { await ExecuteAsync(() => MoveJoint(-1)); };
            increment.Click += async delegate { await ExecuteAsync(() => MoveJoint(1)); };
            stop.Click += async delegate { await StopMotion(); };
            preview.Click += async delegate { await ExecuteAsync(RefreshPreview); };
            record.Click += async delegate { await ExecuteAsync(Record); };
            import.Click += async delegate
            {
                await ExecuteAsync(async delegate { ExportDirectory = await Task.Run(() => dataset.ExportForCalibration()); });
                if (ExportDirectory != null)
                {
                    DialogResult = DialogResult.OK;
                    Close();
                }
            };
            FormClosing += delegate(object sender, FormClosingEventArgs args) { args.Cancel = busy || stopping; };
            UpdateControls();
        }

        private void ChooseFolder()
        {
            using (var dialog = new FolderBrowserDialog { Description = "选择在线采集的保存目录", SelectedPath = folder.Text })
                if (dialog.ShowDialog(this) == DialogResult.OK)
                    folder.Text = dialog.SelectedPath;
        }

        private async Task ToggleConnection()
        {
            if (robot != null || camera != null)
            {
                await Task.Run((Action)ReleaseDevices);
                SetStatus("设备已断开。");
                return;
            }

            var ip = address.Text.Trim();
            var tcpPort = (int)port.Value;
            var cameraSerial = serial.Text.Trim();
            var hd = resolution.SelectedIndex == 1;
            SetStatus("正在连接控制器和 D405…");
            var devices = await Task.Run(() =>
            {
                var linkedRobot = new Pro630Connection(ip, tcpPort);
                D405Camera linkedCamera = null;
                try
                {
                    linkedCamera = OpenCamera(cameraSerial, hd);
                    return Tuple.Create(linkedRobot, linkedCamera, linkedRobot.ReadPose());
                }
                catch
                {
                    linkedRobot.Dispose();
                    if (linkedCamera != null)
                        linkedCamera.Dispose();
                    throw;
                }
            });
            robot = devices.Item1;
            camera = devices.Item2;
            serial.Text = camera.SerialNumber;
            ShowPose(devices.Item3);
            SetStatus("Pro 630 已连接   ·   " + camera.Description);
        }

        private static D405Camera OpenCamera(string cameraSerial, bool hd)
        {
            return new D405Camera(cameraSerial, hd ? 1280 : 640, hd ? 720 : 480, hd ? 15 : 30);
        }

        private async Task ExportIntrinsics()
        {
            var hd = resolution.SelectedIndex == 1;
            using (var dialog = new SaveFileDialog
            {
                Title = "导出 D405 彩色流内参",
                Filter = "OpenCV YAML (*.yml)|*.yml|OpenCV YAML (*.yaml)|*.yaml",
                FileName = hd ? "D405-1280x720.yml" : "D405-640x480.yml",
                AddExtension = true,
                DefaultExt = "yml"
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK)
                    return;
                var path = dialog.FileName;
                var cameraSerial = serial.Text.Trim();
                SetStatus("正在读取 D405 彩色流内参…");
                var details = await Task.Run(() =>
                {
                    if (camera != null && camera.Connected)
                        return camera.SaveIntrinsics(path);
                    using (var temporary = OpenCamera(cameraSerial, hd))
                        return temporary.SaveIntrinsics(path);
                });
                SetStatus("已导出 " + path + (details.Length == 0 ? "" : "   ·   " + details));
            }
        }

        private async Task MoveJoint(int direction)
        {
            SetStatus("机械臂单步移动中…");
            var axis = joint.SelectedIndex;
            var delta = (double)step.Value * direction;
            var rate = (int)speed.Value;
            using (var cancellation = new CancellationTokenSource())
            {
                movement = cancellation;
                UpdateControls();
                try
                {
                    var updated = await Task.Run(() => robot.StepJoint(axis, delta, rate, cancellation.Token));
                    if (!cancellation.IsCancellationRequested)
                    {
                        ShowPose(updated);
                        SetStatus("已到位，可以调整棋盘画面或记录点位。");
                    }
                }
                finally
                {
                    movement = null;
                }
            }
        }

        private async Task StopMotion()
        {
            if (stopping || robot == null || !robot.Connected)
                return;
            stopping = true;
            if (movement != null)
                movement.Cancel();
            UpdateControls();
            SetStatus("正在发送停止指令…");
            try
            {
                var stillMoving = await Task.Run(() => { robot.Stop(); return robot.IsMoving(); });
                SetStatus(stillMoving ? "控制器已接收停止指令，仍报告运动，请在控制器上确认。" : "控制器已确认停止，当前处于静止。", stillMoving);
            }
            catch (Exception error)
            {
                SetStatus("停止未确认，请在控制器上确认机械臂状态。\n" + error.Message, true);
            }
            finally
            {
                stopping = false;
                UpdateControls();
            }
        }

        private async Task RefreshPreview()
        {
            var path = Path.Combine(Path.GetTempPath(), "handeye-preview-" + Guid.NewGuid().ToString("N") + ".bmp");
            try
            {
                await Task.Run(() => camera.SaveFrame(path));
                ShowImage(path);
            }
            finally
            {
                File.Delete(path);
            }
        }

        private async Task Record()
        {
            if (dataset == null)
            {
                if (!Directory.Exists(folder.Text))
                    throw new DirectoryNotFoundException("请先选择采集保存目录。");
                dataset = new CaptureDataset(folder.Text);
            }
            SetStatus("正在读取位姿并采集图像…");
            var sample = await Task.Run(() => dataset.Capture(robot, camera));
            points.Rows.Add(new object[] { dataset.Count }.Concat(sample.Pose.Select(value => (object)value.ToString("0.000", Invariant))).ToArray());
            ShowImage(sample.ImagePath);
            ShowPose(sample.Pose);
            SetStatus("已记录 " + dataset.Count + " 组 · " + dataset.DirectoryPath);
        }

        private async Task ExecuteAsync(Func<Task> operation)
        {
            if (busy || stopping)
                return;
            busy = true;
            UpdateControls();
            try { await operation(); }
            catch (OperationCanceledException) { }
            catch (Exception error) { SetStatus(error.Message, true); }
            finally
            {
                busy = false;
                UpdateControls();
            }
        }

        private void ShowImage(string path)
        {
            var previous = image.Image;
            using (var source = Image.FromFile(path))
                image.Image = new Bitmap(source);
            if (previous != null)
                previous.Dispose();
        }

        private void ShowPose(double[] values)
        {
            pose.Text = "末端位姿   " + string.Join("  ", values.Select(value => value.ToString("0.00", Invariant))) + "   mm / °";
        }

        private void SetStatus(string text, bool error = false)
        {
            status.Text = text;
            status.ForeColor = error ? Color.Firebrick : SystemColors.ControlText;
        }

        private void UpdateControls()
        {
            var hasDevices = robot != null || camera != null;
            var ready = !busy && !stopping;
            var hasRobot = robot != null && robot.Connected;
            var hasCamera = camera != null && camera.Connected;
            address.Enabled = port.Enabled = serial.Enabled = resolution.Enabled = ready && !hasDevices && dataset == null;
            connect.Enabled = ready;
            exportIntrinsics.Enabled = ready;
            connect.Text = hasDevices ? "断开设备" : "连接设备";
            decrement.Enabled = increment.Enabled = ready && hasRobot;
            stop.Enabled = hasRobot && !stopping && (!busy || movement != null);
            browse.Enabled = ready && dataset == null;
            preview.Enabled = ready && hasCamera;
            record.Enabled = ready && hasCamera && hasRobot;
            import.Enabled = ready && dataset != null && dataset.Count >= 3;
        }

        private void ReleaseDevices()
        {
            try
            {
                if (camera != null)
                    camera.Dispose();
            }
            finally
            {
                if (robot != null)
                    robot.Dispose();
                camera = null;
                robot = null;
            }
        }

        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            try { ReleaseDevices(); }
            finally
            {
                if (image.Image != null)
                    image.Image.Dispose();
                base.OnFormClosed(e);
            }
        }

        private static FlowLayoutPanel Bar(params Control[] controls)
        {
            var panel = new FlowLayoutPanel { Dock = DockStyle.Fill, AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink,
                WrapContents = false, Margin = new Padding(0, 0, 0, 6) };
            panel.Controls.AddRange(controls);
            return panel;
        }

        private static Label TextLabel(string text)
        {
            return new Label { Text = text, AutoSize = true, Margin = new Padding(3, 7, 4, 3) };
        }

        private static Button Action(string text)
        {
            return new Button { Text = text, AutoSize = true, MinimumSize = new Size(74, 29), Cursor = Cursors.Hand };
        }

        private static ComboBox Choices(params string[] items)
        {
            var box = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList };
            box.Items.AddRange(items);
            box.SelectedIndex = 0;
            return box;
        }
    }
}
