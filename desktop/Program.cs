using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace HandEyeDesktop
{
    internal static class Program
    {
        [STAThread]
        private static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new CalibrationWindow());
        }
    }

    internal sealed class CalibrationWindow : Form
    {
        private static readonly Color Canvas = Color.FromArgb(239, 243, 249);
        private static readonly Color Navy = Color.FromArgb(17, 32, 53);
        private static readonly Color Ink = Color.FromArgb(23, 40, 64);
        private static readonly Color Muted = Color.FromArgb(81, 99, 124);
        private static readonly Color Line = Color.FromArgb(224, 231, 242);
        private static readonly Color SoftBlue = Color.FromArgb(235, 242, 253);
        private static readonly Color Blue = Color.FromArgb(36, 88, 202);
        private static readonly Color Green = Color.FromArgb(18, 114, 79);
        private static readonly Color Red = Color.FromArgb(161, 55, 44);
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;
        private static readonly string[] Axes = { "X", "Y", "Z", "Rx", "Ry", "Rz" };

        private readonly TextBox imageDirectory = PathField("选择图像目录");
        private readonly TextBox poseFile = PathField("选择位姿文件");
        private readonly TextBox intrinsicsFile = PathField("选择相机内参文件");
        private readonly ComboBox mode = Options("眼在手上 · Eye-in-Hand", "眼在手外 · Eye-to-Hand");
        private readonly ComboBox rotation = Options("XYZ 欧拉角", "轴角（旋转向量）");
        private readonly ComboBox units = Options("角度（°）", "弧度（rad）");
        private readonly NumericUpDown columns = Number(11, 3, 100);
        private readonly NumericUpDown rows = Number(8, 3, 100);
        private readonly NumericUpDown squareSize = Number(20, 0.001m, 100000, 3);
        private readonly ComboBox intrinsicsMode = Options("读取已有内参", "从棋盘图像重算内参");
        private readonly CheckBox optimize = new CheckBox { Text = "启用非线性优化", Checked = true, Dock = DockStyle.Fill, AutoSize = true };
        private readonly Button demo = Button("载入示例 ▾", false);
        private readonly ContextMenuStrip demoMenu = new ContextMenuStrip();
#if ONLINE_CAPTURE
        private readonly Button online = Button("在线采集", true);
#endif
        private readonly Button run = Button("开始标定", true);
        private readonly Button copy = Button("复制矩阵", false);
        private readonly Button export = Button("导出矩阵", true);
        private readonly DataGridView samplesGrid = Grid();
        private readonly DataGridView matrixGrid = Grid();
        private readonly DataGridView errorsGrid = Grid();
        private readonly Label engine = Label("", 9);
        private readonly Label status = Label("", 10);
        private readonly Label dataSummary = Label("导入图像目录与位姿文件后可检查配对", 9);
        private readonly Label previewCaption = Label("选择一条记录来预览图像", 9);
        private readonly Label previewEmpty = Label("图像预览", 10);
        private readonly Label transform = Label("", 10);
        private readonly Label reprojection = Label("", 10);
        private readonly PictureBox preview = new PictureBox { Dock = DockStyle.Fill, BackColor = Navy, SizeMode = PictureBoxSizeMode.Zoom, AccessibleName = "标定图像预览" };
        private readonly ProgressBar progress = new ProgressBar { Dock = DockStyle.Fill, Style = ProgressBarStyle.Marquee, Visible = false };
        private readonly ToolTip toolTip = new ToolTip();
        private Control settingsPanel;
        private Control intrinsicsPicker;
        private List<Sample> samples = new List<Sample>();
        private double[] resultMatrix;
        private bool working;
        private bool updatingSamples;

        public CalibrationWindow()
        {
            Text = "手眼标定";
            ClientSize = new Size(1310, 820);
            MinimumSize = new Size(1110, 760);
            StartPosition = FormStartPosition.CenterScreen;
            AutoScaleMode = AutoScaleMode.Dpi;
            Font = new Font("Microsoft YaHei UI", 9);
            BackColor = Canvas;
            ForeColor = Ink;

            var window = Table(1, 3);
            window.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            window.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            window.RowStyles.Add(new RowStyle(SizeType.Absolute, 46));
            window.Controls.Add(BuildHeader(), 0, 0);
            window.Controls.Add(BuildWorkspace(), 0, 1);
            window.Controls.Add(BuildStatus(), 0, 2);
            Controls.Add(window);

            demoMenu.Items.Add("眼在手上 · Eye-in-Hand", null, delegate { LoadDemo(false); });
            demoMenu.Items.Add("眼在手外 · Eye-to-Hand", null, delegate { LoadDemo(true); });
            demo.ContextMenuStrip = demoMenu;
            demo.Click += delegate { demoMenu.Show(demo, new Point(demo.Width, demo.Height), ToolStripDropDownDirection.BelowLeft); };
#if ONLINE_CAPTURE
            online.Click += delegate { OpenOnlineCapture(); };
#endif
            run.Click += RunCalibration;
            copy.Click += delegate { CopyMatrix(); };
            export.Click += delegate { ExportMatrix(); };
            samplesGrid.SelectionChanged += delegate { ShowPreview(); };
            intrinsicsMode.SelectedIndexChanged += delegate
            {
                intrinsicsPicker.Enabled = intrinsicsMode.SelectedIndex == 0;
                SettingsChanged();
            };
            foreach (var select in new[] { mode, rotation, units })
                select.SelectedIndexChanged += delegate { SettingsChanged(); };
            foreach (var number in new[] { columns, rows, squareSize })
                number.ValueChanged += delegate { SettingsChanged(); };
            optimize.CheckedChanged += delegate { SettingsChanged(); };
            FormClosing += delegate(object sender, FormClosingEventArgs args) { args.Cancel = working; };

            mode.SelectedIndex = 1;
            ResetResult();
            UpdateEngine();
            UpdateRun();
            SetStatus("载入示例，或导入自己的标定图像和机械臂位姿。");
        }

        private Control BuildHeader()
        {
#if ONLINE_CAPTURE
            var header = Table(4, 1);
#else
            var header = Table(3, 1);
#endif
            header.AutoSize = true;
            header.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            header.Padding = new Padding(22, 12, 22, 12);
            header.BackColor = Navy;
            header.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));

            var title = Table(1, 2);
            title.AutoSize = true;
            title.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            title.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            title.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            var heading = Label("手眼标定", 21, true);
            heading.AutoSize = true;
            heading.ForeColor = Color.White;
            var description = Label("相机与机器人坐标系标定", 9);
            description.AutoSize = true;
            description.ForeColor = Color.FromArgb(191, 206, 226);
            title.Controls.Add(heading, 0, 0);
            title.Controls.Add(description, 0, 1);
            header.Controls.Add(title, 0, 0);

            engine.TextAlign = ContentAlignment.MiddleRight;
            engine.AutoSize = true;
            engine.MinimumSize = new Size(112, 0);
            engine.Margin = new Padding(0, 0, 18, 0);
            header.Controls.Add(engine, 1, 0);
            demo.AutoSize = true;
            demo.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            demo.MinimumSize = new Size(120, 32);
            demo.Margin = new Padding(0, 9, 0, 9);
            header.Controls.Add(demo, 2, 0);
#if ONLINE_CAPTURE
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            online.AutoSize = true;
            online.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            online.MinimumSize = new Size(112, 32);
            online.Margin = new Padding(8, 9, 0, 9);
            header.Controls.Add(online, 3, 0);
#endif
            return header;
        }

        private Control BuildWorkspace()
        {
            var workspace = Table(2, 1);
            workspace.Padding = new Padding(16, 14, 16, 0);
            workspace.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 336));
            workspace.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            settingsPanel = BuildSettings();
            settingsPanel.Margin = new Padding(0, 0, 12, 0);
            workspace.Controls.Add(settingsPanel, 0, 0);

            var viewer = Table(1, 2);
            viewer.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            viewer.RowStyles.Add(new RowStyle(SizeType.Absolute, 244));
            var dataset = BuildDataset();
            dataset.Margin = new Padding(0, 0, 0, 12);
            viewer.Controls.Add(dataset, 0, 0);
            viewer.Controls.Add(BuildResults(), 0, 1);
            workspace.Controls.Add(viewer, 1, 0);
            return workspace;
        }

        private Control BuildSettings()
        {
            var panel = Card(1);
            panel.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            Section(panel, "数据导入");
            Add(panel, Label("标定图像目录", 9), 21);
            Add(panel, Picker(imageDirectory, "浏览", SelectImages), 31);
            Add(panel, Label("机械臂位姿 TXT / CSV", 9), 21);
            Add(panel, Picker(poseFile, "浏览", SelectPoses), 31);
            var pairing = Label("按图像文件名自然排序，与位姿逐行配对。", 8);
            pairing.ForeColor = Muted;
            Add(panel, pairing, 24);

            Section(panel, "标定配置");
            Add(panel, Fields("安装方式", mode), 32);
            Add(panel, Fields("旋转表示", rotation), 32);
            Add(panel, Fields("角度单位", units), 32);
            Add(panel, Label("棋盘格内角点与方格尺寸", 9, true), 25);
            var board = Table(3, 2);
            board.AutoSize = true;
            board.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            board.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
            board.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
            board.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            board.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            board.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            var boardLabels = new[] { "横向列数", "纵向行数", "单格边长（mm）" };
            for (int i = 0; i < boardLabels.Length; ++i)
            {
                var label = Label(boardLabels[i], 8);
                label.AutoSize = true;
                board.Controls.Add(label, i, 0);
            }
            board.Controls.Add(columns, 0, 1);
            board.Controls.Add(rows, 1, 1);
            board.Controls.Add(squareSize, 2, 1);
            var boardRow = panel.RowCount++;
            panel.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            panel.Controls.Add(board, 0, boardRow);
            Add(panel, Fields("相机内参", intrinsicsMode), 32);
            intrinsicsPicker = Picker(intrinsicsFile, "浏览", SelectIntrinsics);
            Add(panel, intrinsicsPicker, 31);
            Add(panel, optimize, 33);
            Add(panel, new Panel(), 0);
            run.AccessibleDescription = "使用当前数据和配置运行标定";
            Add(panel, run, 40);
            return panel;
        }

        private Control BuildDataset()
        {
            var panel = Card(1);
            Add(panel, Label("样本配对", 14, true), 29);
            dataSummary.ForeColor = Muted;
            Add(panel, dataSummary, 28);

            var dataArea = Table(2, 1);
            dataArea.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            dataArea.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 226));
            samplesGrid.AccessibleName = "图像与机械臂位姿配对";
            samplesGrid.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            samplesGrid.MultiSelect = false;
            samplesGrid.RowTemplate.Height = 28;
            var sequenceColumn = AddColumn(samplesGrid, "序号", 42);
            sequenceColumn.MinimumWidth = sequenceColumn.Width;
            sequenceColumn.AutoSizeMode = DataGridViewAutoSizeColumnMode.ColumnHeader;
            AddColumn(samplesGrid, "图像文件", 92, true);
            foreach (var axis in Axes)
                AddColumn(samplesGrid, axis, 65);
            AddColumn(samplesGrid, "角点", 62);
            dataArea.Controls.Add(samplesGrid, 0, 0);

            var previewArea = Table(1, 2);
            previewArea.Padding = new Padding(12, 0, 0, 0);
            previewArea.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            previewArea.RowStyles.Add(new RowStyle(SizeType.Absolute, 27));
            var frame = new Panel { Dock = DockStyle.Fill, BackColor = Navy, Margin = Padding.Empty };
            previewEmpty.ForeColor = Color.FromArgb(205, 216, 231);
            previewEmpty.BackColor = Navy;
            previewEmpty.TextAlign = ContentAlignment.MiddleCenter;
            frame.Controls.Add(preview);
            frame.Controls.Add(previewEmpty);
            previewEmpty.BringToFront();
            previewCaption.ForeColor = Muted;
            previewCaption.AutoEllipsis = true;
            previewArea.Controls.Add(frame, 0, 0);
            previewArea.Controls.Add(previewCaption, 0, 1);
            dataArea.Controls.Add(previewArea, 1, 0);
            Add(panel, dataArea, 0);
            return panel;
        }

        private Control BuildResults()
        {
            var panel = Card(2);
            panel.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 53));
            panel.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 47));
            var head = Table(3, 1);
            head.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            head.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 95));
            head.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 96));
            head.Controls.Add(Label("标定结果", 14, true), 0, 0);
            copy.Margin = new Padding(0, 0, 8, 0);
            head.Controls.Add(copy, 1, 0);
            head.Controls.Add(export, 2, 0);
            Add(panel, head, 32, 2);

            var matrix = Table(1, 2);
            matrix.Padding = new Padding(0, 0, 12, 0);
            matrix.RowStyles.Add(new RowStyle(SizeType.Absolute, 31));
            matrix.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            transform.ForeColor = Muted;
            matrix.Controls.Add(transform, 0, 0);
            matrixGrid.AccessibleName = "4×4 手眼变换矩阵";
            matrixGrid.ColumnHeadersVisible = false;
            matrixGrid.RowTemplate.Height = 30;
            for (int i = 0; i < 4; ++i)
                AddColumn(matrixGrid, (i + 1).ToString(Invariant), 0, true);
            matrix.Controls.Add(matrixGrid, 0, 1);

            var errors = Table(1, 2);
            errors.RowStyles.Add(new RowStyle(SizeType.Absolute, 31));
            errors.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            reprojection.ForeColor = Muted;
            errors.Controls.Add(reprojection, 0, 0);
            errorsGrid.AccessibleName = "各轴标定误差";
            errorsGrid.RowTemplate.Height = 26;
            AddColumn(errorsGrid, "误差", 52);
            foreach (var axis in Axes)
                AddColumn(errorsGrid, axis, 0, true);
            errors.Controls.Add(errorsGrid, 0, 1);
            panel.RowCount = 2;
            panel.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            panel.Controls.Add(matrix, 0, 1);
            panel.Controls.Add(errors, 1, 1);
            return panel;
        }

        private Control BuildStatus()
        {
            var footer = Table(2, 1);
            footer.Padding = new Padding(18, 1, 18, 0);
            footer.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            footer.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 140));
            status.AutoEllipsis = true;
            footer.Controls.Add(status, 0, 0);
            progress.Margin = new Padding(6, 18, 0, 14);
            footer.Controls.Add(progress, 1, 0);
            return footer;
        }

        private void SelectImages()
        {
            using (var dialog = new FolderBrowserDialog { Description = "选择存放标定图像的目录", ShowNewFolderButton = false, SelectedPath = imageDirectory.Text })
            {
                if (dialog.ShowDialog(this) == DialogResult.OK)
                {
                    SetPath(imageDirectory, dialog.SelectedPath);
                    ImportSamples();
                }
            }
        }

        private void SelectPoses()
        {
            if (SelectFile(poseFile, "选择机械臂位姿文件", "位姿文件 (*.txt;*.csv)|*.txt;*.csv|所有文件 (*.*)|*.*"))
                ImportSamples();
        }

        private void SelectIntrinsics()
        {
            if (SelectFile(intrinsicsFile, "选择 OpenCV 相机内参", "相机内参 (*.yml;*.yaml)|*.yml;*.yaml|所有文件 (*.*)|*.*"))
                SettingsChanged();
        }

        private bool SelectFile(TextBox field, string title, string filter)
        {
            using (var dialog = new OpenFileDialog { Title = title, Filter = filter, FileName = field.Text })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK)
                    return false;
                SetPath(field, dialog.FileName);
                return true;
            }
        }

#if ONLINE_CAPTURE
        private void OpenOnlineCapture()
        {
            using (var capture = new OnlineCaptureWindow())
            {
                if (capture.ShowDialog(this) != DialogResult.OK)
                    return;
                SetPath(imageDirectory, Path.Combine(capture.ExportDirectory, "images"));
                SetPath(poseFile, Path.Combine(capture.ExportDirectory, "pose.txt"));
                SetPath(intrinsicsFile, string.Empty);
                rotation.SelectedIndex = 0;
                units.SelectedIndex = 0;
                intrinsicsMode.SelectedIndex = 1;
                ImportSamples();
            }
        }
#endif

        private void LoadDemo(bool eyeToHand)
        {
            var relativePosePath = eyeToHand ? "pose.txt" : Path.Combine("EyeInHand", "pose_log.txt");
            var folder = CalibrationSession.FindSampleDirectory(relativePosePath);
            if (folder == null)
            {
                ShowError("示例目录不可用", "找不到示例位姿文件 " + Path.Combine("sample", "SampleData", relativePosePath) + "。");
                return;
            }
            var posePath = Path.Combine(folder, relativePosePath);
            SetPath(imageDirectory, Path.GetDirectoryName(posePath));
            SetPath(poseFile, posePath);
            SetPath(intrinsicsFile, eyeToHand ? Path.Combine(folder, "intrinsics.yml") : string.Empty);
            mode.SelectedIndex = eyeToHand ? 1 : 0;
            rotation.SelectedIndex = 0;
            units.SelectedIndex = 0;
            intrinsicsMode.SelectedIndex = eyeToHand ? 0 : 1;
            columns.Value = 11;
            rows.Value = 8;
            squareSize.Value = 20;
            optimize.Checked = true;
            ImportSamples();
        }

        private void ImportSamples()
        {
            updatingSamples = true;
            samplesGrid.SuspendLayout();
            try
            {
                samples.Clear();
                samplesGrid.Rows.Clear();
                ResetResult();
                if (imageDirectory.TextLength == 0 || poseFile.TextLength == 0)
                {
                    dataSummary.Text = "导入图像目录与位姿文件后可检查配对";
                    SetStatus("请选择图像目录和位姿文件。");
                    return;
                }

                samples = CalibrationSession.Load(imageDirectory.Text, poseFile.Text);
                for (int index = 0; index < samples.Count; ++index)
                {
                    var sample = samples[index];
                    var values = new object[9];
                    values[0] = index + 1;
                    values[1] = Path.GetFileName(sample.ImagePath);
                    for (int axis = 0; axis < 6; ++axis)
                        values[axis + 2] = sample.Pose[axis].ToString("G9", Invariant);
                    values[8] = "待检测";
                    var row = samplesGrid.Rows[samplesGrid.Rows.Add(values)];
                    row.Cells[1].ToolTipText = sample.ImagePath;
                    for (int axis = 0; axis < 6; ++axis)
                        row.Cells[axis + 2].ToolTipText = sample.Pose[axis].ToString("G17", Invariant);
                }
                dataSummary.Text = samples.Count + " 组图像与位姿   ·   平移单位 mm";
                SetStatus("数据已配对，请核对图像顺序和标定配置。");
            }
            catch (Exception error)
            {
                dataSummary.Text = "图像与位姿配对失败";
                ShowError("无法导入样本", error.Message);
            }
            finally
            {
                samplesGrid.ResumeLayout();
                updatingSamples = false;
                UpdateRun();
                ShowPreview();
            }
        }

        private void ShowPreview()
        {
            if (updatingSamples)
                return;
            if (preview.Image != null)
            {
                var previous = preview.Image;
                preview.Image = null;
                previous.Dispose();
            }
            var row = samplesGrid.CurrentRow;
            if (row == null || row.Index >= samples.Count)
            {
                previewEmpty.Text = "图像预览";
                previewEmpty.Visible = true;
                previewCaption.Text = "选择一条记录来预览图像";
                return;
            }
            var sample = samples[row.Index];
            try
            {
                using (var image = Image.FromFile(sample.ImagePath))
                    preview.Image = new Bitmap(image);
                previewEmpty.Visible = false;
                previewCaption.Text = Path.GetFileName(sample.ImagePath) + "   ·   " +
                    preview.Image.Width + " × " + preview.Image.Height;
            }
            catch (Exception)
            {
                previewEmpty.Text = "无法预览此图像";
                previewEmpty.Visible = true;
                previewCaption.Text = Path.GetFileName(sample.ImagePath);
            }
            toolTip.SetToolTip(previewCaption, sample.ImagePath);
        }

        private async void RunCalibration(object sender, EventArgs args)
        {
            var runner = CalibrationSession.FindRunner();
            UpdateEngine();
            if (runner == null)
            {
                ShowError("缺少标定程序", "请按项目 README 编译 HandEyeCalibrationRunner.exe，并将它放在界面程序旁边。");
                return;
            }
            if (samples.Count < 3)
                return;
            if (intrinsicsMode.SelectedIndex == 0 && !File.Exists(intrinsicsFile.Text))
            {
                ShowError("缺少相机内参", "请选择 OpenCV YAML 内参文件，或切换到从棋盘图像重算内参。");
                return;
            }

            var settings = new CalibrationSettings
            {
                EyeToHand = mode.SelectedIndex == 1,
                AxisAngle = rotation.SelectedIndex == 1,
                Degrees = units.SelectedIndex == 0,
                Optimize = optimize.Checked,
                Columns = (int)columns.Value,
                Rows = (int)rows.Value,
                SquareSize = (double)squareSize.Value,
                Recalculate = intrinsicsMode.SelectedIndex == 1,
                Intrinsics = intrinsicsFile.Text
            };
            ResetResult();
            SetWorking(true);
            SetStatus("正在检测棋盘格角点并计算手眼变换…");
            try
            {
                var result = await Task.Run(() => CalibrationSession.Run(runner, settings, samples));
                bool success = string.IsNullOrWhiteSpace(result.Error);
                MarkSamples(result.ValidSamples, success);
                if (!success)
                {
                    var detail = result.Error;
                    if (result.ValidSamples != null && result.ValidSamples.Count < 3)
                        detail = "检测到 " + result.ValidSamples.Count + " 组有效角点，标定至少需要 3 组。\n请核对棋盘格内角点的行列数。";
                    ShowError("手眼标定失败", detail);
                    return;
                }
                DisplayResult(result);
                SetStatus("标定完成   ·   使用 " + result.ValidSamples.Count + " / " + samples.Count + " 组样本");
            }
            catch (Exception error)
            {
                ShowError("手眼标定失败", error.Message);
            }
            finally
            {
                SetWorking(false);
            }
        }

        private void MarkSamples(HashSet<int> valid, bool success)
        {
            if (valid == null)
                return;
            foreach (DataGridViewRow row in samplesGrid.Rows)
            {
                var found = valid.Contains(row.Index);
                var cell = row.Cells[8];
                cell.Value = found ? (success ? "已使用" : "已检出") : "未检出";
                cell.Style.ForeColor = found ? Green : Red;
            }
            dataSummary.Text = samples.Count + " 组样本   ·   " + valid.Count + " 组检出角点   ·   平移单位 mm";
        }

        private void DisplayResult(CalibrationResult result)
        {
            resultMatrix = result.Matrix;
            for (int index = 0; index < resultMatrix.Length; ++index)
                matrixGrid.Rows[index / 4].Cells[index % 4].Value = resultMatrix[index].ToString("F6", Invariant);
            for (int axis = 0; axis < Axes.Length; ++axis)
            {
                errorsGrid.Rows[0].Cells[axis + 1].Value = result.MaximumError[axis].ToString("0.000", Invariant);
                errorsGrid.Rows[1].Cells[axis + 1].Value = result.MeanError[axis].ToString("0.000", Invariant);
            }
            reprojection.Text = "平均重投影误差 " + result.Reprojection.ToString("0.000", Invariant) + " px   ·   mm / °";
            copy.Enabled = export.Enabled = true;
        }

        private void ResetResult()
        {
            resultMatrix = null;
            transform.Text = mode.SelectedIndex == 0
                ? "相机 → 机器人末端   ·   平移 mm"
                : "相机 → 机器人基座   ·   平移 mm";
            reprojection.Text = "平均重投影误差 — px   ·   mm / °";
            matrixGrid.Rows.Clear();
            for (int i = 0; i < 4; ++i)
                matrixGrid.Rows.Add("—", "—", "—", "—");
            errorsGrid.Rows.Clear();
            errorsGrid.Rows.Add("最大", "—", "—", "—", "—", "—", "—");
            errorsGrid.Rows.Add("平均", "—", "—", "—", "—", "—", "—");
            foreach (DataGridViewRow row in samplesGrid.Rows)
            {
                row.Cells[8].Value = "待检测";
                row.Cells[8].Style.ForeColor = Muted;
            }
            if (samples.Count > 0)
                dataSummary.Text = samples.Count + " 组图像与位姿   ·   平移单位 mm";
            copy.Enabled = export.Enabled = false;
        }

        private void SettingsChanged()
        {
            ResetResult();
            if (samples.Count > 0)
                SetStatus("标定配置已更新。");
        }

        private void CopyMatrix()
        {
            if (resultMatrix == null)
                return;
            try
            {
                Clipboard.SetText(CalibrationSession.FormatMatrix(resultMatrix));
                SetStatus("已复制 4×4 手眼矩阵。");
            }
            catch (Exception error)
            {
                ShowError("无法复制矩阵", error.Message);
            }
        }

        private void ExportMatrix()
        {
            if (resultMatrix == null)
                return;
            using (var dialog = new SaveFileDialog
            {
                Title = "导出手眼矩阵",
                FileName = "handEye",
                AddExtension = true,
                Filter = "INI 矩阵 (*.ini)|*.ini|二进制矩阵 (*.dat)|*.dat|文本矩阵 (*.txt)|*.txt"
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK)
                    return;
                try
                {
                    CalibrationSession.SaveMatrix(dialog.FileName, resultMatrix);
                    SetStatus("已导出到 " + dialog.FileName);
                }
                catch (Exception error)
                {
                    ShowError("无法导出矩阵", error.Message);
                }
            }
        }

        private void SetWorking(bool active)
        {
            working = active;
            settingsPanel.Enabled = demo.Enabled = !active;
#if ONLINE_CAPTURE
            online.Enabled = !active;
#endif
            progress.Visible = active;
            run.Text = active ? "标定进行中…" : "开始标定";
            UpdateRun();
        }

        private void UpdateRun()
        {
            run.Enabled = !working && samples.Count >= 3;
        }

        private void UpdateEngine()
        {
            bool present = CalibrationSession.FindRunner() != null;
            engine.Text = present ? "已找到标定程序" : "缺少标定程序";
            engine.ForeColor = present ? Color.FromArgb(130, 224, 179) : Color.FromArgb(250, 202, 125);
        }

        private void SetPath(TextBox field, string path)
        {
            field.Text = path;
            field.SelectionStart = path.Length;
            toolTip.SetToolTip(field, path);
        }

        private void SetStatus(string message, bool error = false)
        {
            status.Text = message;
            status.ForeColor = error ? Red : Muted;
            toolTip.SetToolTip(status, message);
        }

        private void ShowError(string title, string message)
        {
            SetStatus(title + "   ·   " + message.Split('\n')[0], true);
            MessageBox.Show(this, message, title, MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                if (preview.Image != null)
                    preview.Image.Dispose();
                demoMenu.Dispose();
                toolTip.Dispose();
            }
            base.Dispose(disposing);
        }

        private static TableLayoutPanel Table(int columns, int rows)
        {
            return new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = columns, RowCount = rows, Margin = Padding.Empty };
        }

        private static TableLayoutPanel Card(int columns)
        {
            var panel = Table(columns, 0);
            panel.Padding = new Padding(13, 10, 13, 10);
            panel.BackColor = Color.White;
            return panel;
        }

        private static void Add(TableLayoutPanel panel, Control control, int height, int columnSpan = 1)
        {
            var row = panel.RowCount++;
            panel.RowStyles.Add(new RowStyle(height == 0 ? SizeType.Percent : SizeType.Absolute, height == 0 ? 100 : height));
            panel.Controls.Add(control, 0, row);
            panel.SetColumnSpan(control, columnSpan);
        }

        private static void Section(TableLayoutPanel panel, string title)
        {
            Add(panel, Label(title, 13, true), 36);
        }

        private static Label Label(string text, int size, bool bold = false)
        {
            return new Label
            {
                Text = text,
                Dock = DockStyle.Fill,
                TextAlign = ContentAlignment.MiddleLeft,
                Font = new Font("Microsoft YaHei UI", size, bold ? FontStyle.Bold : FontStyle.Regular),
                ForeColor = Ink,
                Margin = Padding.Empty
            };
        }

        private static Button Button(string text, bool primary)
        {
            var button = new Button
            {
                Text = text, Dock = DockStyle.Fill, Margin = Padding.Empty,
                FlatStyle = FlatStyle.Flat, Cursor = Cursors.Hand, UseVisualStyleBackColor = false,
                BackColor = primary ? Blue : SoftBlue, ForeColor = primary ? Color.White : Blue
            };
            button.FlatAppearance.BorderSize = 0;
            button.FlatAppearance.MouseOverBackColor = primary ? Color.FromArgb(29, 74, 176) : Line;
            button.EnabledChanged += delegate
            {
                button.BackColor = !button.Enabled ? Canvas : (primary ? Blue : SoftBlue);
            };
            return button;
        }

        private static ComboBox Options(params string[] items)
        {
            var box = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Dock = DockStyle.Fill, Margin = new Padding(0, 3, 0, 0) };
            box.Items.AddRange(items);
            box.SelectedIndex = 0;
            return box;
        }

        private static NumericUpDown Number(decimal value, decimal minimum, decimal maximum, int decimals = 0)
        {
            return new NumericUpDown
            {
                Minimum = minimum, Maximum = maximum, Value = value, DecimalPlaces = decimals,
                Dock = DockStyle.Top, Margin = new Padding(0, 0, 6, 0)
            };
        }

        private static TextBox PathField(string name)
        {
            return new TextBox
            {
                ReadOnly = true, Dock = DockStyle.Fill, BackColor = Color.White,
                Margin = new Padding(0, 3, 6, 0), AccessibleName = name
            };
        }

        private static Control Picker(TextBox field, string action, Action browse)
        {
            var picker = Table(2, 1);
            picker.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            picker.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 62));
            var button = Button(action, false);
            button.AccessibleName = field.AccessibleName;
            button.Margin = new Padding(0, 2, 0, 3);
            button.Click += delegate { browse(); };
            picker.Controls.Add(field, 0, 0);
            picker.Controls.Add(button, 1, 0);
            return picker;
        }

        private static Control Fields(string name, Control field)
        {
            var layout = Table(2, 1);
            layout.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 85));
            layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            field.AccessibleName = name;
            layout.Controls.Add(Label(name, 9), 0, 0);
            layout.Controls.Add(field, 1, 0);
            return layout;
        }

        private static DataGridView Grid()
        {
            var grid = new DataGridView
            {
                Dock = DockStyle.Fill, Margin = Padding.Empty, BorderStyle = BorderStyle.None,
                BackgroundColor = Color.White, GridColor = Line, CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal,
                ReadOnly = true, RowHeadersVisible = false, AllowUserToAddRows = false, AllowUserToDeleteRows = false,
                AllowUserToResizeRows = false, AllowUserToOrderColumns = false, MultiSelect = false,
                AutoSizeRowsMode = DataGridViewAutoSizeRowsMode.None, EnableHeadersVisualStyles = false,
                ColumnHeadersHeightSizeMode = DataGridViewColumnHeadersHeightSizeMode.AutoSize
            };
            grid.DefaultCellStyle.ForeColor = Ink;
            grid.DefaultCellStyle.SelectionForeColor = Ink;
            grid.DefaultCellStyle.SelectionBackColor = Color.FromArgb(211, 228, 252);
            grid.AlternatingRowsDefaultCellStyle.BackColor = Color.FromArgb(247, 249, 253);
            grid.ColumnHeadersDefaultCellStyle.BackColor = SoftBlue;
            grid.ColumnHeadersDefaultCellStyle.ForeColor = Ink;
            grid.ColumnHeadersDefaultCellStyle.SelectionBackColor = SoftBlue;
            grid.ColumnHeadersDefaultCellStyle.WrapMode = DataGridViewTriState.False;
            grid.ColumnHeadersDefaultCellStyle.Padding = new Padding(0, 4, 0, 4);
            grid.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
            return grid;
        }

        private static DataGridViewColumn AddColumn(DataGridView grid, string text, int width, bool fill = false)
        {
            var column = new DataGridViewTextBoxColumn
            {
                HeaderText = text, SortMode = DataGridViewColumnSortMode.NotSortable,
                AutoSizeMode = fill ? DataGridViewAutoSizeColumnMode.Fill : DataGridViewAutoSizeColumnMode.None
            };
            if (width > 0)
            {
                column.Width = width;
                if (fill)
                    column.MinimumWidth = width;
            }
            if (text != "图像文件")
            {
                column.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
                column.HeaderCell.Style.Alignment = DataGridViewContentAlignment.MiddleCenter;
            }
            grid.Columns.Add(column);
            return column;
        }
    }
}
