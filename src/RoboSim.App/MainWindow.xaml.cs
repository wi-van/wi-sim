using System.IO;
using System.Globalization;
using System.Numerics;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Input;
using System.Windows.Interop;
using System.Windows.Media;
using System.Windows.Threading;
using RoboSim.Core;
using RoboSim.Rendering;

namespace RoboSim.App;

public partial class MainWindow : Window
{
    private readonly Slider[] _sliders = new Slider[6];
    private readonly TextBox[] _jointInputs = new TextBox[6];
    private readonly Dictionary<RobotInstance, double[]> _tcpTargets = new();
    private RobotInstance? _selectedRobot;
    private TreeViewItem? _robotsNode;
    private bool _updatingUi;

    public MainWindow()
    {
        InitializeComponent();
        BuildJogPanel();
        BuildSceneTree();
        Loaded += OnLoaded;
    }

    private void OnLoaded(object sender, RoutedEventArgs e)
    {
        OcctView.Scene?.SetIsoView();
        UpdateControlPanel();

        var initialRobot = ((App)Application.Current).InitialRobot;
        if (initialRobot != null)
        {
            var robot = LibraryRobot.Discover().FirstOrDefault(r =>
                r.Name.Contains(initialRobot, StringComparison.OrdinalIgnoreCase));
            if (robot != null) AddLibraryRobot(robot);
        }

        var shot = ((App)Application.Current).ScreenshotPath;
        if (shot == null) return;
        var timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(1500) };
        timer.Tick += (_, _) =>
        {
            timer.Stop();
            OcctView.Scene?.SetIsoView();
            string dir = Path.GetDirectoryName(Path.GetFullPath(shot)) ?? ".";
            string stem = Path.Combine(dir, Path.GetFileNameWithoutExtension(shot));
            OcctView.Scene?.Dump(stem + ".occt.png");
            WindowCapture.SaveBmp(new WindowInteropHelper(this).Handle, stem + ".bmp");
            File.WriteAllText(shot + ".log", "screenshot done");
            Application.Current.Shutdown();
        };
        timer.Start();
    }

    private void BuildSceneTree()
    {
        _robotsNode = new TreeViewItem { Header = "机器人", IsExpanded = true, FontWeight = FontWeights.SemiBold };
        SceneTree.Items.Add(_robotsNode);
        SceneTree.SelectedItemChanged += OnSceneSelectionChanged;
    }

    private void BuildJogPanel()
    {
        for (int i = 0; i < 6; i++)
        {
            int index = i;
            var row = new Grid { Margin = new Thickness(12, 8, 12, 8) };
            row.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(34) });
            row.ColumnDefinitions.Add(new ColumnDefinition());
            row.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(72) });
            var label = new TextBlock
            {
                Text = $"J{i + 1}", FontWeight = FontWeights.SemiBold,
                Foreground = new SolidColorBrush(Color.FromRgb(72, 90, 111)),
                VerticalAlignment = VerticalAlignment.Center,
            };
            var slider = new Slider
            {
                Minimum = -180, Maximum = 180, Value = 0,
                VerticalAlignment = VerticalAlignment.Center,
                IsMoveToPointEnabled = true,
                TickFrequency = 15,
            };
            slider.ValueChanged += (_, _) => OnSliderChanged(index, slider);
            var value = new TextBox
            {
                Text = "0.00", Style = (Style)FindResource("NumericInputStyle"),
                Margin = new Thickness(8, 0, 0, 0),
                ToolTip = "输入角度后按 Enter，或点击其他位置应用",
            };
            value.KeyDown += (_, e) =>
            {
                if (e.Key != Key.Enter) return;
                CommitJointInput(index);
                Keyboard.ClearFocus();
                e.Handled = true;
            };
            value.LostKeyboardFocus += (_, _) => CommitJointInput(index);
            Grid.SetColumn(slider, 1);
            Grid.SetColumn(value, 2);
            row.Children.Add(label);
            row.Children.Add(slider);
            row.Children.Add(value);
            JogPanel.Children.Add(new Border
            {
                Child = row,
                Background = new SolidColorBrush(Color.FromRgb(247, 249, 251)),
                CornerRadius = new CornerRadius(7),
                Margin = new Thickness(0, 0, 0, 8),
            });
            _sliders[i] = slider;
            _jointInputs[i] = value;
        }
    }

    private void OnRobotLibrary(object sender, RoutedEventArgs e)
    {
        var menu = new ContextMenu { PlacementTarget = LibraryButton, Placement = PlacementMode.Bottom };
        var robots = LibraryRobot.Discover();
        if (robots.Count == 0)
            menu.Items.Add(new MenuItem { Header = "data/robot 中没有 .robot 文件", IsEnabled = false });
        foreach (var robot in robots)
        {
            bool hasVisual = robot.Name.Contains("Fanuc", StringComparison.OrdinalIgnoreCase);
            var item = new MenuItem
            {
                Header = hasVisual ? $"{robot.Name}  ·  官方外观模型" : $"{robot.Name}  ·  CAD 待获取",
                ToolTip = hasVisual ? "FANUC 官方视觉网格" : "该 .robot 文件不能直接作为三维网格导入；点击查看原因"
            };
            item.Click += (_, _) => AddLibraryRobot(robot);
            menu.Items.Add(item);
        }
        menu.IsOpen = true;
    }

    private void AddLibraryRobot(LibraryRobot libraryRobot)
    {
        try
        {
            libraryRobot.Validate();
            if (OcctView.Scene is null) throw new InvalidOperationException("3D 视图尚未就绪");
            string cadFolder = Path.Combine(AppContext.BaseDirectory, "data", "cad", "FANUC-M-710iC-70");
            var robot = OcctView.Scene.AddLibraryRobot(libraryRobot.Name, cadFolder);
            var initialAngles = ((App)Application.Current).InitialJointAngles;
            if (initialAngles != null)
                for (int i = 0; i < 6; i++) robot.SetJoint(i, initialAngles[i]);
            var node = new TreeViewItem { Header = libraryRobot.Name, Tag = robot, IsExpanded = true };
            for (int i = 1; i <= 6; i++)
                node.Items.Add(new TreeViewItem { Header = $"J{i} · 关节 {i}", Tag = robot });
            _robotsNode?.Items.Add(node);
            node.IsSelected = true;
            RobotCountText.Text = $"{OcctView.Scene.Robots.Count} 台机器人";
            EmptySceneHint.Visibility = Visibility.Collapsed;
            StatusText.Text = $"已添加 {robot.Name} · 拖动右侧滑块可调整姿态";
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, ex.Message, "添加机器人失败", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void OnSceneSelectionChanged(object sender, RoutedPropertyChangedEventArgs<object> e)
    {
        if (e.NewValue is TreeViewItem { Tag: RobotInstance robot })
            _selectedRobot = robot;
        else
            _selectedRobot = null;
        UpdateControlPanel();
    }

    private void UpdateControlPanel()
    {
        if (RobotControls is null) return;
        bool hasRobot = _selectedRobot != null;
        EmptyControlHint.Visibility = hasRobot ? Visibility.Collapsed : Visibility.Visible;
        RobotControls.Visibility = hasRobot ? Visibility.Visible : Visibility.Collapsed;
        if (_selectedRobot is null)
        {
            SelectedRobotName.Text = "未选择机器人";
            ModelInfo.Text = "从顶部机器人库添加机型";
            StatusText.Text = OcctView.Scene?.Robots.Count > 0
                ? "请选择场景树中的机器人"
                : "工作站已就绪 · 请从机器人库添加机器人";
            return;
        }
        SelectedRobotName.Text = _selectedRobot.Name;
        ModelInfo.Text = _selectedRobot.HasCadMesh ? "官方可视化网格 · 六轴联动" : "近似几何预览 · 六轴联动";
        _updatingUi = true;
        for (int i = 0; i < 6; i++)
        {
            _sliders[i].Minimum = _selectedRobot.LowerDeg[i];
            _sliders[i].Maximum = _selectedRobot.UpperDeg[i];
            _sliders[i].Value = _selectedRobot.Joints[i];
            _jointInputs[i].Text = _selectedRobot.Joints[i].ToString("F2", CultureInfo.InvariantCulture);
        }
        _updatingUi = false;
        UpdateTcpFields();
        UpdateStatus();
    }

    private void OnSliderChanged(int index, Slider slider)
    {
        if (_updatingUi || _selectedRobot is null) return;
        _selectedRobot.SetJoint(index, (float)slider.Value);
        _jointInputs[index].Text = _selectedRobot.Joints[index].ToString("F2", CultureInfo.InvariantCulture);
        UpdateTcpFields();
        UpdateStatus();
    }

    private void CommitJointInput(int index)
    {
        if (_updatingUi || _selectedRobot is null) return;
        if (!TryReadNumber(_jointInputs[index].Text, out double degrees))
        {
            _jointInputs[index].Text = _selectedRobot.Joints[index].ToString("F2", CultureInfo.InvariantCulture);
            return;
        }

        _selectedRobot.SetJoint(index, (float)degrees);
        _updatingUi = true;
        _sliders[index].Value = _selectedRobot.Joints[index];
        _jointInputs[index].Text = _selectedRobot.Joints[index].ToString("F2", CultureInfo.InvariantCulture);
        _updatingUi = false;
        UpdateTcpFields();
        UpdateStatus();
    }

    private void UpdateTcpFields()
    {
        if (_selectedRobot is null) return;
        Matrix4x4 tcp = _selectedRobot.TcpTransform;
        Vector3 positionMm = (tcp.Translation - _selectedRobot.Origin) * 1000f;
        var rpy = MathUtil.ToRpyDeg(Quaternion.CreateFromRotationMatrix(tcp));
        SetTcpFields(new double[]
        {
            positionMm.X, positionMm.Y, positionMm.Z,
            rpy.roll, rpy.pitch, rpy.yaw,
        });
    }

    private void SetTcpFields(IReadOnlyList<double> values)
    {
        TextBox[] fields = { TcpX, TcpY, TcpZ, TcpRx, TcpRy, TcpRz };
        for (int i = 0; i < fields.Length; i++)
            fields[i].Text = values[i].ToString("F2", CultureInfo.InvariantCulture);
    }

    private void OnApplyTcp(object sender, RoutedEventArgs e)
    {
        if (_selectedRobot is null) return;
        TextBox[] fields = { TcpX, TcpY, TcpZ, TcpRx, TcpRy, TcpRz };
        var target = new double[6];
        for (int i = 0; i < fields.Length; i++)
        {
            if (TryReadNumber(fields[i].Text, out target[i])) continue;
            fields[i].Focus();
            StatusText.Text = "TCP 位姿包含无效数字，请检查输入";
            return;
        }
        _tcpTargets[_selectedRobot] = target;
        SetTcpFields(target);
        StatusText.Text = $"已保存 {_selectedRobot.Name} 的 TCP 目标 · 等待逆运动学 DLL 求解";
    }

    private static bool TryReadNumber(string text, out double value) =>
        double.TryParse(text, NumberStyles.Float, CultureInfo.CurrentCulture, out value) ||
        double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value);

    private void UpdateStatus()
    {
        if (_selectedRobot is null) return;
        StatusText.Text = $"当前机器人：{_selectedRobot.Name}    ·    " +
            string.Join("   ", _selectedRobot.Joints.Select((angle, i) => $"J{i + 1} {angle:F2}°"));
    }

    private void OnHome(object sender, RoutedEventArgs e)
    {
        if (_selectedRobot is null) return;
        _selectedRobot.Reset();
        UpdateControlPanel();
    }

    private void OnIsoView(object sender, RoutedEventArgs e) => OcctView.Scene?.SetIsoView();
    private void OnTopView(object sender, RoutedEventArgs e) => OcctView.Scene?.SetTopView();
    private void OnFitAll(object sender, RoutedEventArgs e) => OcctView.Scene?.FitAll();
}
