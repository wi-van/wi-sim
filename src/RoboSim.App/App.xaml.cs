using System.Windows;
using System.Globalization;

namespace RoboSim.App;

public partial class App : Application
{
    /// <summary>--screenshot 模式：启动后自动导出图片并退出。</summary>
    public string? ScreenshotPath { get; private set; }
    public string? InitialRobot { get; private set; }
    public float[]? InitialJointAngles { get; private set; }

    protected override void OnStartup(StartupEventArgs e)
    {
        for (int i = 0; i < e.Args.Length - 1; i++)
        {
            if (e.Args[i] == "--screenshot") ScreenshotPath = e.Args[i + 1];
            if (e.Args[i] == "--robot") InitialRobot = e.Args[i + 1];
            if (e.Args[i] == "--joints")
            {
                var parts = e.Args[i + 1].Split(',');
                if (parts.Length == 6 && parts.All(p => float.TryParse(p, NumberStyles.Float,
                    CultureInfo.InvariantCulture, out _)))
                    InitialJointAngles = parts.Select(p => float.Parse(p, CultureInfo.InvariantCulture)).ToArray();
            }
        }

        base.OnStartup(e);
        new MainWindow().Show();
    }
}
