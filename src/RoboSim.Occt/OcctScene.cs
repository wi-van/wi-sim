using System.IO;
using System.Numerics;
using System.Text.Json;
using RoboSim.Core;

namespace RoboSim.Rendering;

/// <summary>OCCT scene containing only robots chosen from the library.</summary>
public sealed class OcctScene : IDisposable
{
    private ulong _h;
    private readonly List<RobotInstance> _robots = new();
    public IReadOnlyList<RobotInstance> Robots => _robots;

    public OcctScene(IntPtr hwnd)
    {
        _h = Native.rs_create(hwnd, 800, 600);
        if (_h == 0)
            throw new InvalidOperationException("OCCT 原生场景创建失败（检查 RoboSimNative.dll 与 OCCT 运行库）");
        AddGround();
        AddWorldAxes();
        SetIsoView();
    }

    private void AddGround()
    {
        // A low platform establishes the world Z=0 plane. Thin strips make the
        // scale and camera movement visible without requiring texture support.
        var floorPose = MathUtil.Pose(Quaternion.Identity, new Vector3(0, 0, -.035f));
        Native.rs_add_obstacle(_h, 0, OcctUtil.ToRowMajor16(floorPose),
            new[] { 4.0, 4.0, .06 }, .52, .58, .63);

        for (int step = -5; step <= 5; step++)
        {
            float offset = step * .4f;
            var lineX = MathUtil.Pose(Quaternion.Identity, new Vector3(0, offset, -.003f));
            var lineY = MathUtil.Pose(Quaternion.Identity, new Vector3(offset, 0, -.002f));
            var color = step == 0 ? (.34, .43, .50) : (.65, .70, .74);
            Native.rs_add_obstacle(_h, 0, OcctUtil.ToRowMajor16(lineX),
                new[] { 4.0, .008, .008 }, color.Item1, color.Item2, color.Item3);
            Native.rs_add_obstacle(_h, 0, OcctUtil.ToRowMajor16(lineY),
                new[] { .008, 4.0, .008 }, color.Item1, color.Item2, color.Item3);
        }
    }

    private void AddWorldAxes()
    {
        void Axis(Quaternion rotation, (double R, double G, double B) color)
        {
            var pose = OcctUtil.ToRowMajor16(MathUtil.Pose(rotation, Vector3.Zero));
            Native.rs_add_obstacle(_h, 2, pose, new[] { .009, .9, .009 }, color.R, color.G, color.B);
        }
        Axis(Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2), (.91, .28, .30));
        Axis(Quaternion.CreateFromAxisAngle(Vector3.UnitX, -MathF.PI / 2), (.29, .70, .47));
        Axis(Quaternion.Identity, (.22, .51, .91));
        Native.rs_add_obstacle(_h, 1, OcctUtil.ToRowMajor16(Matrix4x4.Identity),
            new[] { .025, .025, .025 }, .32, .40, .48);
    }

    public RobotInstance AddLibraryRobot(string name, string cadFolder)
    {
        bool fanuc = name.Contains("Fanuc", StringComparison.OrdinalIgnoreCase);
        if (!fanuc)
            throw new NotSupportedException($"{name} 的真实几何尚未取得。当前 .robot 是 RoboDK 专有格式，不能直接作为 STEP/STL 显示；请从 myKUKA 获取此精确型号的 CAD。程序不会用示意几何冒充真实模型。");

        var origin = new Vector3(-3.6f * _robots.Count, 0, 0);
        RobotInstance robot = CreateFanuc(name, origin);
        AddFanucMeshes(robot, cadFolder);

        _robots.Add(robot);
        robot.UpdatePose();
        FitAll();
        return robot;
    }

    /// <summary>FANUC M-710iC-70 的 DH 参数（表值 mm，这里换算成 m）。</summary>
    private static readonly RkDh[] FanucDh =
    {
        new RkDh { a = 0.000, alpha =   0.0, d = 0.570, theta = 0.0 },
        new RkDh { a = 0.150, alpha = -90.0, d = 0.000, theta = -90.0 },
        new RkDh { a = 0.870, alpha =   0.0, d = 0.000, theta = 0.0 },
        new RkDh { a = 0.170, alpha = -90.0, d = 1.016, theta = 0.0 },
        new RkDh { a = 0.000, alpha =  90.0, d = 0.000, theta = 0.0 },
        new RkDh { a = 0.000, alpha = -90.0, d = 0.175, theta = 0.0 },
    };

    /// <summary>关节轴方向；第 7 个值是 2-3 轴耦合系数。</summary>
    private static readonly double[] FanucDirection = { 1.0, 1.0, -1.0, -1.0, -1.0, -1.0, -1.0 };

    /// <summary>
    /// 网格局部坐标系 → DH 帧的固定修正（由旧轴角模型在 home 位姿反推）。
    /// 网格世界位姿 = DH帧 × 修正。
    /// </summary>
    private static readonly Matrix4x4[] FanucLinkCorrections =
    {
        Matrix4x4.Identity,
        new Matrix4x4( 1, 0, 0, 0,   0, 1, 0, 0,   0, 0, 1, 0,        0,       0, -0.005f, 1),
        new Matrix4x4( 0, 1, 0, 0,   0, 0, 1, 0,   1, 0, 0, 0,   -0.005f,       0,        0, 1),
        new Matrix4x4( 0, 1, 0, 0,   0, 0, 1, 0,   1, 0, 0, 0,   -0.005f,       0,        0, 1),
        new Matrix4x4( 0, 0, 1, 0,   0,-1, 0, 0,   1, 0, 0, 0,   -0.005f,       0,  -1.016f, 1),
        new Matrix4x4( 0, 1, 0, 0,   0, 0, 1, 0,   1, 0, 0, 0,   -0.005f,       0,        0, 1),
        new Matrix4x4( 0, 0, 1, 0,   0,-1, 0, 0,   1, 0, 0, 0,   -0.005f,       0,  -0.175f, 1),
    };

    private RobotInstance CreateFanuc(string name, Vector3 origin) => new(
        _h, name, true, origin,
        new[]
        {
            new Vector3(0, 0, .565f), new Vector3(.15f, 0, 0),
            new Vector3(0, 0, .87f), new Vector3(0, 0, .17f),
            new Vector3(1.016f, 0, 0), Vector3.Zero,
        },
        new[] { Vector3.UnitZ, Vector3.UnitY, -Vector3.UnitY,
                -Vector3.UnitX, -Vector3.UnitY, -Vector3.UnitX },
        new[] { -185f, -90f, -160f, -360f, -125f, -360f },
        new[] { 185f, 135f, 280f, 360f, 125f, 360f },
        new float[6],
        FanucDh,
        FanucDirection,
        FanucLinkCorrections);

    private void AddFanucMeshes(RobotInstance robot, string folder)
    {
        string visualFolder = Path.Combine(folder, "visual_stl");
        string manifestPath = Path.Combine(visualFolder, "manifest.json");
        if (!File.Exists(manifestPath))
            throw new FileNotFoundException("FANUC 官方可视化网格缺失", manifestPath);
        using var manifest = JsonDocument.Parse(File.ReadAllText(manifestPath));
        int count = 0;
        foreach (var part in manifest.RootElement.EnumerateArray())
        {
            string link = part.GetProperty("link").GetString()!;
            int linkIndex = link == "base" ? 0 : int.Parse(link.AsSpan(1));
            string path = Path.Combine(visualFolder, part.GetProperty("file").GetString()!);
            if (!File.Exists(path)) throw new FileNotFoundException("FANUC 可视化网格缺失", path);
            var rgb = part.GetProperty("rgb");
            int id = Native.rs_add_stl(_h, path, OcctUtil.ToRowMajor16(Matrix4x4.Identity),
                rgb[0].GetDouble(), rgb[1].GetDouble(), rgb[2].GetDouble());
            robot.RegisterShape(linkIndex, id);
            count++;
        }
        if (count < 7) throw new InvalidDataException("FANUC 可视化网格不完整");

        // Flange/TCP frame: conventional X red, Y green, Z blue. These shapes
        // share link 6's transform, so they follow the flange through all joints.
        var axes = new[]
        {
            (Direction: new[] { 1.0, 0.0, 0.0 }, Color: (R: .94, G: .20, B: .22)),
            (Direction: new[] { 0.0, 1.0, 0.0 }, Color: (R: .14, G: .78, B: .31)),
            (Direction: new[] { 0.0, 0.0, 1.0 }, Color: (R: .16, G: .35, B: .96)),
        };
        foreach (var axis in axes)
        {
            int id = Native.rs_add_arrow(_h, axis.Direction, .38, .012,
                axis.Color.R, axis.Color.G, axis.Color.B);
            robot.RegisterShape(6, id);
        }
    }

    public void FitAll() => Native.rs_fit_all(_h);
    public void EnableMouseNavigation() => Native.rs_enable_mouse_navigation(_h);
    public void StartRotation(int x, int y) => Native.rs_camera_start_rotation(_h, x, y);
    public void Rotate(int x, int y) => Native.rs_camera_rotate(_h, x, y);
    public void Pan(int dx, int dy) => Native.rs_camera_pan(_h, dx, dy);
    public void Zoom(double factor) => Native.rs_camera_zoom(_h, factor);
    public void SetIsoView() => Native.rs_view_iso(_h);
    public void SetTopView() => Native.rs_view_top(_h);
    public bool Dump(string path) => Native.rs_dump(_h, path) != 0;
    public void Resize(int w, int h) => Native.rs_resize(_h, w, h);

    public void Dispose()
    {
        if (_h == 0) return;
        Native.rs_delete(_h);
        _h = 0;
    }
}
