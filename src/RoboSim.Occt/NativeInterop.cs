using System.Runtime.InteropServices;

namespace RoboSim.Rendering;

/// <summary>
/// RoboSimNative.dll（原生 OCCT 渲染模块）的 P/Invoke 声明。
/// 所有函数在调用线程执行；场景句柄为 64 位指针。
/// </summary>
internal static class Native
{
    [DllImport("RoboSimNative.dll")]
    internal static extern ulong rs_create(IntPtr hwnd, int w, int h);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_resize(ulong h, int w, int hh);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_enable_mouse_navigation(ulong h);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_view_iso(ulong h);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_view_top(ulong h);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_fit_all(ulong h);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_camera_start_rotation(ulong h, int x, int y);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_camera_rotate(ulong h, int x, int y);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_camera_pan(ulong h, int dx, int dy);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_camera_zoom(ulong h, double factor);

    [DllImport("RoboSimNative.dll")]
    internal static extern int rs_add_base(ulong h, double cx, double cy, double cz,
                                           double sx, double sy, double sz,
                                           double r, double g, double b);

    [DllImport("RoboSimNative.dll")]
    internal static extern int rs_add_link(ulong h, double px, double py, double pz,
                                           double jointR, double r, double g, double b);

    [DllImport("RoboSimNative.dll")]
    internal static extern int rs_add_obstacle(ulong h, int kind,
                                               [In] double[] pose16, [In] double[] size3,
                                               double r, double g, double b);

    [DllImport("RoboSimNative.dll")]
    internal static extern int rs_add_arrow(ulong h, [In] double[] direction3,
                                            double length, double shaftRadius,
                                            double r, double g, double b);

    [DllImport("RoboSimNative.dll", CharSet = CharSet.Ansi)]
    internal static extern int rs_add_stl(ulong h, string path, [In] double[] pose16,
                                           double r, double g, double b);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_set_link_transform(ulong h, int id, [In] double[] trsf16);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_set_color(ulong h, int id, double r, double g, double b);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_redraw(ulong h);

    [DllImport("RoboSimNative.dll")]
    internal static extern int rs_dump(ulong h, string path);

    [DllImport("RoboSimNative.dll")]
    internal static extern void rs_delete(ulong h);
}
