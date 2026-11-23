using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Interop;
using System.Windows.Media;

namespace RoboSim.Rendering;

/// <summary>
/// WPF 的 HwndHost：创建一个子 HWND 交给 OCCT 的 WNT_Window 渲染。
/// 子窗口鼠标消息驱动 OCCT 相机：左键旋转、中键平移、滚轮缩放。
/// 注意：WPF 尺寸是 DIP，Win32 是物理像素，创建/调整子窗口时要做 DPI 换算。
/// </summary>
public sealed class OcctViewHost : HwndHost
{
    private IntPtr _hwnd;
    private DragMode _dragMode;
    private int _lastX;
    private int _lastY;
    public OcctScene? Scene { get; private set; }

    private enum DragMode { None, Rotate, Pan }

    private const int WM_MOUSEMOVE = 0x0200;
    private const int WM_LBUTTONDOWN = 0x0201;
    private const int WM_LBUTTONUP = 0x0202;
    private const int WM_MBUTTONDOWN = 0x0207;
    private const int WM_MBUTTONUP = 0x0208;
    private const int WM_MOUSEWHEEL = 0x020A;
    private const int WM_CAPTURECHANGED = 0x0215;

    private const uint WS_CHILD = 0x40000000;
    private const uint WS_VISIBLE = 0x10000000;
    private const uint WS_CLIPSIBLINGS = 0x04000000;
    private const uint WS_CLIPCHILDREN = 0x02000000;
    private const uint SS_NOTIFY = 0x00000100;

    public OcctViewHost()
    {
        // HwndHost finishes installing its own window procedure during loading.
        // Install the native OCCT mouse hook afterwards so wheel/drag messages
        // reach the render window reliably.
        Loaded += (_, _) => Scene?.EnableMouseNavigation();
    }

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr CreateWindowExW(uint exStyle, string className, string windowName,
        uint style, int x, int y, int width, int height, IntPtr parent, IntPtr menu,
        IntPtr instance, IntPtr param);

    [DllImport("user32.dll")]
    private static extern bool DestroyWindow(IntPtr hwnd);

    [DllImport("user32.dll")]
    private static extern bool MoveWindow(IntPtr hwnd, int x, int y, int w, int h, bool repaint);

    [DllImport("user32.dll")]
    private static extern IntPtr SetCapture(IntPtr hwnd);

    [DllImport("user32.dll")]
    private static extern bool ReleaseCapture();

    [DllImport("user32.dll")]
    private static extern IntPtr SetFocus(IntPtr hwnd);

    private static int LowWord(IntPtr value) => unchecked((short)((long)value & 0xffff));
    private static int HighWord(IntPtr value) => unchecked((short)(((long)value >> 16) & 0xffff));

    private (int w, int h) PixelSize()
    {
        var dpi = VisualTreeHelper.GetDpi(this);
        return ((int)(ActualWidth * dpi.DpiScaleX), (int)(ActualHeight * dpi.DpiScaleY));
    }

    protected override HandleRef BuildWindowCore(HandleRef hwndParent)
    {
        var (w, h) = PixelSize();
        w = Math.Max(w, 64); h = Math.Max(h, 64);
        _hwnd = CreateWindowExW(0, "STATIC", "", WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | WS_CLIPCHILDREN | SS_NOTIFY,
                                0, 0, w, h, hwndParent.Handle, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
        Scene = new OcctScene(_hwnd);
        return new HandleRef(this, _hwnd);
    }

    protected override void DestroyWindowCore(HandleRef hwnd)
    {
        _dragMode = DragMode.None;
        Scene?.Dispose();
        Scene = null;
        if (hwnd.Handle != IntPtr.Zero) DestroyWindow(hwnd.Handle);
        _hwnd = IntPtr.Zero;
    }

    protected override IntPtr WndProc(IntPtr hwnd, int msg, IntPtr wParam, IntPtr lParam, ref bool handled)
    {
        int x = LowWord(lParam), y = HighWord(lParam);
        switch (msg)
        {
            case WM_LBUTTONDOWN:
            case WM_MBUTTONDOWN:
                _dragMode = msg == WM_LBUTTONDOWN ? DragMode.Rotate : DragMode.Pan;
                _lastX = x;
                _lastY = y;
                SetFocus(hwnd);
                SetCapture(hwnd);
                if (_dragMode == DragMode.Rotate) Scene?.StartRotation(x, y);
                handled = true;
                break;
            case WM_MOUSEMOVE when _dragMode != DragMode.None:
                if (_dragMode == DragMode.Rotate) Scene?.Rotate(x, y);
                else Scene?.Pan(x - _lastX, _lastY - y);
                _lastX = x;
                _lastY = y;
                handled = true;
                break;
            case WM_LBUTTONUP when _dragMode == DragMode.Rotate:
            case WM_MBUTTONUP when _dragMode == DragMode.Pan:
                _dragMode = DragMode.None;
                ReleaseCapture();
                handled = true;
                break;
            case WM_MOUSEWHEEL:
                int delta = HighWord(wParam);
                if (delta != 0) Scene?.Zoom(Math.Pow(1.15, delta / 120.0));
                handled = true;
                break;
            case WM_CAPTURECHANGED:
                _dragMode = DragMode.None;
                break;
        }
        return IntPtr.Zero;
    }

    protected override void OnRenderSizeChanged(SizeChangedInfo sizeInfo)
    {
        base.OnRenderSizeChanged(sizeInfo);
        if (_hwnd != IntPtr.Zero)
        {
            var (w, h) = PixelSize();
            MoveWindow(_hwnd, 0, 0, Math.Max(w, 64), Math.Max(h, 64), true);
            Scene?.Resize(w, h);
        }
    }
}
