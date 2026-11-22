using System.IO;
using System.Runtime.InteropServices;

namespace RoboSim.App;

/// <summary>
/// 用 PrintWindow 把窗口（含 OCCT 的 HwndHost 子窗口 GL 内容）抓成 32bpp BMP。
/// 零第三方依赖，纯 Win32。
/// </summary>
internal static class WindowCapture
{
    [DllImport("user32.dll")]
    private static extern bool PrintWindow(IntPtr hwnd, IntPtr hdcBlt, uint nFlags); // PW_RENDERFULLCONTENT = 2

    [DllImport("user32.dll")]
    private static extern bool GetWindowRect(IntPtr hwnd, out RECT rect);

    [DllImport("user32.dll")]
    private static extern IntPtr GetDC(IntPtr hwnd);

    [DllImport("user32.dll")]
    private static extern int ReleaseDC(IntPtr hwnd, IntPtr hdc);

    [DllImport("gdi32.dll")]
    private static extern IntPtr CreateCompatibleDC(IntPtr hdc);

    [DllImport("gdi32.dll")]
    private static extern bool DeleteDC(IntPtr hdc);

    [DllImport("gdi32.dll")]
    private static extern IntPtr CreateDIBSection(IntPtr hdc, ref BITMAPINFO pbmi, uint usage,
                                                  out IntPtr ppvBits, IntPtr hSection, uint offset);

    [DllImport("gdi32.dll")]
    private static extern IntPtr SelectObject(IntPtr hdc, IntPtr h);

    [DllImport("gdi32.dll")]
    private static extern bool DeleteObject(IntPtr h);

    [StructLayout(LayoutKind.Sequential)]
    private struct RECT { public int Left, Top, Right, Bottom; }

    [StructLayout(LayoutKind.Sequential)]
    private struct BITMAPINFOHEADER
    {
        public uint biSize;
        public int biWidth, biHeight;
        public ushort biPlanes, biBitCount;
        public uint biCompression, biSizeImage;
        public int biXPelsPerMeter, biYPelsPerMeter;
        public uint biClrUsed, biClrImportant;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct BITMAPINFO
    {
        public BITMAPINFOHEADER bmiHeader;
        public uint bmiColors;
    }

    public static bool SaveBmp(IntPtr hwnd, string path)
    {
        GetWindowRect(hwnd, out var rect);
        int w = rect.Right - rect.Left, h = rect.Bottom - rect.Top;
        if (w <= 0 || h <= 0) return false;

        IntPtr hdcScreen = GetDC(IntPtr.Zero);
        IntPtr hdcMem = CreateCompatibleDC(hdcScreen);
        var bmi = new BITMAPINFO
        {
            bmiHeader = new BITMAPINFOHEADER
            {
                biSize = 40,
                biWidth = w,
                biHeight = -h,          // top-down
                biPlanes = 1,
                biBitCount = 32,
                biCompression = 0,      // BI_RGB
            },
        };
        IntPtr bits;
        IntPtr hbmp = CreateDIBSection(hdcScreen, ref bmi, 0, out bits, IntPtr.Zero, 0);
        if (hbmp == IntPtr.Zero || bits == IntPtr.Zero)
        {
            DeleteDC(hdcMem);
            ReleaseDC(IntPtr.Zero, hdcScreen);
            return false;
        }

        SelectObject(hdcMem, hbmp);
        bool ok = PrintWindow(hwnd, hdcMem, 2);

        // 写 BMP：文件头(14) + 信息头(40) + 像素(w*h*4)
        int dataSize = w * h * 4;
        using (var fs = new FileStream(path, FileMode.Create))
        using (var bw = new BinaryWriter(fs))
        {
            bw.Write((byte)'B'); bw.Write((byte)'M');
            bw.Write(54 + dataSize);
            bw.Write(0);
            bw.Write(54);
            bw.Write(bmi.bmiHeader.biSize);
            bw.Write(w); bw.Write(h);
            bw.Write((ushort)1);
            bw.Write((ushort)32);
            bw.Write(0u);
            bw.Write((uint)dataSize);
            bw.Write(0); bw.Write(0);
            bw.Write(0u); bw.Write(0u);
            var buffer = new byte[dataSize];
            Marshal.Copy(bits, buffer, 0, dataSize);
            bw.Write(buffer);
        }

        DeleteObject(hbmp);
        DeleteDC(hdcMem);
        ReleaseDC(IntPtr.Zero, hdcScreen);
        return ok;
    }
}
