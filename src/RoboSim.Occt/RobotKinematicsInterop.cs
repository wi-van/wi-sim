using System.Runtime.InteropServices;

namespace RoboSim.Rendering;

/// <summary>RobotKinematics.dll（原生 DH 正运动学）的 P/Invoke 声明。</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct RkDh
{
    public double a;      // 连杆长度 (m)
    public double alpha;  // 连杆扭角 (deg)
    public double d;      // 连杆偏距 (m)
    public double theta;  // 关节角偏置 (deg)
}

internal static class RobotKinematics
{
    [DllImport("RobotKinematics.dll", CallingConvention = CallingConvention.Cdecl)]
    internal static extern int rk_forward(
        [In] double[] jointDeg,
        [In] RkDh[] dh,
        [In] double[] direction,
        [Out] double[] pose);
}
