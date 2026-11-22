using System.Numerics;

namespace RoboSim.Rendering;

/// <summary>渲染层工具：System.Numerics → 原生接口的数据转换与颜色常量。</summary>
public static class OcctUtil
{
    /// <summary>Matrix4x4 → 4x4 行主序 double[16]（原生侧再转置成 gp_Trsf）。</summary>
    public static double[] ToRowMajor16(Matrix4x4 m) => new[]
    {
        (double)m.M11, m.M12, m.M13, m.M14,
        m.M21, m.M22, m.M23, m.M24,
        m.M31, m.M32, m.M33, m.M34,
        m.M41, m.M42, m.M43, m.M44,
    };

    // 颜色（RGB 0..1）
    public static readonly (double R, double G, double B) LinkColor = (0.275, 0.510, 0.706);      // steelblue
    public static readonly (double R, double G, double B) CollideColor = (0.85, 0.08, 0.08);      // 红
    public static readonly (double R, double G, double B) BaseColor = (0.42, 0.42, 0.45);         // 灰
    public static readonly (double R, double G, double B) BoxColor = (1.0, 0.55, 0.0);            // 橙
    public static readonly (double R, double G, double B) SphereColor = (0.12, 0.56, 1.0);        // 蓝
    public static readonly (double R, double G, double B) CylinderColor = (0.85, 0.15, 0.75);     // 品红
}
