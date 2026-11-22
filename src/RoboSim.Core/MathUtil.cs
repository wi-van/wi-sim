using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 数学工具：角度换算、DH 矩阵、位姿构造、固定轴 RPY 欧拉角。
/// 约定：System.Numerics 是行向量约定（v' = v·M，平移存于 M41/M42/M43），
/// 因此经典列向量 DH 变换 A = Rz(θ)·Tz(d)·Tx(a)·Rx(α) 对应行向量矩阵
/// Aᵀ = Rx(−α)·Tx(a)·Tz(d)·Rz(−θ)。
/// </summary>
public static class MathUtil
{
    public const float Deg2Rad = MathF.PI / 180f;
    public const float Rad2Deg = 180f / MathF.PI;

    public static float Clamp(float v, float lo, float hi) => MathF.Min(MathF.Max(v, lo), hi);

    public static float WrapPi(float rad)
    {
        rad %= 2f * MathF.PI;
        if (rad > MathF.PI) rad -= 2f * MathF.PI;
        if (rad < -MathF.PI) rad += 2f * MathF.PI;
        return rad;
    }

    /// <summary>
    /// 经典 DH 变换（列向量约定 A = Rz(θ)·Tz(d)·Tx(a)·Rx(α)）的行向量形式。
    /// System.Numerics 的 CreateRotationX(β) 即列约定 Rx(β) 的转置（= Rx(−β)），
    /// 因此行向量形式为同号反序：Aᵀ = Rx(α)·Tx(a)·Tz(d)·Rz(θ)。角度一律用度。
    /// </summary>
    public static Matrix4x4 Dh(float a, float alphaDeg, float d, float thetaDeg)
    {
        return Matrix4x4.CreateRotationX(alphaDeg * Deg2Rad)
             * Matrix4x4.CreateTranslation(a, 0f, 0f)
             * Matrix4x4.CreateTranslation(0f, 0f, d)
             * Matrix4x4.CreateRotationZ(thetaDeg * Deg2Rad);
    }

    /// <summary>由旋转 + 平移构造齐次位姿矩阵。</summary>
    public static Matrix4x4 Pose(Quaternion rot, Vector3 t)
    {
        var m = Matrix4x4.CreateFromQuaternion(rot);
        m.M41 = t.X; m.M42 = t.Y; m.M43 = t.Z;
        return m;
    }

    /// <summary>固定轴 RPY 输入（roll/pitch/yaw，度），内部矩阵 M = Rz(y)·Ry(p)·Rx(r)（行向量形式）。</summary>
    public static Matrix4x4 Rpy(float rollDeg, float pitchDeg, float yawDeg)
    {
        return Matrix4x4.CreateRotationZ(yawDeg * Deg2Rad)
             * Matrix4x4.CreateRotationY(pitchDeg * Deg2Rad)
             * Matrix4x4.CreateRotationX(rollDeg * Deg2Rad);
    }

    /// <summary>把旋转矩阵分解成固定轴 RPY（度），Rpy 的逆（|pitch| &lt; 90° 时有效）。</summary>
    public static (float roll, float pitch, float yaw) ToRpyDeg(Quaternion q)
    {
        var m = Matrix4x4.CreateFromQuaternion(q);
        // M = Rz_col(−y)·Ry_col(−p)·Rx_col(−r)（见 Rpy 注释）：
        // M31 = sin(p), M32 = −cos(p)sin(r), M33 = cos(p)cos(r),
        // M11 = cos(y)cos(p), M21 = −sin(y)cos(p)
        float pitch = MathF.Asin(MathUtil.Clamp(m.M31, -1f, 1f));
        float roll = MathF.Atan2(-m.M32, m.M33);
        float yaw = MathF.Atan2(-m.M21, m.M11);
        return (roll * Rad2Deg, pitch * Rad2Deg, yaw * Rad2Deg);
    }

    /// <summary>返回把局部 X 轴对齐到目标方向的旋转四元数。</summary>
    public static Quaternion AlignTo(Vector3 dir)
    {
        var d = dir.LengthSquared() < 1e-12f ? Vector3.UnitX : Vector3.Normalize(dir);
        float c = d.X; // dot(UnitX, d)
        if (c > 0.9999f) return Quaternion.Identity;
        if (c < -0.9999f) return Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI);
        var axis = Vector3.Normalize(Vector3.Cross(Vector3.UnitX, d));
        return Quaternion.CreateFromAxisAngle(axis, MathF.Acos(c));
    }
}
