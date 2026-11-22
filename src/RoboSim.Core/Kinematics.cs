using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 正运动学。
///
/// 约定：
///  · System.Numerics 采用行向量约定（v' = v·M），平移存放在 M41/M42/M43；
///  · MathUtil.Dh(a, α, d, θ) 已给出经典 DH 变换的行向量形式
///    （CreateRotationX(α)·Tx(a)·Tz(d)·Rz(θ)）；
///  · 链式关系为 T0_i = A_i · T0_{i-1}（新矩阵左乘）；
///  · 返回 7 个位姿 T0_0…T0_6，渲染层给链节 i 用的是 T0_{i-1}；
///  · 参考实现见 reference/CoreReference/RobotModel.cs 的 Forward()。
/// </summary>
public static class Kinematics
{
    /// <summary>
    /// 正运动学：q 为 6 个关节角（度），返回 7 个位姿 T0_0 … T0_6。
    /// </summary>
    public static Matrix4x4[] Forward(RobotModel robot, float[] qDeg)
    {
        if (qDeg.Length != RobotModel.Dof)
            throw new ArgumentException("需要 6 个关节角", nameof(qDeg));

        var t = new Matrix4x4[RobotModel.Dof + 1];
        t[0] = Matrix4x4.Identity;
        for (int i = 0; i < RobotModel.Dof; i++)
        {
            var dh = RobotModel.DhTable[i];
            t[i + 1] = MathUtil.Dh(dh.A, dh.AlphaDeg, dh.D, qDeg[i] + dh.ThetaOffsetDeg) * t[i];
        }
        return t;
    }

    /// <summary>末端位姿（位置 + 旋转四元数）。</summary>
    public static (Vector3 pos, Quaternion rot) EndEffector(RobotModel robot, float[] qDeg)
    {
        var t = Forward(robot, qDeg)[RobotModel.Dof];
        return (t.Translation, Quaternion.CreateFromRotationMatrix(t));
    }
}
