using System.Numerics;

namespace RoboSim.Core;

/// <summary>标准 DH 参数行（长度单位 m，角度单位度）。</summary>
public readonly record struct DhRow(float A, float AlphaDeg, float D, float ThetaOffsetDeg);

/// <summary>
/// 6 轴机器人（PUMA 型球腕结构，尺寸仿 ABB IRB 120）。
/// DH 表（经典列向量约定，代码里以行向量形式实现）：
///   1 轴竖直（Z1=Z0），2/3 轴水平，4/5/6 轴交于腕心 O4，工具沿 Z5。
/// 位姿链：T0_i = T0_{i-1}·A_i，T0_i 把链节 i 坐标映射到基座。
/// </summary>
public sealed class RobotModel
{
    public const int Dof = 6;

    //  a(m)   α(deg)   d(m)    θ 偏置(deg)
    public static readonly DhRow[] DhTable =
    {
        new DhRow(0f,      0f,  0.29f, 0f),   // 轴1：竖直回转
        new DhRow(0.27f,  -90f, 0f,    0f),   // 轴2：肘部（上臂长 a2=0.27）
        new DhRow(0f,     +90f, 0f,    0f),   // 轴3：肘部（前臂方向由 θ3 决定）
        new DhRow(0f,     -90f, 0.30f, 0f),   // 轴4：前臂长 d4=0.30，腕心 O4
        new DhRow(0f,     +90f, 0f,    0f),   // 轴5：腕
        new DhRow(0f,      0f,  0.10f, 0f),   // 轴6：法兰/工具，TCP 在 O6
    };

    public static readonly float[] LowerDeg = { -170f, -100f, -110f, -160f, -120f, -400f };
    public static readonly float[] UpperDeg = { +170f, +110f, +70f,  +160f, +120f, +400f };
    public static readonly float[] HomeDeg  = { 0f, 0f, 0f, 0f, 0f, 0f };

    public string Name { get; } = "R6-300";
    public float D1 => DhTable[0].D;
    public float A2 => DhTable[1].A;
    public float D4 => DhTable[3].D;
    public float D6 => DhTable[5].D;

    /// <summary>
    /// 正运动学：q 为 6 个关节角（度），返回 7 个位姿 T0_0 … T0_6。
    /// 行向量约定：v0 = v_i·T0_i，链式关系 T0_i = A_i·T0_{i-1}（新矩阵左乘）。
    /// </summary>
    public Matrix4x4[] Forward(float[] qDeg)
    {
        if (qDeg.Length != Dof) throw new ArgumentException("需要 6 个关节角", nameof(qDeg));
        var t = new Matrix4x4[Dof + 1];
        t[0] = Matrix4x4.Identity;
        for (int i = 0; i < Dof; i++)
        {
            var dh = DhTable[i];
            t[i + 1] = MathUtil.Dh(dh.A, dh.AlphaDeg, dh.D, qDeg[i] + dh.ThetaOffsetDeg) * t[i];
        }
        return t;
    }

    /// <summary>末端位姿（位置 + 旋转四元数）。</summary>
    public (Vector3 pos, Quaternion rot) EndEffector(float[] qDeg)
    {
        var t = Forward(qDeg)[Dof];
        return (t.Translation, Quaternion.CreateFromRotationMatrix(t));
    }

    /// <summary>关节角限制到行程范围。</summary>
    public static float[] ClampJoints(float[] qDeg)
    {
        var r = new float[Dof];
        for (int i = 0; i < Dof; i++)
            r[i] = MathUtil.Clamp(qDeg[i], LowerDeg[i], UpperDeg[i]);
        return r;
    }

    /// <summary>目标是否在各关节行程内。</summary>
    public static bool WithinLimits(float[] qDeg)
    {
        for (int i = 0; i < Dof; i++)
            if (qDeg[i] < LowerDeg[i] - 1e-3f || qDeg[i] > UpperDeg[i] + 1e-3f)
                return false;
        return true;
    }
}
