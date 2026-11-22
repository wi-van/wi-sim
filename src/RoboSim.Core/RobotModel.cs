namespace RoboSim.Core;

/// <summary>标准 DH 参数行（长度单位 m，角度单位度）。</summary>
public readonly record struct DhRow(float A, float AlphaDeg, float D, float ThetaOffsetDeg);

/// <summary>
/// 6 轴机器人模型（PUMA 型球腕结构，尺寸仿 ABB IRB 120）。
/// 本类只放【结构数据】；正/逆运动学等算法请实现到 Kinematics / InverseKinematics 里。
/// </summary>
public sealed class RobotModel
{
    public const int Dof = 6;

    //  a(m)   α(deg)   d(m)    θ 偏置(deg)
    public static readonly DhRow[] DhTable =
    {
        new DhRow(0f,      0f,  0.29f, 0f),   // 轴1：竖直回转
        new DhRow(0.27f,  -90f, 0f,    0f),   // 轴2：肘部（上臂长 a2=0.27）
        new DhRow(0f,     +90f, 0f,    0f),   // 轴3：肘部
        new DhRow(0f,     -90f, 0.30f, 0f),   // 轴4：前臂长 d4=0.30，腕心 O4
        new DhRow(0f,     +90f, 0f,    0f),   // 轴5：腕
        new DhRow(0f,      0f,  0.10f, 0f),   // 轴6：法兰/工具，TCP 在 O6
    };

    public static readonly float[] LowerDeg = { -170f, -100f, -110f, -160f, -120f, -400f };
    public static readonly float[] UpperDeg = { +170f, +110f, +70f,  +160f, +120f, +400f };
    public static readonly float[] HomeDeg  = { 0f, 0f, 0f, 0f, 0f, 0f };

    /// <summary>各关节球半径（m），索引 0 不用。</summary>
    public static readonly float[] JointRadius = { 0f, 0.10f, 0.09f, 0.085f, 0.08f, 0.06f, 0.055f };

    public string Name { get; } = "R6-300";
    public float D1 => DhTable[0].D;
    public float A2 => DhTable[1].A;
    public float D4 => DhTable[3].D;
    public float D6 => DhTable[5].D;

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
