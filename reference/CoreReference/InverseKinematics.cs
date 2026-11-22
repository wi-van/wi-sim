using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 解析逆解（Pieper 法），适用于本机器人的 DH 结构（α: 0/−90/+90/−90/+90/0）。
/// 推导（经典列向量约定，代码以行向量形式实现）：
///   腕心 W = O4 = p − d6·ẑ6（ẑ6 = 工具轴 = R 的第三行）。
///   平面几何：W − O2 = a2·u(θ2) + d4·u(θ2 + φ3)，φ3 = 90° − θ3。
///   肘部三角：cosφ3 = (R² − a2² − d4²)/(2·a2·d4)；
///             θ2 = atan2(z1,x1) − β，sinβ = d4·sinφ3/R。
///   腕部 ZYZ：R36 = Rz(θ4)·Ry(θ5)·Rz(θ6)，行向量形式 M = R36ᵀ = Rz(−θ6)·Ry(−θ5)·Rz(−θ4)；
///             b = acos(M33) = −θ5，a = atan2(M23,M13) = −θ6，c = atan2(M32,−M31) = −θ4。
/// </summary>
public static class InverseKinematics
{
    public readonly record struct IkResult(bool Ok, float[]? Joints, string Message)
    {
        public static IkResult Fail(string msg) => new(false, null, msg);
    }

    /// <summary>
    /// 求解 IK。targetPos/targetRot 为末端 TCP 位姿；currentDeg 用于在多个分支中
    /// （肩×肘×腕）选离当前姿态最近且满足关节限位的解。
    /// </summary>
    public static IkResult Solve(RobotModel robot, Vector3 targetPos, Quaternion targetRot,
                                 float[]? currentDeg = null)
    {
        var R = Matrix4x4.CreateFromQuaternion(targetRot);
        var z6 = new Vector3(R.M31, R.M32, R.M33);          // 行向量约定：第三行 = 工具轴世界方向
        var W = targetPos - robot.D6 * z6;                  // 腕心
        float d1 = robot.D1, a2 = robot.A2, d4 = robot.D4;

        var candidates = new List<float[]>();
        foreach (int shoulder in new[] { 0, 1 })
        {
            float q1 = shoulder == 0 ? MathF.Atan2(W.Y, W.X) : MathF.Atan2(-W.Y, -W.X);

            // 平面坐标（X1-Z1 平面）
            float x1 = W.X * MathF.Cos(q1) + W.Y * MathF.Sin(q1);
            float z1 = W.Z - d1;
            float R2 = MathF.Sqrt(x1 * x1 + z1 * z1);
            float cosPhi = (R2 * R2 - a2 * a2 - d4 * d4) / (2f * a2 * d4);
            if (cosPhi < -1f || cosPhi > 1f) continue;

            foreach (bool elbowUp in new[] { false, true })
            {
                float phi = MathF.Acos(cosPhi);
                if (elbowUp) phi = -phi;
                float q3 = 90f * MathUtil.Deg2Rad - phi;    // φ3 = 90° − θ3
                float beta = MathF.Asin(d4 * MathF.Sin(phi) / R2);
                float q2 = MathF.Atan2(z1, x1) - beta;

                var T03 = robot.Forward(new[]
                {
                    q1 * MathUtil.Rad2Deg, q2 * MathUtil.Rad2Deg, q3 * MathUtil.Rad2Deg, 0f, 0f, 0f,
                })[3];

                // 行向量形式：v3ᵀ = v6ᵀ·M36，wᵀ = v3ᵀ·T03  ⇒  M36 = R·T03ᵀ
                var M = Matrix4x4.Multiply(R, Matrix4x4.Transpose(T03));
                // M = Rz(−θ6)·Ry(−θ5)·Rz(−θ4)（标准矩阵），ZYZ 参数 (a,b,c) = (−θ6,−θ5,−θ4)
                float b = MathF.Acos(MathUtil.Clamp(M.M33, -1f, 1f));
                float a = MathF.Atan2(M.M23, M.M13);
                float c = MathF.Atan2(M.M32, -M.M31);

                if (MathF.Abs(MathF.Sin(b)) < 1e-4f)
                {
                    // 腕部奇异（θ5≈0 或 ±180°）：θ4 与 θ6 耦合
                    float ang = MathF.Atan2(M.M21, M.M11);   // 可观测的 θ4±θ6 组合
                    float q4 = currentDeg is { Length: 6 } ? currentDeg[3] * MathUtil.Deg2Rad : 0f;
                    if (M.M33 > 0f)
                        Add(candidates, q1, q2, q3, q4, 0f, -ang - q4);
                    else
                        Add(candidates, q1, q2, q3, q4, MathF.PI, q4 - ang);
                }
                else
                {
                    Add(candidates, q1, q2, q3, -c, -b, -a);                       // 主支（腕向下偏）
                    Add(candidates, q1, q2, q3,                                      // 副支
                        MathUtil.WrapPi(-c + MathF.PI), b, MathUtil.WrapPi(-a + MathF.PI));
                }
            }
        }

        if (candidates.Count == 0)
            return IkResult.Fail($"目标超出工作空间（腕心距离 {MathF.Sqrt(MathF.Pow(W.Z - d1, 2) + W.X * W.X + W.Y * W.Y):F3} m，"
                                 + $"可行区间 [{MathF.Abs(a2 - d4):F3}, {a2 + d4:F3}] m）");

        // 选离当前姿态最近且满足限位的解
        float[]? best = null;
        float bestCost = float.PositiveInfinity;
        foreach (var cand in candidates)
        {
            var norm = RobotModel.ClampJoints(cand);
            if (!RobotModel.WithinLimits(norm)) continue;
            float cost = 0f;
            if (currentDeg is { Length: 6 })
                for (int i = 0; i < 6; i++)
                    cost += MathF.Abs(MathUtil.WrapPi((norm[i] - currentDeg[i]) * MathUtil.Deg2Rad));
            if (cost < bestCost) { bestCost = cost; best = norm; }
        }
        return best is null
            ? IkResult.Fail("解超出关节限位")
            : new IkResult(true, best, "OK");
    }

    private static void Add(List<float[]> candidates,
        float q1, float q2, float q3, float q4, float q5, float q6)
    {
        candidates.Add(new[]
        {
            q1 * MathUtil.Rad2Deg, q2 * MathUtil.Rad2Deg, q3 * MathUtil.Rad2Deg,
            q4 * MathUtil.Rad2Deg, q5 * MathUtil.Rad2Deg, q6 * MathUtil.Rad2Deg,
        });
    }
}
