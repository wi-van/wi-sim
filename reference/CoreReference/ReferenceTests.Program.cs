using System.Numerics;
using RoboSim.Core;

// ---------- 迷你测试框架 ----------
int passed = 0, failed = 0;
void Check(string name, bool ok, string? detail = null)
{
    if (ok) { passed++; Console.WriteLine($"  [PASS] {name}"); }
    else { failed++; Console.WriteLine($"  [FAIL] {name}  {detail}"); }
}
void Section(string s) => Console.WriteLine($"\n==== {s} ====");

bool Near(Vector3 a, Vector3 b, float tol) => (a - b).Length() < tol;
bool NearRot(Quaternion a, Quaternion b, float tolRad)
{
    float dot = MathF.Abs(Quaternion.Dot(a, b));
    dot = Math.Clamp(dot, 0f, 1f);
    return 2f * MathF.Acos(dot) < tolRad;
}
float MatE(Matrix4x4 m, int idx) => idx switch
{
    0 => m.M11, 1 => m.M12, 2 => m.M13, 3 => m.M14,
    4 => m.M21, 5 => m.M22, 6 => m.M23, 7 => m.M24,
    8 => m.M31, 9 => m.M32, 10 => m.M33, 11 => m.M34,
    12 => m.M41, 13 => m.M42, 14 => m.M43, _ => m.M44,
};

// ---------- 1. 正运动学 ----------
Section("正运动学 FK");
var robot = new RobotModel();

{
    var q = (float[])RobotModel.HomeDeg.Clone();
    var (pos, rot) = robot.EndEffector(q);
    // q=0 时：O6 = (a2, 0, d1+d4+d6) = (0.27, 0, 0.69)，姿态单位阵
    Check("home 位姿位置", Near(pos, new Vector3(0.27f, 0f, 0.69f), 1e-4f), $"got {pos}");
    Check("home 位姿姿态", NearRot(rot, Quaternion.Identity, 1e-4f), $"got {rot}");
}

{
    // 链式一致性：A_{i+1}·T0_i == T0_{i+1}（行向量约定，新矩阵左乘）
    var rng = new Random(1);
    var q = new float[6];
    bool ok = true;
    for (int i = 0; i < 6; i++) q[i] = (float)(rng.NextDouble() * 120 - 60);
    var t = robot.Forward(q);
    for (int i = 0; i < 6; i++)
    {
        var dh = RobotModel.DhTable[i];
        var expected = MathUtil.Dh(dh.A, dh.AlphaDeg, dh.D, q[i] + dh.ThetaOffsetDeg) * t[i];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
                if (MathF.Abs(MatE(expected, r * 4 + c) - MatE(t[i + 1], r * 4 + c)) > 1e-5f) ok = false;
    }
    Check("FK 链式一致性", ok);
}

{
    // TCP 在 6 轴轴线上：只转 q6 位置不变，姿态绕 Z 旋转
    var (p0, _) = robot.EndEffector(new[] { 0f, 30f, -20f, 10f, 40f, 0f });
    var (p1, r1) = robot.EndEffector(new[] { 0f, 30f, -20f, 10f, 40f, 90f });
    Check("q6 旋转位置不变", Near(p0, p1, 1e-4f), $"p0={p0} p1={p1}");
    var (rpy0x, _, _) = MathUtil.ToRpyDeg(r1);
    _ = rpy0x;
}

{
    // RPY 往返：Rpy → 四元数 → ToRpyDeg 应还原
    var rng = new Random(7);
    bool ok = true;
    for (int k = 0; k < 50; k++)
    {
        float r = (float)(rng.NextDouble() * 360 - 180);
        float p = (float)(rng.NextDouble() * 160 - 80);
        float y = (float)(rng.NextDouble() * 360 - 180);
        var q = Quaternion.CreateFromRotationMatrix(MathUtil.Rpy(r, p, y));
        var (r2, p2, y2) = MathUtil.ToRpyDeg(q);
        float Wrap(float a) => (MathF.Abs(a % 360 + 540) % 360 - 180) switch
        {
            float v when v <= -180f => v + 360f,
            float v when v >= 180f => v - 360f,
            float v => v,
        };
        if (MathF.Abs(Wrap(r - r2)) > 0.5f || MathF.Abs(p - p2) > 0.5f || MathF.Abs(Wrap(y - y2)) > 0.5f)
        {
            ok = false;
            if (k < 3) Console.WriteLine($"    rpy 往返失败: ({r:F1},{p:F1},{y:F1}) -> ({r2:F1},{p2:F1},{y2:F1})");
        }
    }
    Check("RPY 往返一致", ok);
}

// ---------- 2. 逆运动学 ----------
Section("逆运动学 IK");
{
    // 已知目标：home 位姿
    var res = InverseKinematics.Solve(robot, new Vector3(0.27f, 0f, 0.69f), Quaternion.Identity);
    Check("IK(home) 成功", res.Ok, res.Message);
    if (res.Ok)
    {
        var q = res.Joints!;
        var (p, r) = robot.EndEffector(q);
        Check("IK(home) 位置闭合", Near(p, new Vector3(0.27f, 0f, 0.69f), 5e-4f), $"p={p}");
        Check("IK(home) 姿态闭合", NearRot(r, Quaternion.Identity, 1e-2f));
    }
}

{
    // 随机关节往返：fk(q) → ik → fk 应与目标一致
    var rng = new Random(42);
    int okCount = 0, total = 200;
    float maxPosErr = 0f, maxRotErr = 0f;
    for (int k = 0; k < total; k++)
    {
        var q = new float[6];
        for (int i = 0; i < 6; i++)
        {
            float lo = RobotModel.LowerDeg[i] * 0.7f, hi = RobotModel.UpperDeg[i] * 0.7f;
            q[i] = lo + (float)rng.NextDouble() * (hi - lo);
        }
        // 避开腕部奇异区
        if (MathF.Abs(q[4]) < 20f) q[4] = q[4] < 0 ? -20f : 20f;

        var (pos, rot) = robot.EndEffector(q);
        var res = InverseKinematics.Solve(robot, pos, rot, q);
        if (!res.Ok) continue;
        var (p2, r2) = robot.EndEffector(res.Joints!);
        float pe = (p2 - pos).Length();
        float re = 2f * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(r2, rot)), 0f, 1f));
        if (pe < 5e-4f && re < 1e-2f) okCount++;
        maxPosErr = MathF.Max(maxPosErr, pe);
        maxRotErr = MathF.Max(maxRotErr, re);
    }
    Check($"IK 随机往返 {okCount}/{total}", okCount >= total - 2,
          $"maxPosErr={maxPosErr:E2} maxRotErr={maxRotErr:E2}");
}

{
    // 超出工作空间应报错
    var res = InverseKinematics.Solve(robot, new Vector3(3f, 0f, 0.5f), Quaternion.Identity);
    Check("IK 超工作空间返回失败", !res.Ok, res.Message);
}

{
    // 应用场景：抓球（工具朝下 Ry(180°)）
    var target = Quaternion.CreateFromRotationMatrix(Matrix4x4.CreateRotationY(MathF.PI));
    var res = InverseKinematics.Solve(robot, new Vector3(0.42f, 0.14f, 0.50f), target,
                                      RobotModel.HomeDeg);
    Check("IK 抓球目标成功", res.Ok, res.Message);
    if (res.Ok)
    {
        var (p, r) = robot.EndEffector(res.Joints!);
        Check("IK 抓球位置闭合", Near(p, new Vector3(0.42f, 0.14f, 0.50f), 5e-4f), $"p={p}");
        Check("IK 抓球姿态闭合(工具朝下)", NearRot(r, target, 1e-2f));
        Check("IK 抓球解在限位内", RobotModel.WithinLimits(res.Joints!), string.Join(",", res.Joints!.Select(x => $"{x:F1}")));
    }
}

// ---------- 3. 碰撞检测 ----------
Section("碰撞检测");
{
    var a = new Obb(Vector3.Zero, new Vector3(1, 1, 1), Quaternion.Identity);
    var b = new Obb(new Vector3(1.9f, 0, 0), new Vector3(1, 1, 1), Quaternion.Identity);
    bool hit = Collision.ObbObb(a, b, out float depth, out var n);
    Check("盒-盒重叠", hit && MathF.Abs(depth - 0.1f) < 1e-3f, $"depth={depth}");
    Check("盒-盒法向", Near(n, Vector3.UnitX, 1e-4f), $"n={n}");

    var c = new Obb(new Vector3(2.1f, 0, 0), new Vector3(1, 1, 1), Quaternion.Identity);
    Check("盒-盒分离", !Collision.ObbObb(a, c, out _, out _));

    var d = new Obb(new Vector3(1.0f, 0, 0), new Vector3(1, 1, 1),
        Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 4));
    Check("盒-盒旋转重叠", Collision.ObbObb(a, d, out depth, out _) && depth > 0f, $"depth={depth}");
}

{
    var s = new Sphere(new Vector3(1.2f, 0, 0), 0.3f);
    var box = new Obb(Vector3.Zero, new Vector3(1, 1, 1), Quaternion.Identity);
    bool hit = Collision.SphereObb(s, box, out float depth, out var n);
    Check("球-盒穿透深度", hit && MathF.Abs(depth - 0.1f) < 1e-3f, $"depth={depth}");
    Check("球-盒法向", Near(n, Vector3.UnitX, 1e-4f), $"n={n}");

    var far = new Sphere(new Vector3(1.6f, 0, 0), 0.3f);
    Check("球-盒分离", !Collision.SphereObb(far, box, out _, out _));

    bool h2 = Collision.SphereSphere(new Sphere(Vector3.Zero, 0.5f),
        new Sphere(new Vector3(0.4f, 0, 0), 0.2f), out float d2, out _);
    Check("球-球重叠", h2 && MathF.Abs(d2 - 0.3f) < 1e-3f, $"depth={d2}");
}

// ---------- 4. 场景 ----------
Section("场景碰撞");
{
    var st = Station.CreateDemo();
    var home = (float[])RobotModel.HomeDeg.Clone();
    Check("演示场景 home 无碰撞", st.EvaluateCollisions(home).Count == 0,
          string.Join("; ", st.EvaluateCollisions(home).Select(p => $"{p.A}↔{p.B}")));

    // 在 TCP 位置放临时球，必须命中
    var ee = st.Robot.EndEffector(home).pos;
    st.Obstacles.Add(new Obstacle
    {
        Name = "临时球", Kind = ObstacleKind.Sphere, Position = ee, Size = new Vector3(0.1f, 0.1f, 0.1f),
    });
    var pairs = st.EvaluateCollisions(home);
    Check("TCP 处障碍物被检出", pairs.Any(p => p.B == "临时球"),
          string.Join("; ", pairs.Select(p => $"{p.A}↔{p.B}({p.Depth:F3})")));

    // 抓球目标姿态：TCP 压到小球顶部 → 应检出 小球
    st.Obstacles.RemoveAll(o => o.Name == "临时球");
    var down = Quaternion.CreateFromRotationMatrix(Matrix4x4.CreateRotationY(MathF.PI));
    var ik = InverseKinematics.Solve(st.Robot, new Vector3(0.42f, 0.14f, 0.50f), down, home);
    Check("抓球 IK 成功", ik.Ok, ik.Message);
    if (ik.Ok)
    {
        var p2 = st.EvaluateCollisions(ik.Joints!);
        Check("抓球检出碰撞(小球)", p2.Any(p => p.B == "小球"),
              string.Join("; ", p2.Select(p => $"{p.A}↔{p.B}({p.Depth:F3})")));
    }
}

// ---------- 5. 路径规划 ----------
Section("PTP 路径规划");
{
    var q0 = new[] { 0f, 0f, 0f, 0f, 0f, 0f };
    var q1 = new[] { 90f, -45f, 30f, 10f, 20f, 5f };
    var plan = new MotionPlan(q0, q1, 60f, 240f);
    Check("时长为正", plan.Duration > 0f, $"T={plan.Duration}");
    var s0 = plan.Sample(0f);
    var s1 = plan.Sample(plan.Duration);
    bool endpoints = true, monotonic = true;
    for (int i = 0; i < 6; i++)
    {
        endpoints &= MathF.Abs(s0[i] - q0[i]) < 1e-4f && MathF.Abs(s1[i] - q1[i]) < 1e-4f;
        float prev = q0[i];
        for (int k = 1; k <= 10; k++)
        {
            float v = plan.Sample(plan.Duration * k / 10f)[i];
            if (q1[i] >= q0[i] && v + 1e-4f < prev) monotonic = false;
            if (q1[i] < q0[i] && v - 1e-4f > prev) monotonic = false;
            prev = v;
        }
    }
    Check("端点精确", endpoints);
    Check("各关节单调", monotonic);
}

// ---------- 汇总 ----------
Console.WriteLine($"\n==== 结果: {passed} 通过, {failed} 失败 ====");
return failed == 0 ? 0 : 1;
