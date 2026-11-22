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

// ---------- 1. 结构数据 ----------
Section("机器人结构数据");
var robot = new RobotModel();
Check("Dof = 6", RobotModel.Dof == 6);
Check("DH 表 6 行", RobotModel.DhTable.Length == 6);
Check("限位数组 6 组", RobotModel.LowerDeg.Length == 6 && RobotModel.UpperDeg.Length == 6);
Check("home 位姿在限位内", RobotModel.WithinLimits(RobotModel.HomeDeg));
Check("home 全零", RobotModel.HomeDeg.All(q => q == 0f));

Section("场景结构");
var station = Station.CreateDemo();
Check("4 个障碍物", station.Obstacles.Count == 4);
Check("障碍物命名", station.Obstacles.Select(o => o.Name).SequenceEqual(new[] { "工作台", "工件箱", "小球", "立柱" }));
Check("当前关节 6 个", station.Joints.Length == 6);

// ---------- 2. 数学工具（渲染/算法共享的基础设施） ----------
Section("数学工具");
{
    // DH 单位变换 = 单位阵
    var id = MathUtil.Dh(0f, 0f, 0f, 0f);
    bool isId = true;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
        {
            float v = i == j ? 1f : 0f;
            float got = (i, j) switch
            {
                (0, 0) => id.M11, (0, 1) => id.M12, (0, 2) => id.M13, (0, 3) => id.M14,
                (1, 0) => id.M21, (1, 1) => id.M22, (1, 2) => id.M23, (1, 3) => id.M24,
                (2, 0) => id.M31, (2, 1) => id.M32, (2, 2) => id.M33, (2, 3) => id.M34,
                (3, 3) => id.M44,
                _ => 0f,
            };
            if (MathF.Abs(got - v) > 1e-5f) isId = false;
        }
    Check("DH(0,0,0,0)=单位阵", isId);

    // 纯平移 a
    var ta = MathUtil.Dh(0.27f, 0f, 0f, 0f);
    Check("DH(a) 平移", Near(new Vector3(ta.M41, ta.M42, ta.M43), new Vector3(0.27f, 0f, 0f), 1e-4f));

    // RPY 往返
    var rng = new Random(7);
    bool ok = true;
    for (int k = 0; k < 30; k++)
    {
        float r = (float)(rng.NextDouble() * 360 - 180);
        float p = (float)(rng.NextDouble() * 160 - 80);
        float y = (float)(rng.NextDouble() * 360 - 180);
        var q = Quaternion.CreateFromRotationMatrix(MathUtil.Rpy(r, p, y));
        var (r2, p2, y2) = MathUtil.ToRpyDeg(q);
        float Wrap(float a) => MathF.Abs(a % 360 + 540) % 360 - 180;
        if (MathF.Abs(Wrap(r - r2)) > 0.5f || MathF.Abs(p - p2) > 0.5f || MathF.Abs(Wrap(y - y2)) > 0.5f)
            ok = false;
    }
    Check("RPY 往返一致", ok);
}

// ---------- 3. 算法骨架（当前为 TODO 桩，验证其占位行为） ----------
Section("算法骨架（TODO 桩）");
{
    var t = Kinematics.Forward(robot, RobotModel.HomeDeg);
    Check("Forward 返回 7 个位姿", t.Length == 7);
    Check("Forward 首页位姿为单位阵", t[0] == Matrix4x4.Identity);
    Check("Forward 链节随关节角变化", Kinematics.Forward(robot, new[] { 45f, 0f, 0f, 0f, 0f, 0f })[1] != t[1]);

    var (pos, rot) = Kinematics.EndEffector(robot, RobotModel.HomeDeg);
    Check("EndEffector 与末节位姿一致", Near(pos, t[RobotModel.Dof].Translation, 1e-5f) &&
          MathF.Abs(Quaternion.Dot(rot, Quaternion.CreateFromRotationMatrix(t[RobotModel.Dof]))) > 0.999f);

    var ik = InverseKinematics.Solve(robot, new Vector3(0.42f, 0.14f, 0.50f), Quaternion.Identity);
    Check("InverseKinematics 桩：返回未实现", !ik.Ok && ik.Message.Contains("TODO"));

    Check("CollisionDetector 桩：空列表", CollisionDetector.Evaluate(station, RobotModel.HomeDeg).Count == 0);

    var plan = new MotionPlan(new[] { 0f, 0f, 0f, 0f, 0f, 0f }, new[] { 90f, -45f, 30f, 10f, 20f, 5f });
    Check("MotionPlan 桩：时长为 0（待实现）", plan.Duration == 0f);
    Check("MotionPlan 桩：采样返回起点", plan.Sample(1f).All(q => q == 0f));
}

// ---------- 汇总 ----------
Console.WriteLine($"\n==== 结果: {passed} 通过, {failed} 失败 ====");
return failed == 0 ? 0 : 1;
