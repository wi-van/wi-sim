using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 解析逆解（骨架 —— 由你实现）。
/// 机器人是 PUMA 型球腕结构（α: 0/−90/+90/−90/+90/0），可用 Pieper 法：
/// 腕心 W = p − d6·ẑ6，肩肘在 X1-Z1 平面内求解，腕部按 ZYZ 分解。
/// 完整参考实现见 reference/CoreReference/InverseKinematics.cs。
/// </summary>
public static class InverseKinematics
{
    public readonly record struct IkResult(bool Ok, float[]? Joints, string Message)
    {
        public static IkResult Fail(string msg) => new(false, null, msg);
    }

    /// <summary>
    /// 求解 IK。targetPos/targetRot 为末端 TCP 位姿；currentDeg 用于在多分支中
    /// 选离当前姿态最近且满足关节限位的解。骨架实现固定返回“未实现”。
    /// </summary>
    public static IkResult Solve(RobotModel robot, Vector3 targetPos, Quaternion targetRot,
                                 float[]? currentDeg = null)
    {
        // TODO: 实现 Pieper 解析逆解
        return IkResult.Fail("TODO：解析逆解待实现（见 Kinematics/InverseKinematics 骨架）");
    }
}
