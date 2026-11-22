using System.Numerics;

namespace RoboSim.Core;

/// <summary>碰撞对：A=链节名（J1..J6/基座），B=障碍物名，Depth=穿透深度（m）。</summary>
public readonly record struct CollisionPair(string A, string B, float Depth, Vector3 Normal);

/// <summary>
/// 碰撞检测（骨架 —— 由你实现）。
/// 可选路线：
///  · C# 实现：OBB×OBB SAT、球×OBB 等（参考实现见 reference/CoreReference/Collision.cs）；
///  · 或调用 OCCT 的 BRepExtrema_DistShapeShape（Value() 是最小距离的平方）。
/// 渲染层拿到返回的碰撞对后会把对应链节染红。
/// </summary>
public static class CollisionDetector
{
    /// <summary>评估机器人（链节 + 关节球）与所有障碍物的碰撞。骨架实现返回空列表。</summary>
    public static List<CollisionPair> Evaluate(Station station, float[] qDeg)
    {
        // TODO: 实现碰撞检测
        return new List<CollisionPair>();
    }
}
