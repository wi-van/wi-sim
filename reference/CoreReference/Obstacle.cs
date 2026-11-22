using System.Numerics;

namespace RoboSim.Core;

public enum ObstacleKind
{
    Box,
    Sphere,
    Cylinder,
}

/// <summary>
/// 场景障碍物。Box: Size=(sx,sy,sz)；Sphere: Size.X=半径；Cylinder: Size=(r, h, r)，轴沿局部 Y。
/// 位姿：Position + Rotation（四元数）。
/// </summary>
public sealed class Obstacle
{
    public required string Name { get; init; }
    public required ObstacleKind Kind { get; init; }
    public required Vector3 Position { get; init; }
    public Quaternion Rotation { get; init; } = Quaternion.Identity;
    public required Vector3 Size { get; init; }

    public Matrix4x4 Pose => MathUtil.Pose(Rotation, Position);

    public float Radius => Kind == ObstacleKind.Sphere ? Size.X : 0f;
    public Vector3 HalfExtents => Kind switch
    {
        ObstacleKind.Box => Size / 2f,
        ObstacleKind.Cylinder => new Vector3(Size.X, Size.Y / 2f, Size.Z),
        _ => Vector3.Zero,
    };
}
