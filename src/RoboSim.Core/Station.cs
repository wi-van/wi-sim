using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 仿真站：机器人 + 障碍物 + 当前关节角（纯结构数据）。
/// 碰撞评估见 CollisionDetector；链节世界几何的推导见 reference 里的完整版 Station。
/// </summary>
public sealed class Station
{
    public RobotModel Robot { get; }
    public List<Obstacle> Obstacles { get; } = new();
    public float[] Joints { get; set; } = (float[])RobotModel.HomeDeg.Clone();

    public Station(RobotModel? robot = null)
    {
        Robot = robot ?? new RobotModel();
    }

    /// <summary>演示场景：机器人 + 工作台 + 工件 + 球 + 立柱。</summary>
    public static Station CreateDemo()
    {
        var s = new Station();
        s.Obstacles.AddRange(new[]
        {
            new Obstacle
            {
                Name = "工作台", Kind = ObstacleKind.Box,
                Position = new Vector3(0.75f, 0.45f, 0.15f),
                Size = new Vector3(0.80f, 0.70f, 0.30f),
            },
            new Obstacle
            {
                Name = "工件箱", Kind = ObstacleKind.Box,
                Position = new Vector3(0.75f, 0.45f, 0.43f),
                Size = new Vector3(0.16f, 0.12f, 0.26f),
            },
            new Obstacle
            {
                Name = "小球", Kind = ObstacleKind.Sphere,
                Position = new Vector3(0.42f, 0.14f, 0.40f),
                Size = new Vector3(0.05f, 0.05f, 0.05f),
            },
            new Obstacle
            {
                Name = "立柱", Kind = ObstacleKind.Cylinder,
                Position = new Vector3(-0.45f, 0.60f, 0.35f),
                Size = new Vector3(0.05f, 0.70f, 0.05f),
            },
        });
        return s;
    }
}
