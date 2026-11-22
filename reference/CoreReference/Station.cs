using System.Numerics;

namespace RoboSim.Core;

/// <summary>
/// 仿真站：机器人 + 障碍物 + 当前关节角；负责把链节几何变换到世界系并评估碰撞。
/// 链节 i 的梁 = 关节 i−1 → 关节 i 的线段加粗（零长度时退化为关节外壳方盒）。
/// </summary>
public sealed class Station
{
    /// <summary>各关节球的半径（m），索引 0 不用（基座底部）。</summary>
    private static readonly float[] JointRadius = { 0f, 0.10f, 0.09f, 0.085f, 0.08f, 0.06f, 0.055f };

    public RobotModel Robot { get; }
    public List<Obstacle> Obstacles { get; } = new();
    public float[] Joints { get; set; } = (float[])RobotModel.HomeDeg.Clone();

    public Station(RobotModel? robot = null)
    {
        Robot = robot ?? new RobotModel();
    }

    /// <summary>各关节在世界系的坐标（0..6）。</summary>
    public Vector3[] JointPositions(float[] q)
    {
        var t = Robot.Forward(q);
        var pts = new Vector3[RobotModel.Dof + 1];
        for (int i = 0; i <= RobotModel.Dof; i++) pts[i] = t[i].Translation;
        return pts;
    }

    /// <summary>链节梁的世界系 OBB（含基座，名字按 J1..J6）。</summary>
    public List<(string Name, Obb Obb)> LinkWorldObbs(float[] q)
    {
        var pts = JointPositions(q);
        var result = new List<(string, Obb)>(RobotModel.Dof + 1);

        // 基座：立柱箱体
        result.Add(("基座", new Obb(
            new Vector3(0f, 0f, Robot.D1 / 2f),
            new Vector3(0.13f, 0.13f, Robot.D1 / 2f + 0.05f),
            Quaternion.Identity)));

        for (int i = 1; i <= RobotModel.Dof; i++)
        {
            var seg = pts[i] - pts[i - 1];
            float len = seg.Length();
            string name = $"J{i}";
            if (len < 1e-3f)
            {
                // 零长度链节（肘/腕外壳）：小方盒
                result.Add((name, new Obb(pts[i], new Vector3(0.09f, 0.09f, 0.09f), Quaternion.Identity)));
            }
            else
            {
                var dir = seg / len;
                var rot = MathUtil.AlignTo(dir);
                float halfLen = len / 2f + 0.04f;
                result.Add((name, new Obb(
                    (pts[i - 1] + pts[i]) / 2f,
                    new Vector3(halfLen, 0.075f, 0.075f),
                    rot)));
            }
        }
        return result;
    }

    /// <summary>各关节球（位于关节中心）。</summary>
    public List<(string Name, Sphere Sphere)> JointWorldSpheres(float[] q)
    {
        var pts = JointPositions(q);
        var result = new List<(string, Sphere)>(RobotModel.Dof);
        for (int i = 1; i <= RobotModel.Dof; i++)
            result.Add(($"J{i}", new Sphere(pts[i], JointRadius[i])));
        return result;
    }

    /// <summary>评估机器人（链节梁 + 关节球）与所有障碍物的碰撞。</summary>
    public List<CollisionPair> EvaluateCollisions(float[] q)
    {
        var pairs = new List<CollisionPair>();
        foreach (var (name, obb) in LinkWorldObbs(q))
        {
            foreach (var o in Obstacles)
            {
                bool hit;
                float depth;
                Vector3 normal;
                if (o.Kind == ObstacleKind.Sphere)
                    hit = Collision.SphereObb(new Sphere(o.Position, o.Radius), obb, out depth, out normal);
                else
                    hit = Collision.ObbObb(obb, new Obb(o.Position, o.HalfExtents, o.Rotation), out depth, out normal);
                if (hit) pairs.Add(new CollisionPair(name, o.Name, depth, normal));
            }
        }
        foreach (var (name, s) in JointWorldSpheres(q))
        {
            foreach (var o in Obstacles)
            {
                bool hit;
                float depth;
                Vector3 normal;
                if (o.Kind == ObstacleKind.Sphere)
                    hit = Collision.SphereSphere(s, new Sphere(o.Position, o.Radius), out depth, out normal);
                else
                    hit = Collision.SphereObb(s, new Obb(o.Position, o.HalfExtents, o.Rotation), out depth, out normal);
                if (hit) pairs.Add(new CollisionPair(name, o.Name, depth, normal));
            }
        }
        return pairs;
    }

    /// <summary>演示场景：机器人 + 工作台 + 工件 + 球 + 立柱（home 位姿下无碰撞）。</summary>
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
