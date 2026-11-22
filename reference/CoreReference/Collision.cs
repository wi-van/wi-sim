using System.Numerics;

namespace RoboSim.Core;

/// <summary>世界坐标系里的有向包围盒。Rot 为 3x3 旋转矩阵（行=盒的轴向）。</summary>
public readonly struct Obb
{
    public readonly Vector3 Center;
    public readonly Vector3 Half;
    public readonly Matrix4x4 Rot;

    public Obb(Vector3 center, Vector3 half, Matrix4x4 rot)
    {
        Center = center; Half = half; Rot = rot;
    }

    public Obb(Vector3 center, Vector3 half, Quaternion rot)
        : this(center, half, Matrix4x4.CreateFromQuaternion(rot)) { }

    public Vector3 Axis(int i) => Row(Rot, i);

    internal static Vector3 Row(Matrix4x4 m, int i) => i switch
    {
        0 => new Vector3(m.M11, m.M12, m.M13),
        1 => new Vector3(m.M21, m.M22, m.M23),
        _ => new Vector3(m.M31, m.M32, m.M33),
    };
}

public readonly struct Sphere
{
    public readonly Vector3 Center;
    public readonly float R;
    public Sphere(Vector3 center, float r) { Center = center; R = r; }
}

public readonly record struct CollisionPair(string A, string B, float Depth, Vector3 Normal);

/// <summary>
/// 碰撞检测：OBB×OBB 用 SAT（15 轴），球×OBB、球×球。返回穿透深度与接触法向。
/// </summary>
public static class Collision
{
    private const float Eps = 1e-4f;

    private static float GetC(Vector3 v, int i) => i switch
    {
        0 => v.X,
        1 => v.Y,
        _ => v.Z,
    };

    /// <summary>OBB 与 OBB 的 SAT 测试。depth=最小分离轴上的重叠量（穿透为正），normal 从 A 指向 B。</summary>
    public static bool ObbObb(in Obb a, in Obb b, out float depth, out Vector3 normal)
    {
        Span<Vector3> axes = stackalloc Vector3[15];
        int n = 0;
        for (int i = 0; i < 3; i++) axes[n++] = a.Axis(i);
        for (int i = 0; i < 3; i++) axes[n++] = b.Axis(i);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                var c = Vector3.Cross(a.Axis(i), b.Axis(j));
                if (c.LengthSquared() > 1e-9f) axes[n++] = Vector3.Normalize(c);
            }

        float minOverlap = float.PositiveInfinity;
        var bestAxis = Vector3.UnitX;
        for (int k = 0; k < n; k++)
        {
            var axis = axes[k];
            float ra = 0f, rb = 0f;
            for (int i = 0; i < 3; i++)
            {
                ra += GetC(a.Half, i) * MathF.Abs(Vector3.Dot(a.Axis(i), axis));
                rb += GetC(b.Half, i) * MathF.Abs(Vector3.Dot(b.Axis(i), axis));
            }
            float dist = MathF.Abs(Vector3.Dot(b.Center - a.Center, axis));
            float overlap = ra + rb - dist;
            if (overlap < -Eps)
            {
                depth = 0f; normal = Vector3.Zero;
                return false; // 找到分离轴
            }
            if (overlap < minOverlap)
            {
                minOverlap = overlap;
                bestAxis = axis;
            }
        }
        depth = MathF.Max(0f, minOverlap);
        normal = Vector3.Dot(b.Center - a.Center, bestAxis) < 0f ? -bestAxis : bestAxis;
        return true;
    }

    public static bool SphereSphere(in Sphere a, in Sphere b, out float depth, out Vector3 normal)
    {
        var d = b.Center - a.Center;
        float dist = d.Length();
        float penetration = a.R + b.R - dist;
        if (penetration <= -Eps)
        {
            depth = 0f; normal = Vector3.Zero;
            return false;
        }
        depth = MathF.Max(0f, penetration);
        normal = dist > 1e-9f ? d / dist : Vector3.UnitX;
        return true;
    }

    public static bool SphereObb(in Sphere s, in Obb b, out float depth, out Vector3 normal)
    {
        // 球心变换到盒局部坐标，clamp 到半宽，再变回世界
        var local = Vector3.Transform(s.Center - b.Center, Matrix4x4.Transpose(b.Rot));
        var clamped = new Vector3(
            Math.Clamp(local.X, -b.Half.X, b.Half.X),
            Math.Clamp(local.Y, -b.Half.Y, b.Half.Y),
            Math.Clamp(local.Z, -b.Half.Z, b.Half.Z));
        var closest = b.Center + Vector3.Transform(clamped, b.Rot);
        var delta = s.Center - closest;
        float dist = delta.Length();
        float penetration = s.R - dist;
        if (penetration <= -Eps)
        {
            depth = 0f; normal = Vector3.Zero;
            return false;
        }
        depth = MathF.Max(0f, penetration);
        normal = dist > 1e-9f ? delta / dist : Vector3.UnitX;
        return true;
    }
}
