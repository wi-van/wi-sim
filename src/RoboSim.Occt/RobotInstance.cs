using System.Numerics;

namespace RoboSim.Rendering;

/// <summary>A robot placed in the OCCT scene, with one transform per articulated link.</summary>
public sealed class RobotInstance
{
    private readonly ulong _scene;
    private readonly Vector3[] _jointOffsets;
    private readonly Vector3[] _jointAxes;
    private readonly RkDh[] _dh;
    private readonly double[] _direction;
    private readonly Matrix4x4[] _linkCorrections;
    private readonly List<int>[] _shapeIds = Enumerable.Range(0, 7).Select(_ => new List<int>()).ToArray();

    internal RobotInstance(ulong scene, string name, bool hasCadMesh, Vector3 origin,
                           Vector3[] jointOffsets, Vector3[] jointAxes,
                           float[] lowerDeg, float[] upperDeg, float[] initialDeg,
                           RkDh[] dh, double[] direction, Matrix4x4[] linkCorrections)
    {
        _scene = scene;
        Name = name;
        HasCadMesh = hasCadMesh;
        Origin = origin;
        _jointOffsets = jointOffsets;
        _jointAxes = jointAxes;
        _dh = dh;
        _direction = direction;
        _linkCorrections = linkCorrections;
        LowerDeg = lowerDeg;
        UpperDeg = upperDeg;
        InitialDeg = initialDeg;
        Joints = (float[])initialDeg.Clone();
    }

    public string Name { get; }
    public bool HasCadMesh { get; }
    public Vector3 Origin { get; }
    public float[] LowerDeg { get; }
    public float[] UpperDeg { get; }
    public float[] InitialDeg { get; }
    public float[] Joints { get; }
    public Matrix4x4 TcpTransform { get; private set; } = Matrix4x4.Identity;

    internal void RegisterShape(int link, int id)
    {
        if (id < 0) throw new InvalidOperationException($"无法创建 {Name} 的第 {link} 段几何");
        _shapeIds[link].Add(id);
    }

    public void SetJoint(int index, float degrees)
    {
        if (index < 0 || index >= 6) throw new ArgumentOutOfRangeException(nameof(index));
        Joints[index] = Math.Clamp(degrees, LowerDeg[index], UpperDeg[index]);
        UpdatePose();
    }

    public void Reset()
    {
        Array.Copy(InitialDeg, Joints, 6);
        UpdatePose();
    }

    internal void UpdatePose()
    {
        // 原生 DH 正运动学：返回 7 个行主序 4x4（底座 + J1..J6）
        double[] q = new double[6];
        for (int i = 0; i < 6; i++) q[i] = Joints[i];

        double[] pose = new double[7 * 16];
        int rc = RobotKinematics.rk_forward(q, _dh, _direction, pose);
        if (rc != 0)
            throw new InvalidOperationException($"rk_forward 失败 rc={rc}");

        var placement = Matrix4x4.CreateTranslation(Origin);

        for (int link = 0; link < 7; link++)
        {
            var frame = _linkCorrections[link] * ToRowVector(pose, link) * placement;
            var m = OcctUtil.ToRowMajor16(frame);
            foreach (int id in _shapeIds[link])
                Native.rs_set_link_transform(_scene, id, m);
        }

        TcpTransform = _linkCorrections[6] * ToRowVector(pose, 6) * placement;
        Native.rs_redraw(_scene);
    }

    /// <summary>
    /// rk_forward 输出的是列向量矩阵（平移在最后一列，行主序存储）；
    /// System.Numerics 用的是行向量语义（平移在最后一行），这里做转置。
    /// </summary>
    private static Matrix4x4 ToRowVector(double[] p, int index)
    {
        int o = index * 16;
        return new Matrix4x4(
            (float)p[o + 0], (float)p[o + 4], (float)p[o + 8],  (float)p[o + 12],
            (float)p[o + 1], (float)p[o + 5], (float)p[o + 9],  (float)p[o + 13],
            (float)p[o + 2], (float)p[o + 6], (float)p[o + 10], (float)p[o + 14],
            (float)p[o + 3], (float)p[o + 7], (float)p[o + 11], (float)p[o + 15]);
    }
}
