using System.Numerics;

namespace RoboSim.Rendering;

/// <summary>A robot placed in the OCCT scene, with one transform per articulated link.</summary>
public sealed class RobotInstance
{
    private readonly ulong _scene;
    private readonly Vector3[] _jointOffsets;
    private readonly Vector3[] _jointAxes;
    private readonly List<int>[] _shapeIds = Enumerable.Range(0, 7).Select(_ => new List<int>()).ToArray();

    internal RobotInstance(ulong scene, string name, bool hasCadMesh, Vector3 origin,
                           Vector3[] jointOffsets, Vector3[] jointAxes,
                           float[] lowerDeg, float[] upperDeg, float[] initialDeg)
    {
        _scene = scene;
        Name = name;
        HasCadMesh = hasCadMesh;
        Origin = origin;
        _jointOffsets = jointOffsets;
        _jointAxes = jointAxes;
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
        var frames = new Matrix4x4[7];
        frames[0] = Matrix4x4.CreateTranslation(Origin);
        for (int i = 0; i < 6; i++)
        {
            float radians = (Joints[i] - InitialDeg[i]) * MathF.PI / 180f;
            frames[i + 1] = Matrix4x4.CreateFromAxisAngle(_jointAxes[i], radians)
                          * Matrix4x4.CreateTranslation(_jointOffsets[i]) * frames[i];
        }
        for (int link = 0; link < frames.Length; link++)
        {
            var pose = OcctUtil.ToRowMajor16(frames[link]);
            foreach (int id in _shapeIds[link])
                Native.rs_set_link_transform(_scene, id, pose);
        }
        TcpTransform = frames[6];
        Native.rs_redraw(_scene);
    }
}
