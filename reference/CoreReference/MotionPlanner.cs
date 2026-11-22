namespace RoboSim.Core;

/// <summary>
/// 关节空间 PTP 运动：梯形速度规划。所有关节以同一个总时长 T 同步运动，
/// 速度上限按位移占比分配（最快关节用 vMax）。
/// </summary>
public sealed class MotionPlan
{
    public float[] Q0 { get; }
    public float[] Q1 { get; }
    public float Duration { get; }
    private readonly float[] _delta;
    private readonly float[] _v;      // 各关节速度上限（单位/秒）
    private readonly float[] _acc;    // 各关节加速度（单位/秒²）

    public MotionPlan(float[] q0, float[] q1, float vMaxDegPerSec = 60f, float accDegPerSec2 = 240f)
    {
        if (q0.Length != q1.Length) throw new ArgumentException("关节数不一致");
        Q0 = (float[])q0.Clone();
        Q1 = (float[])q1.Clone();
        int n = q0.Length;
        _delta = new float[n];
        _v = new float[n];
        _acc = new float[n];
        float maxD = 1e-6f;
        for (int i = 0; i < n; i++)
        {
            _delta[i] = q1[i] - q0[i];
            maxD = MathF.Max(maxD, MathF.Abs(_delta[i]));
        }
        Duration = 0f;
        for (int i = 0; i < n; i++)
        {
            _v[i] = vMaxDegPerSec * MathF.Abs(_delta[i]) / maxD;
            _acc[i] = accDegPerSec2 * MathF.Abs(_delta[i]) / maxD;
            Duration = MathF.Max(Duration, JointDuration(_delta[i], _v[i], _acc[i]));
        }
    }

    private static float JointDuration(float dist, float v, float a)
    {
        float d = MathF.Abs(dist);
        if (d < 1e-6f) return 0f;
        float ta = v / a;
        float da = 0.5f * a * ta * ta;
        if (d < 2f * da) return 2f * MathF.Sqrt(d / a); // 三角型
        return 2f * ta + (d - 2f * da) / v;
    }

    /// <summary>t 时刻的关节角（超出区间时钳制到端点）。</summary>
    public float[] Sample(float t)
    {
        var r = new float[Q0.Length];
        for (int i = 0; i < r.Length; i++)
        {
            float s = TrapDistance(Math.Clamp(t, 0f, Duration), _delta[i], _v[i], _acc[i]);
            r[i] = Q0[i] + s;
        }
        return r;
    }

    private static float TrapDistance(float t, float dist, float v, float a)
    {
        float d = MathF.Abs(dist);
        if (d < 1e-6f || t <= 0f) return 0f;
        if (t >= JointDuration(dist, v, a)) return dist;

        float ta = v / a;
        float da = 0.5f * a * ta * ta;
        if (d < 2f * da)
        {
            // 三角型速度曲线
            float tp = MathF.Sqrt(d / a);
            if (t <= tp) return MathF.Sign(dist) * 0.5f * a * t * t;
            float tt = t - tp;
            return MathF.Sign(dist) * (d - 0.5f * a * (tp - tt) * (tp - tt));
        }
        float tc = (d - 2f * da) / v;
        if (t < ta) return MathF.Sign(dist) * 0.5f * a * t * t;
        if (t < ta + tc) return MathF.Sign(dist) * (da + v * (t - ta));
        float tr = t - (ta + tc);
        return MathF.Sign(dist) * (d - 0.5f * a * (ta - tr) * (ta - tr));
    }
}
