namespace RoboSim.Core;

/// <summary>
/// 关节空间 PTP 运动（骨架 —— 由你实现）。
/// 约定：Sample(t) 返回 t 时刻（秒）的关节角，t 超出 [0, Duration] 时钳制到端点。
/// 参考实现（同步梯形速度曲线）见 reference/CoreReference/MotionPlanner.cs。
/// </summary>
public sealed class MotionPlan
{
    public float[] Q0 { get; }
    public float[] Q1 { get; }
    public float Duration { get; private set; }

    public MotionPlan(float[] q0, float[] q1, float vMaxDegPerSec = 60f, float accDegPerSec2 = 240f)
    {
        if (q0.Length != q1.Length) throw new ArgumentException("关节数不一致");
        Q0 = (float[])q0.Clone();
        Q1 = (float[])q1.Clone();
        // TODO: 规划同步梯形速度曲线，Duration 填总时长
        Duration = 0f;
    }

    /// <summary>t 时刻的关节角（骨架实现：始终返回起点）。</summary>
    public float[] Sample(float t)
    {
        // TODO: 实现梯形速度采样
        return (float[])Q0.Clone();
    }
}
