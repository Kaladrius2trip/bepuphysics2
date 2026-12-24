using System;

namespace Demos;

/// <summary>
/// Turns the measured durations of frames into durations that are good for moving things on the screen.
/// </summary>
/// <remarks>
/// The display shows frames at even intervals, but the program doesn't start them at even intervals. Moving by the measured duration would make things advance too far in one frame and too little in the next.
/// Over time, the sum of the results still matches the real time.
/// </remarks>
public struct FramePacer
{
    /// <summary>
    /// Time in seconds by which the results may run ahead of the real time. More than what frames usually start too early.
    /// </summary>
    const float MaximumLead = 0.003f;

    float average, debt;

    /// <summary>
    /// Duration of real time that was skipped because of frames that took far too long.
    /// </summary>
    public float SkippedTime { get; private set; }

    public float Update(float dt)
    {
        if (average == 0)
            average = dt;
        //Catching up after a hitch would look like a burst of speed, so that time is dropped. If the frames stay slow, the average follows step by step.
        var isHitch = dt > 0.02f && dt > 2.5f * average;
        var counted = isHitch ? average : dt;
        SkippedTime += dt - counted;
        //One long frame must hardly change the average, or the next frames would be far too long and then stop.
        average += ((isHitch ? 2.5f * average : dt) - average) * 0.05f;
        debt += counted;
        //Pay back what is missing over several frames.
        var result = Math.Clamp(average + (debt - average) * 0.1f, 0, 2 * average);
        if (result > debt + MaximumLead)
        {
            //The frames became shorter for good. Going on with the old duration would look like a burst of speed until the average has followed.
            result = debt + MaximumLead;
            average += (dt - average) * 0.2f;
        }
        debt -= result;
        return result;
    }
}
