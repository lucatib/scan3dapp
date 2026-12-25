using System.Numerics;
using Scanner.Capture;

namespace Scanner.Core.Turntable;

/// <param name="Intrinsics">Null when the views cannot fix the camera; <paramref name="Reason"/> says why.</param>
/// <param name="RmsPixels">RMS over the views the camera was fitted to.</param>
/// <param name="HeldOutRmsPixels">RMS over views left out of the fit.</param>
public sealed record MatCalibrationResult(CameraIntrinsics? Intrinsics, float RmsPixels, float HeldOutRmsPixels,
    int Views, string? Reason);

/// <summary>
/// The pinhole camera (square pixels, focal length and principal point) from several views of the mat, for cameras
/// that do not report it (a phone's web video). Every third view is held out to check the fit. For each candidate
/// camera the poses are solved by <see cref="MatPose"/>, so only three numbers are searched.
/// </summary>
public static class MatCalibration
{
    public const int MinViews = 6;

    /// <summary>The steepest and the flattest view must differ by at least this much, degrees from the mat normal.</summary>
    public const float MinTiltSpreadDegrees = 15;

    private const float MaxHeldOutRmsPixels = 1.5f;

    public static MatCalibrationResult Solve(IReadOnlyList<IReadOnlyList<MatDot>> views, int width, int height)
    {
        var usable = views.Where(v => v.Count >= MatPose.MinDots).ToList();
        if (usable.Count < MinViews)
            return Failed(usable.Count, $"Need {MinViews} photos showing the mat, have {usable.Count}");
        var fit = usable.Where((_, i) => i % 3 != 2).ToList();
        var held = usable.Where((_, i) => i % 3 == 2).ToList();

        float longSide = Math.Max(width, height);
        CameraIntrinsics Camera(float f, float cx, float cy) => new(width, height, f, f, cx, cy);

        // A coarse sweep of the focal length, then a pattern search over focal length and principal point.
        float[] best = [longSide, (width - 1) / 2f, (height - 1) / 2f];
        double bestCost = double.MaxValue;
        for (float f = 0.5f * longSide; f <= 2.5f * longSide; f *= 1.05f)
        {
            double cost = Cost(fit, Camera(f, best[1], best[2]));
            if (cost < bestCost) (bestCost, best[0]) = (cost, f);
        }
        if (bestCost == double.MaxValue) return Failed(usable.Count, "The mat dots fit no camera: check the photos");

        float[] step = [0.025f * longSide, 0.02f * longSide, 0.02f * longSide];
        while (step[0] > 0.05f)
        {
            bool moved = false;
            for (int p = 0; p < 3; p++)
            foreach (float sign in (float[])[1, -1])
            {
                var next = (float[])best.Clone();
                next[p] += sign * step[p];
                double cost = Cost(fit, Camera(next[0], next[1], next[2]));
                if (cost >= bestCost) continue;
                (best, bestCost, moved) = (next, cost, true);
            }
            if (!moved)
                for (int p = 0; p < 3; p++) step[p] /= 2;
        }

        var k = Camera(best[0], best[1], best[2]);
        float rms = (float)Math.Sqrt(bestCost / fit.Count);
        float heldRms = (float)Math.Sqrt(Cost(held, k) / held.Count);
        var tilts = usable.Select(v => MatPose.Solve(v, k)).Where(p => p is not null).Select(p => Tilt(p!.CameraToMat)).ToList();
        string? reason =
            tilts.Count < MinViews || tilts.Max() - tilts.Min() < MinTiltSpreadDegrees
                ? "Vary the tilt: photograph the mat from low and from nearly above"
                : heldRms > MaxHeldOutRmsPixels
                    ? $"Check photos fit {heldRms:F1} px off: keep the same zoom and hold still"
                    : null;
        return new MatCalibrationResult(reason is null ? k : null, rms, heldRms, usable.Count, reason);
    }

    private static MatCalibrationResult Failed(int views, string reason) => new(null, 0, 0, views, reason);

    /// <summary>Sum over the views of the squared RMS reprojection error.</summary>
    private static double Cost(IReadOnlyList<IReadOnlyList<MatDot>> views, CameraIntrinsics k)
    {
        double sum = 0;
        foreach (var view in views)
        {
            var pose = MatPose.Solve(view, k);
            if (pose is null || !float.IsFinite(pose.RmsPixels)) return double.MaxValue;
            sum += (double)pose.RmsPixels * pose.RmsPixels;
        }
        return sum;
    }

    /// <summary>Degrees between the look direction and straight down onto the mat.</summary>
    private static float Tilt(Matrix4x4 cameraToMat)
    {
        var look = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, cameraToMat));
        return MathF.Acos(Math.Clamp(-look.Y, -1, 1)) * 180 / MathF.PI;
    }
}
