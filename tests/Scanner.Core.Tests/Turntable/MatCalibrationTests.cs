using System.Numerics;
using Scanner.Capture;
using Scanner.Core.Turntable;

namespace Scanner.Core.Tests.Turntable;

public class MatCalibrationTests
{
    // A phone video stream the app knows nothing about: off-centre principal point included.
    private static readonly CameraIntrinsics Truth = new(960, 720, 790, 790, 488, 352);

    [Fact]
    public void Recovers_focal_length_and_principal_point_from_tilted_views()
    {
        var views = new List<IReadOnlyList<MatDot>>
        {
            Dots(0, 30, 0.34f), Dots(40, 55, 0.36f), Dots(95, 40, 0.30f), Dots(150, 65, 0.40f),
            Dots(210, 35, 0.33f), Dots(260, 50, 0.38f), Dots(320, 70, 0.35f),
        };

        var result = MatCalibration.Solve(views, Truth.Width, Truth.Height);

        Assert.NotNull(result.Intrinsics);
        var k = result.Intrinsics!.Value;
        Assert.InRange(k.Fx, Truth.Fx * 0.99f, Truth.Fx * 1.01f);
        Assert.InRange(k.Cx, Truth.Cx - 6, Truth.Cx + 6);
        Assert.InRange(k.Cy, Truth.Cy - 6, Truth.Cy + 6);
        Assert.True(result.HeldOutRmsPixels < 0.6f, $"held out rms {result.HeldOutRmsPixels}");
    }

    [Fact]
    public void Refuses_views_that_are_all_tilted_the_same()
    {
        // A fixed phone and a turning mat: the focal length cannot be told from the distance reliably.
        var views = Enumerable.Range(0, 8).Select(i => Dots(i * 45, 40, 0.34f)).ToList();

        var result = MatCalibration.Solve(views, Truth.Width, Truth.Height);

        Assert.Null(result.Intrinsics);
        Assert.Contains("tilt", result.Reason);
    }

    [Fact]
    public void Refuses_too_few_views()
    {
        var result = MatCalibration.Solve([Dots(0, 30, 0.34f), Dots(40, 60, 0.34f)], Truth.Width, Truth.Height);

        Assert.Null(result.Intrinsics);
    }

    /// <summary>The dots a camera sees, projected exactly, with a third of a pixel of detection noise.</summary>
    private static IReadOnlyList<MatDot> Dots(float turn, float elevation, float distance)
    {
        var pose = MatDetectorTests.CameraOnMat(turn, elevation, distance);
        Matrix4x4.Invert(pose, out var toCamera);
        var rng = new Random((int)turn + (int)elevation);
        var dots = new List<MatDot>();
        for (int i = 0; i < TurntableMat.DotCount; i++)
        {
            var c = Vector3.Transform(TurntableMat.DotPosition(i), toCamera);
            var p = new Vector2(Truth.Fx * c.X / c.Z + Truth.Cx, Truth.Fy * c.Y / c.Z + Truth.Cy);
            var noise = new Vector2(rng.NextSingle() - 0.5f, rng.NextSingle() - 0.5f) * 0.6f;
            if (c.Z > 0 && p.X >= 0 && p.Y >= 0 && p.X < Truth.Width && p.Y < Truth.Height)
                dots.Add(new MatDot(i, p + noise));
        }
        return dots;
    }
}
