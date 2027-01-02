using System.Numerics;
using Scanner.Capture;
using Scanner.Capture.PointClouds;
using Scanner.Core.Meshing;
using Scanner.Core.Photogrammetry;

namespace Scanner.Web;

/// <summary>What a walk-around scan gave.</summary>
/// <param name="Flipped">True when the browser handed its camera images over upside down.</param>
public sealed record XrResult(TriangleMesh Mesh, int Views, float RmsPixels, bool Flipped);

/// <summary>
/// A scan walked around a still piece with WebXR (Chrome on Android): the same photo reconstruction as the phone app's
/// handheld mode. The browser's poses and its rough depth points only say where to look; the photos refine the poses
/// and make the shape.
/// </summary>
public sealed class XrScan
{
    public const int MaxPhotos = 90;

    /// <summary>Photos used to finish, spread over the walk (as the app does).</summary>
    private const int MaxFinishPhotos = 48;

    /// <summary>Depth points farther than this from the piece are room.</summary>
    private const float GuideRadius = 0.30f;

    private readonly VoxelPointAccumulator _points = new(0.005f);

    public List<PhotoView> Views { get; } = new();

    /// <summary>The point the photos aim at, or null before there are enough of them.</summary>
    public Vector3? Target => AimPoint.Estimate(Views);

    public int PointCount => _points.CellCount;

    /// <summary>How much of the way around the piece has photos, 360 for a closed loop.</summary>
    public float CoveredDegrees => Target is { } target
        ? 360 - LoopCoverage.LargestGapDegrees(Views.Select(v => v.CameraToWorld.Translation), target)
        : 0;

    public void AddPoints(IEnumerable<Vector3> world) => _points.AddRange(world);

    /// <summary>The piece, or null when the photos do not meet on one or gave no surface.</summary>
    public XrResult? Reconstruct()
    {
        if (Target is not { } target) return null;
        var photos = ViewSelection.References(Views.Count, MaxFinishPhotos).Select(i => Views[i]).ToArray();

        // WebXR does not say whether the first row of a camera texture is the top or the bottom of the image. The photos
        // do: only the right way up do their details agree with the poses they were taken from.
        var refined = PoseRefiner.Refine(photos, target);
        var other = PoseRefiner.Refine(photos.Select(Flip).ToArray(), target);
        bool flipped = other.Observations > refined.Observations;
        if (flipped) refined = other;

        var guide = _points.Snapshot().Where(p => Vector3.Distance(p, target) <= GuideRadius).ToArray();
        var result = PhotoVoxelReconstruction.Reconstruct(refined.Views, target, guide,
            new VoxelReconstructionOptions(MaxDepthSamples: 64, MaxHalfWidth: 0.12f, MinWeight: 1, MaxCropPixels: 384));
        return result is { Mesh.TriangleCount: > 0 }
            ? new XrResult(result.Mesh, photos.Length, (float)refined.FinalRmsPx, flipped)
            : null;
    }

    /// <summary>The same view with the image rows in reverse order; the camera itself is known from the browser.</summary>
    private static PhotoView Flip(PhotoView view)
    {
        int width = view.Image.Width, height = view.Image.Height;
        var rows = new byte[view.Image.Pixels.Length];
        for (int v = 0; v < height; v++) Array.Copy(view.Image.Pixels, v * width, rows, (height - 1 - v) * width, width);
        return view with { Image = new GrayImage(width, height, rows) };
    }
}
