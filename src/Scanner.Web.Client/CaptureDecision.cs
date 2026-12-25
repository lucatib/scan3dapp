namespace Scanner.Web.Client;

public enum CaptureMode { Photo, XrPoseRgb, XrPoseRgbDepth }

/// <summary>What a WebXR test session delivered: views counted, and how many of them had each piece.</summary>
public sealed record XrStats
{
    public bool Done { get; init; }
    public string? Error { get; init; }
    public string[] EnabledFeatures { get; init; } = [];
    public string? DepthUsage { get; init; }
    public string? DepthFormat { get; init; }
    public string? DepthSize { get; init; }
    public double? RawValueToMeters { get; init; }
    public double[]? NormDepthFromNormView { get; init; }
    public string? RgbSize { get; init; }
    public int Frames { get; init; }
    public int Views { get; init; }
    public int Pose { get; init; }
    public int Depth { get; init; }
    public int Rgb { get; init; }
    public int PoseAndRgb { get; init; }
    public int All { get; init; }
    public double Seconds { get; init; }
}

/// <summary>Which way to capture, from what the browser actually delivered rather than what it claims.</summary>
public static class CaptureDecision
{
    /// <summary>Share of views that must carry a piece of data for a mode to rely on it.</summary>
    private const double Enough = 0.5;

    public static (CaptureMode Mode, string Reason) Decide(bool? immersiveAr, XrStats? test)
    {
        if (immersiveAr is null) return (CaptureMode.Photo, "Checking WebXR");
        if (immersiveAr == false) return (CaptureMode.Photo, "WebXR immersive-ar is not available in this browser");
        if (test is null) return (CaptureMode.Photo, "WebXR is claimed but untested: run the XR test");
        if (test.Error is { } error) return (CaptureMode.Photo, $"XR session not usable: {error}");
        if (test.Views == 0) return (CaptureMode.Photo, "The XR session gave no views");
        if (test.Pose < Enough * test.Views) return (CaptureMode.Photo, "No XR pose in most views");
        if (test.PoseAndRgb < Enough * test.Views) return (CaptureMode.Photo, "No readable RGB image together with the pose");
        return test.All < Enough * test.Views
            ? (CaptureMode.XrPoseRgb, "Pose and RGB valid, no depth")
            : (CaptureMode.XrPoseRgbDepth, "Pose, RGB and depth valid");
    }

    public static string Name(CaptureMode mode) => mode switch
    {
        CaptureMode.XrPoseRgbDepth => "XR with pose, RGB and depth",
        CaptureMode.XrPoseRgb => "XR with pose and RGB",
        _ => "Photos",
    };
}
