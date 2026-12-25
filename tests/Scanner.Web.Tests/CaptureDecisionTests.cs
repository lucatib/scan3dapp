using Scanner.Web.Client;

namespace Scanner.Web.Tests;

/// <summary>Synthetic browser answers: what each one makes the app fall back to.</summary>
public class CaptureDecisionTests
{
    private static readonly XrStats Good = new() { Done = true, Views = 100, Pose = 100, Rgb = 100, Depth = 90, PoseAndRgb = 100, All = 90 };

    [Fact]
    public void Falls_back_to_photos_without_webxr_or_when_the_session_is_refused()
    {
        Assert.Equal(CaptureMode.Photo, CaptureDecision.Decide(false, null).Mode);
        Assert.Equal(CaptureMode.Photo, CaptureDecision.Decide(true, null).Mode);
        Assert.Equal(CaptureMode.Photo, CaptureDecision.Decide(true, new XrStats { Done = true, Error = "NotSupportedError" }).Mode);
    }

    [Fact]
    public void Needs_readable_rgb_with_the_pose_and_treats_depth_as_optional()
    {
        Assert.Equal(CaptureMode.XrPoseRgbDepth, CaptureDecision.Decide(true, Good).Mode);
        Assert.Equal(CaptureMode.XrPoseRgb, CaptureDecision.Decide(true, Good with { Depth = 0, All = 0 }).Mode);
        Assert.Equal(CaptureMode.Photo, CaptureDecision.Decide(true, Good with { Rgb = 0, PoseAndRgb = 0, All = 0 }).Mode);
    }
}
