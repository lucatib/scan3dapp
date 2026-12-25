using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text;
using Scanner.Capture;
using Scanner.Core.Meshing;
using Scanner.Core.Turntable;

namespace Scanner.Web;

/// <summary>
/// The reconstruction backend. A photo travels as raw 8-bit grayscale, width × height bytes, so the server needs no
/// image codec. The session key goes in the X-Session-Key header, never in the URL.
/// </summary>
public static class ScanApi
{
    public const int MinSide = 320, MaxSide = 1280, MaxCalibrationViews = 30, MaxPhotos = 150;

    /// <summary>One reconstruction at a time: it uses every core.</summary>
    private static readonly SemaphoreSlim Reconstruction = new(1);

    public static void MapScanApi(this WebApplication app)
    {
        app.MapGet("/mat/176.svg", () => Results.Stream(
            typeof(ScanApi).Assembly.GetManifestResourceStream("turntable-mat-176.svg")!, "image/svg+xml"));
        app.MapGet("/mat/210.svg", () => Results.Text(TurntableMat.Svg(), "image/svg+xml"));

        var sessions = app.MapGroup("/api/sessions");

        sessions.MapPost("", (SessionStore store, float ringDiameterMm) =>
        {
            if (ringDiameterMm is not (>= 50 and <= 500)) return Problem(400, "Ring diameter out of range.");
            var session = store.Create(ringDiameterMm / 2000);
            return session is null
                ? Problem(429, "Too many open sessions: try again later.")
                : Results.Ok(new { id = session.Id, key = session.Key });
        });

        sessions.MapPost("/{id}/calibration", async (SessionStore store, HttpRequest request, string id, int width, int height) =>
        {
            if (Open(store, request, id) is not { } session) return Problem(404, "Unknown session.");
            if (await ReadImage(request, width, height) is not { } image) return Problem(400, "Not a width × height grayscale image.");
            var dots = MatDetector.Detect(image);
            lock (session)
            {
                if (session.Size is { } size && size != (width, height))
                    return Problem(409, "The image size changed: keep the same lens, zoom and phone orientation.");
                bool kept = dots.Count >= MatPose.MinDots && session.CalibrationViews.Count < MaxCalibrationViews;
                if (kept)
                {
                    session.Size = (width, height);
                    session.CalibrationViews.Add(dots);
                }
                return Results.Ok(new { kept, dots = dots.Count, views = session.CalibrationViews.Count });
            }
        });

        sessions.MapPost("/{id}/calibration/solve", (SessionStore store, HttpRequest request, string id) =>
        {
            if (Open(store, request, id) is not { } session) return Problem(404, "Unknown session.");
            lock (session)
            {
                if (session.Size is not { } size) return Problem(409, "Take calibration photos first.");
                if (session.Scan.Views.Count > 0) return Problem(409, "The turn has started: the camera is fixed.");
                var result = MatCalibration.Solve(session.CalibrationViews, size.Width, size.Height);
                session.Intrinsics = result.Intrinsics;
                return Results.Ok(new
                {
                    ok = result.Intrinsics is not null,
                    focal = result.Intrinsics?.Fx,
                    cx = result.Intrinsics?.Cx,
                    cy = result.Intrinsics?.Cy,
                    rms = result.RmsPixels,
                    heldOutRms = result.HeldOutRmsPixels,
                    views = result.Views,
                    reason = result.Reason,
                });
            }
        });

        sessions.MapPost("/{id}/photos", async (SessionStore store, HttpRequest request, string id, int width, int height,
            double timestampMs, int orientation) =>
        {
            if (Open(store, request, id) is not { } session) return Problem(404, "Unknown session.");
            if (await ReadImage(request, width, height) is not { } image) return Problem(400, "Not a width × height grayscale image.");
            lock (session)
            {
                if (session.Intrinsics is not { } k) return Problem(409, "Calibrate first.");
                if (session.Size != (width, height))
                    return Problem(409, "The image size changed: keep the same lens, zoom and phone orientation.");
                if (session.Scan.Views.Count >= MaxPhotos) return Problem(409, "Photo limit reached.");
                var result = session.Scan.Offer(new PhotoView(image, k, Matrix4x4.Identity));
                if (result.Kept)
                    session.Photos.Add(new PhotoInfo(timestampMs, orientation, result.AngleDegrees!.Value, result.Pose!.RmsPixels));
                return Results.Ok(new
                {
                    kept = result.Kept,
                    rms = result.Pose?.RmsPixels,
                    angle = result.AngleDegrees,
                    views = session.Scan.Views.Count,
                    coveredDegrees = Covered(session.Photos.Select(p => p.AngleDegrees)),
                    reason = result.Reason,
                });
            }
        });

        sessions.MapPost("/{id}/reconstruct", async (SessionStore store, HttpRequest request, string id) =>
        {
            if (Open(store, request, id) is not { } session) return Problem(404, "Unknown session.");
            await Reconstruction.WaitAsync(request.HttpContext.RequestAborted);
            try
            {
                lock (session)
                {
                    if (session.Scan.Views.Count < 3) return Problem(409, "Too few photos of the mat.");
                    var clock = Stopwatch.StartNew();
                    var reconstruction = session.Scan.Reconstruct();
                    if (reconstruction is null || reconstruction.Mesh.TriangleCount == 0)
                        return Problem(422, "The photos gave no surface: the piece needs print or texture.");
                    session.Mesh = reconstruction.Mesh;
                    var size = MeshSize.Of(reconstruction.Mesh, trim: 0.01f);
                    var full = MeshSize.Of(reconstruction.Mesh);
                    var rms = session.Photos.Select(p => p.RmsPixels).Order().ToList();
                    return Results.Ok(new
                    {
                        triangles = reconstruction.Mesh.TriangleCount,
                        widthMm = size.Width * 1000,
                        depthMm = size.Depth * 1000,
                        heightMm = size.Height * 1000,
                        fullWidthMm = full.Width * 1000,
                        fullDepthMm = full.Depth * 1000,
                        fullHeightMm = full.Height * 1000,
                        views = session.Scan.Views.Count,
                        medianRms = rms[rms.Count / 2],
                        maxRms = rms[^1],
                        seconds = clock.Elapsed.TotalSeconds,
                    });
                }
            }
            finally
            {
                Reconstruction.Release();
            }
        });

        sessions.MapGet("/{id}/mesh.obj", (SessionStore store, HttpRequest request, string id) =>
        {
            if (Open(store, request, id) is not { } session) return Problem(404, "Unknown session.");
            lock (session)
                return session.Mesh is { } mesh ? Results.Text(Obj(mesh), "model/obj") : Problem(404, "No mesh yet.");
        });

        sessions.MapDelete("/{id}", (SessionStore store, HttpRequest request, string id) =>
        {
            if (Open(store, request, id) is null) return Problem(404, "Unknown session.");
            store.Delete(id);
            return Results.NoContent();
        });
    }

    /// <summary>
    /// How much of the turn has photos, 360 when no gap between neighbours is left that another photo would fit in.
    /// Counting 5° sectors never gets there on a mat turned by hand: photos 5.3° apart skip some.
    /// </summary>
    public static float Covered(IEnumerable<float> anglesDegrees)
    {
        var angles = anglesDegrees.Order().ToList();
        float covered = 0;
        for (int i = 0; i < angles.Count; i++)
        {
            float gap = i + 1 < angles.Count ? angles[i + 1] - angles[i] : angles[0] + 360 - angles[^1];
            covered += MathF.Min(gap, 2 * MatTurntableScan.StepDegrees);
        }
        return covered;
    }

    private static ScanSession? Open(SessionStore store, HttpRequest request, string id) =>
        store.Open(id, request.Headers["X-Session-Key"]);

    private static IResult Problem(int status, string message) => Results.Json(new { error = message }, statusCode: status);

    private static async Task<GrayImage?> ReadImage(HttpRequest request, int width, int height)
    {
        if (width is < MinSide or > MaxSide || height is < MinSide or > MaxSide) return null;
        if (request.ContentLength != width * height) return null;
        var pixels = new byte[width * height];
        await request.Body.ReadExactlyAsync(pixels, request.HttpContext.RequestAborted);
        return new GrayImage(width, height, pixels);
    }

    /// <summary>The mesh as OBJ, in metres, +Y up, the mat at y = 0.</summary>
    private static string Obj(TriangleMesh mesh)
    {
        var c = CultureInfo.InvariantCulture;
        var obj = new StringBuilder();
        foreach (var p in mesh.Positions) obj.Append(c, $"v {p.X:F5} {p.Y:F5} {p.Z:F5}\n");
        for (int i = 0; i < mesh.Indices.Count; i += 3)
            obj.Append(c, $"f {mesh.Indices[i] + 1} {mesh.Indices[i + 1] + 1} {mesh.Indices[i + 2] + 1}\n");
        return obj.ToString();
    }
}

/// <summary>The piece's outside size: the smallest rectangle around it on the mat, and its height above the mat.</summary>
public readonly record struct MeshSize(float Width, float Depth, float Height)
{
    /// <param name="trim">Share of the vertices left out at each end. A few stray ones on an edge otherwise set the
    /// size; on a round piece trimming 1 % takes about 1 % of the diameter off each side.</param>
    public static MeshSize Of(TriangleMesh mesh, float trim = 0)
    {
        int n = mesh.Positions.Count, cut = (int)(n * trim);
        var values = new float[n];
        float Extent(Func<Vector3, float> along)
        {
            for (int i = 0; i < n; i++) values[i] = along(mesh.Positions[i]);
            Array.Sort(values);
            return values[n - 1 - cut] - values[cut];
        }
        var best = (Width: 0f, Depth: 0f, Area: float.MaxValue);
        for (int degrees = 0; degrees < 90; degrees++)
        {
            float a = degrees * MathF.PI / 180, cos = MathF.Cos(a), sin = MathF.Sin(a);
            float u = Extent(p => cos * p.X + sin * p.Z), v = Extent(p => cos * p.Z - sin * p.X);
            if (u * v < best.Area) best = (u, v, u * v);
        }
        Extent(p => p.Y);
        return new MeshSize(MathF.Max(best.Width, best.Depth), MathF.Min(best.Width, best.Depth), values[n - 1 - cut]);
    }
}
