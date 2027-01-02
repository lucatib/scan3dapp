using System.Collections.Concurrent;
using System.Security.Cryptography;
using System.Text;
using Scanner.Capture;
using Scanner.Core.Meshing;
using Scanner.Core.Turntable;

namespace Scanner.Web;

/// <summary>One scan, held in memory only. Lock the session itself before touching its state.</summary>
public sealed class ScanSession(string id, string key, float ringRadius)
{
    public string Id { get; } = id;
    public string Key { get; } = key;
    public DateTimeOffset LastUsed { get; set; }

    public List<IReadOnlyList<MatDot>> CalibrationViews { get; } = new();
    public (int Width, int Height)? Size { get; set; }
    public CameraIntrinsics? Intrinsics { get; set; }
    public MatTurntableScan Scan { get; } = new() { RingRadius = ringRadius };

    /// <summary>For each kept photo, in the order of <see cref="MatTurntableScan.Views"/>.</summary>
    public List<PhotoInfo> Photos { get; } = new();

    /// <summary>The walk-around scan, when photos come with a WebXR pose instead of the mat.</summary>
    public XrScan Xr { get; } = new();

    public TriangleMesh? Mesh { get; set; }
}

/// <summary>Size and quality of a finished mesh, millimetres.</summary>
/// <param name="MaxRms">Null for a walk, whose photos are fitted together.</param>
public sealed record MeshReport(int Triangles, float WidthMm, float DepthMm, float HeightMm, float FullWidthMm,
    float FullDepthMm, float FullHeightMm, int Views, float MedianRms, float? MaxRms, double Seconds)
{
    /// <param name="onMat">The mesh stands on the mat at y = 0; otherwise its own lowest point is the floor.</param>
    public static MeshReport Of(TriangleMesh mesh, bool onMat, int views, float medianRms, float? maxRms, double seconds)
    {
        var size = MeshSize.Of(mesh, 0.01f, onMat);
        var full = MeshSize.Of(mesh, 0, onMat);
        return new MeshReport(mesh.TriangleCount, size.Width * 1000, size.Depth * 1000, size.Height * 1000,
            full.Width * 1000, full.Depth * 1000, full.Height * 1000, views, medianRms, maxRms, seconds);
    }
}

public sealed record PhotoInfo(double TimestampMs, int Orientation, float AngleDegrees, float RmsPixels);

/// <summary>Sessions by id, each opened only with its key and dropped when left idle.</summary>
public sealed class SessionStore(TimeProvider? time = null)
{
    public const int MaxSessions = 4;
    public static readonly TimeSpan IdleLimit = TimeSpan.FromMinutes(30);

    private readonly ConcurrentDictionary<string, ScanSession> _sessions = new();
    private readonly TimeProvider _time = time ?? TimeProvider.System;

    public ScanSession? Create(float ringRadius)
    {
        Sweep();
        lock (_sessions)
        {
            if (_sessions.Count >= MaxSessions) return null;
            var session = new ScanSession(Random(), Random(), ringRadius) { LastUsed = _time.GetUtcNow() };
            _sessions[session.Id] = session;
            return session;
        }
    }

    public ScanSession? Open(string id, string? key)
    {
        if (key is null || !_sessions.TryGetValue(id, out var session)) return null;
        if (!CryptographicOperations.FixedTimeEquals(Encoding.UTF8.GetBytes(key), Encoding.UTF8.GetBytes(session.Key)))
            return null;
        session.LastUsed = _time.GetUtcNow();
        return session;
    }

    public void Delete(string id) => _sessions.TryRemove(id, out _);

    public void Sweep()
    {
        var limit = _time.GetUtcNow() - IdleLimit;
        foreach (var session in _sessions.Values.Where(s => s.LastUsed < limit)) Delete(session.Id);
    }

    private static string Random() => Convert.ToHexStringLower(RandomNumberGenerator.GetBytes(16));
}

/// <summary>Drops idle sessions even when nobody is calling.</summary>
public sealed class SessionSweeper(SessionStore store) : BackgroundService
{
    protected override async Task ExecuteAsync(CancellationToken stoppingToken)
    {
        using var timer = new PeriodicTimer(TimeSpan.FromMinutes(1));
        while (await timer.WaitForNextTickAsync(stoppingToken)) store.Sweep();
    }
}
