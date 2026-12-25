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
    public TriangleMesh? Mesh { get; set; }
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
