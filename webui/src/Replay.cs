using System.Collections.Concurrent;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Threading.Channels;
using EspLego.Native;

namespace EspLego.WebUi;

public enum ReplayStatus { Queued, Running, Done, Failed }

public sealed record ReplayJob(string Key, string Run, ReplayStatus Status, string? Error);

/// <summary>Replays a recording through the same tracking code as the device (the native library),
/// one at a time on a background queue; results are cached as JSON in /data/cache.</summary>
public sealed class ReplayService : BackgroundService
{
    /// <summary>Bump when the result shape or the library's output changes: old cache files stop matching.</summary>
    private const string Version = "1";
    public const float StepSeconds = 0.2f;
    private const int MaxGeometries = 200;

    private readonly RunStore _runs;
    private readonly LayoutStore _layouts;
    private readonly string _cache;
    private readonly Channel<(string Key, string Run, string? Layout)> _queue = Channel.CreateUnbounded<(string, string, string?)>();
    private readonly ConcurrentDictionary<string, ReplayJob> _jobs = new();

    public ReplayService(RunStore runs, LayoutStore layouts, string dataDir)
    {
        _runs = runs;
        _layouts = layouts;
        _cache = Path.Combine(dataDir, "cache");
        Directory.CreateDirectory(_cache);
    }

    public string CachePath(string key) => Path.Combine(_cache, key + ".json");

    /// <summary>The layout a replay starts from: "run" (the one saved with the recording, if any), "none"
    /// (an empty map), or "snap:NAME" (a saved snapshot). Null text = start empty.</summary>
    public string? ResolveLayout(string run, string choice) => choice switch
    {
        "none" => null,
        "run" => File.Exists(_runs.LayoutPathOf(run)) ? File.ReadAllText(_runs.LayoutPathOf(run)) : null,
        _ when choice.StartsWith("snap:", StringComparison.Ordinal) => _layouts.Read(choice[5..]) ?? throw new KeyNotFoundException("no such layout"),
        _ => throw new ArgumentException("layout must be run, none or snap:NAME"),
    };

    public static string KeyFor(string run, byte[] csv, string? layout)
    {
        var h = SHA256.HashData([.. csv, 0, .. Encoding.UTF8.GetBytes(Version), 0, .. Encoding.UTF8.GetBytes(layout ?? "\u0001none")]);
        return run[..^4] + "." + Convert.ToHexString(h)[..12].ToLowerInvariant();
    }

    /// <summary>Queues a replay (or returns the finished one when the same inputs were replayed before).</summary>
    public ReplayJob Enqueue(string run, string layoutChoice)
    {
        if (!_runs.Exists(run)) throw new FileNotFoundException(run);
        var layout = ResolveLayout(run, layoutChoice);
        var key = KeyFor(run, File.ReadAllBytes(_runs.PathOf(run)), layout);
        if (File.Exists(CachePath(key))) return _jobs[key] = new ReplayJob(key, run, ReplayStatus.Done, null);
        if (_jobs.TryGetValue(key, out var j) && j.Status is ReplayStatus.Queued or ReplayStatus.Running) return j;
        var job = _jobs[key] = new ReplayJob(key, run, ReplayStatus.Queued, null);
        _queue.Writer.TryWrite((key, run, layout));
        return job;
    }

    public ReplayJob? Find(string key) =>
        _jobs.TryGetValue(key, out var j) ? j
        : File.Exists(CachePath(key)) ? new ReplayJob(key, key.Split('.')[0] + ".csv", ReplayStatus.Done, null) : null;

    protected override async Task ExecuteAsync(CancellationToken stop)
    {
        await foreach (var (key, run, layout) in _queue.Reader.ReadAllAsync(stop))
        {
            _jobs[key] = new ReplayJob(key, run, ReplayStatus.Running, null);
            try
            {
                var json = await Task.Run(() => Run(_runs.PathOf(run), run, layout), stop);
                var tmp = CachePath(key) + ".part";
                await File.WriteAllBytesAsync(tmp, json, stop);
                File.Move(tmp, CachePath(key), overwrite: true);
                _jobs[key] = new ReplayJob(key, run, ReplayStatus.Done, null);
            }
            catch (Exception e) when (!stop.IsCancellationRequested)
            {
                _jobs[key] = new ReplayJob(key, run, ReplayStatus.Failed, e.Message);
            }
        }
    }

    /// <summary>The replay itself, synchronously: new pipeline, the layout, the recording, then the curves
    /// and the final layout.</summary>
    public static byte[] Run(string csvPath, string runName, string? layout)
    {
        using var p = new TrackingPipeline();
        if (layout != null && !p.LoadLayout(layout)) throw new InvalidDataException("the layout cannot be read");

        var ms = new MemoryStream();
        using var w = new Utf8JsonWriter(ms);
        // states are rows of numbers (the field list says which): 10 minutes at 5 Hz stay small
        var states = new List<float[]>();
        var geos = new List<(float T, string Json)>();
        long t0 = 0;
        uint lastStamp = 0;
        var lastGeoT = float.NegativeInfinity;
        var ok = p.ReplayFile(csvPath, StepSeconds, s =>
        {
            if (states.Count == 0) t0 = s.t_us;
            var t = (s.t_us - t0) / 1e6f;
            // a new geometry when the map changed, at most every 2 s of the run (trails grow all the time)
            if ((geos.Count == 0 || s.geometry_stamp != lastStamp) && (geos.Count == 0 || t - lastGeoT >= 2f) && geos.Count < MaxGeometries)
            {
                geos.Add((t, p.GeometryJson()));
                lastStamp = s.geometry_stamp;
                lastGeoT = t;
            }
            states.Add([t, s.x, s.y, s.hdg, s.on, s.unsure, s.sure, s.stationary, s.speed_cms, s.level,
                        s.located_route, geos.Count - 1, s.heading_deg]);
        });
        if (!ok || states.Count == 0) throw new InvalidDataException("the recording is empty or has no calibration");
        // the final map, whatever the 2 s spacing skipped
        var last = p.State();
        if (last.geometry_stamp != lastStamp) geos.Add(((last.t_us - t0) / 1e6f, p.GeometryJson()));

        w.WriteStartObject();
        w.WriteString("run", runName);
        w.WriteNumber("durationS", states[^1][0]);
        w.WriteNumber("stepS", StepSeconds);
        w.WritePropertyName("fields");
        JsonSerializer.Serialize(w, new[] { "t", "x", "y", "hdg", "on", "unsure", "sure", "stationary", "speed", "level", "route", "geo", "heading" });
        w.WriteStartArray("states");
        foreach (var r in states)
        {
            w.WriteStartArray();
            foreach (var v in r) WriteNum(w, v);
            w.WriteEndArray();
        }
        w.WriteEndArray();
        w.WriteStartArray("geometries");
        foreach (var (t, json) in geos)
        {
            w.WriteStartObject();
            w.WriteNumber("t", t);
            w.WritePropertyName("g");
            w.WriteRawValue(json);
            w.WriteEndObject();
        }
        w.WriteEndArray();
        w.WriteStartArray("curves");
        foreach (var g in p.Segments())
        {
            w.WriteStartObject();
            w.WriteNumber("t", (g.t_start_us - t0) / 1e6f);
            w.WriteString("dir", g.type == 1 ? "L" : "R");
            w.WriteNumber("pieces", g.pieces);
            w.WriteNumber("angle", g.angle_deg);
            w.WriteNumber("rate", g.mean_rate_dps);
            w.WriteNumber("duration", g.duration_s);
            w.WriteNumber("radiusCm", g.radius_cm);
            w.WriteBoolean("kink", g.kink != 0);
            w.WriteString("radius", g.wide != 0 ? "R56" : "R40");
            w.WriteEndObject();
        }
        w.WriteEndArray();
        w.WriteString("layout", p.SaveLayout());
        w.WriteEndObject();
        w.Flush();
        return ms.ToArray();
    }

    private static void WriteNum(Utf8JsonWriter w, float v)
    {
        if (float.IsFinite(v)) w.WriteNumberValue(MathF.Round(v, 2));
        else w.WriteNullValue();
    }
}
