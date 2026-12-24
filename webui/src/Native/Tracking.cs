using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.ExceptionServices;
using System.Runtime.InteropServices;
using System.Text;

namespace EspLego.Native;

/// <summary>Finds libesplego_tracking: next to the app (the container), else
/// webui/native/build/ above the working directory or the assembly (local
/// development; macOS .dylib, Linux .so), or ESPLEGO_NATIVE_DIR.</summary>
internal static class NativeLoader
{
    [ModuleInitializer]
    internal static void Init() =>
        NativeLibrary.SetDllImportResolver(typeof(EspTracking).Assembly, Resolve);

    private static IntPtr Resolve(string name, Assembly asm, DllImportSearchPath? path)
    {
        if (name != "esplego_tracking") return IntPtr.Zero;
        if (NativeLibrary.TryLoad(name, asm, path, out var h)) return h;
        var file = OperatingSystem.IsMacOS() ? "libesplego_tracking.dylib"
                 : OperatingSystem.IsWindows() ? "esplego_tracking.dll" : "libesplego_tracking.so";
        foreach (var dir in Candidates())
        {
            var full = Path.Combine(dir, file);
            if (File.Exists(full) && NativeLibrary.TryLoad(full, out h)) return h;
        }
        return IntPtr.Zero;
    }

    private static IEnumerable<string> Candidates()
    {
        var env = Environment.GetEnvironmentVariable("ESPLEGO_NATIVE_DIR");
        if (!string.IsNullOrEmpty(env)) yield return env;
        yield return AppContext.BaseDirectory;
        foreach (var start in new[] { AppContext.BaseDirectory, Directory.GetCurrentDirectory() })
            for (var d = new DirectoryInfo(start); d != null; d = d.Parent)
            {
                yield return Path.Combine(d.FullName, "native", "build");
                yield return Path.Combine(d.FullName, "webui", "native", "build");
            }
    }
}

/// <summary>One tracking pipeline (frees itself with esp_pipeline_free).</summary>
internal sealed unsafe class PipelineHandle : SafeHandle
{
    public PipelineHandle() : base(IntPtr.Zero, true) { }
    public override bool IsInvalid => handle == IntPtr.Zero;
    internal EspPipeline* Ptr => (EspPipeline*)handle;

    internal static PipelineHandle Create()
    {
        var h = new PipelineHandle();
        h.SetHandle((IntPtr)EspTracking.esp_pipeline_new());
        if (h.IsInvalid) throw new OutOfMemoryException("esp_pipeline_new failed");
        return h;
    }

    protected override bool ReleaseHandle()
    {
        EspTracking.esp_pipeline_free((EspPipeline*)handle);
        return true;
    }
}

/// <summary>Idiomatic layer over the generated bindings (EspTracking.g.cs).</summary>
public sealed unsafe class TrackingPipeline : IDisposable
{
    private readonly PipelineHandle _h = PipelineHandle.Create();

    public void Dispose() => _h.Dispose();

    public void SetCalibration(ReadOnlySpan<float> bias, ReadOnlySpan<float> up)
    {
        if (bias.Length != 3 || up.Length != 3) throw new ArgumentException("3 values each");
        fixed (float* b = bias)
        fixed (float* u = up)
            EspTracking.esp_set_calibration(Ptr(), b, u);
    }

    public void Feed(long tUs, float gx, float gy, float gz, float ax, float ay, float az) =>
        EspTracking.esp_feed(Ptr(), tUs, gx, gy, gz, ax, ay, az);

    public void SetDrive(bool known, int pct, float level = -1) =>
        EspTracking.esp_set_drive(Ptr(), known ? 1 : 0, pct, level);

    public bool LoadLayout(string text)
    {
        fixed (byte* t = Utf8(text))
            return EspTracking.esp_load_layout(Ptr(), (sbyte*)t) != 0;
    }

    public string SaveLayout() => TakeString(EspTracking.esp_save_layout(Ptr()));

    /// <summary>The same JSON as the CoreS3's /api/geometry.</summary>
    public string GeometryJson() => TakeString(EspTracking.esp_geometry_json(Ptr()));

    public EspState State()
    {
        EspState s;
        if (EspTracking.esp_state(Ptr(), &s) == 0) throw new InvalidOperationException("esp_state failed");
        return s;
    }

    /// <summary>The curves found so far (straights are not kept).</summary>
    public IReadOnlyList<EspSegment> Segments()
    {
        var p = Ptr();
        var n = EspTracking.esp_segment_count(p);
        var list = new List<EspSegment>(n);
        for (var i = 0; i < n; i++)
        {
            EspSegment g;
            if (EspTracking.esp_segment(p, i, &g) != 0) list.Add(g);
        }
        return list;
    }

    /// <summary>Replays a recording (the SD log's CSV); <paramref name="step"/> gets the
    /// state every <paramref name="everySeconds"/> of recorded time and after the last sample.
    /// False when the file is unreadable or empty.</summary>
    public bool ReplayFile(string path, float everySeconds, Action<EspState>? step = null)
    {
        var ctx = new ReplayContext(step);
        var gc = GCHandle.Alloc(ctx);
        try
        {
            int ok;
            fixed (byte* pp = Utf8(path))
                ok = EspTracking.esp_replay_file(Ptr(), (sbyte*)pp, everySeconds,
                    step == null ? null : &OnStep, (void*)GCHandle.ToIntPtr(gc));
            ctx.Error?.Throw();
            return ok != 0;
        }
        finally { gc.Free(); }
    }

    private sealed class ReplayContext(Action<EspState>? step)
    {
        public readonly Action<EspState>? Step = step;
        public ExceptionDispatchInfo? Error;
    }

    // Exceptions must not unwind into native frames: kept and rethrown after the call.
    [UnmanagedCallersOnly(CallConvs = [typeof(CallConvCdecl)])]
    private static void OnStep(void* user, EspState* state)
    {
        var ctx = (ReplayContext?)GCHandle.FromIntPtr((IntPtr)user).Target;
        if (ctx?.Step == null || ctx.Error != null) return;
        try { ctx.Step(*state); }
        catch (Exception e) { ctx.Error = ExceptionDispatchInfo.Capture(e); }
    }

    private EspPipeline* Ptr()
    {
        if (_h.IsClosed) throw new ObjectDisposedException(nameof(TrackingPipeline));
        return _h.Ptr;
    }

    private static byte[] Utf8(string s) => Encoding.UTF8.GetBytes(s + "\0");

    // a malloc'd UTF-8 string from the library: copied, then freed with esp_free
    private static string TakeString(sbyte* p)
    {
        if (p == null) throw new InvalidOperationException("the native call failed");
        try { return Marshal.PtrToStringUTF8((IntPtr)p) ?? ""; }
        finally { EspTracking.esp_free(p); }
    }
}

/// <summary>The track map from a photo of the layout (lib/photo, esp_photo_map): the JSON
/// lib/photo/photo_json.h describes (layout text, geometry, overlays in photo pixels).</summary>
public static unsafe class PhotoReader
{
    public static string Map(ReadOnlySpan<byte> rgba, int w, int h, string? hintsJson)
    {
        if (w < 1 || h < 1 || rgba.Length != (long)w * h * 4)
            throw new ArgumentException("rgba must be w x h x 4 bytes");
        var hints = Encoding.UTF8.GetBytes((hintsJson ?? "") + "\0");
        fixed (byte* p = rgba)
        fixed (byte* hp = hints)
        {
            var r = EspTracking.esp_photo_map(p, w, h, (sbyte*)hp);
            if (r == null) throw new ArgumentException("esp_photo_map refused the photo");
            try { return Marshal.PtrToStringUTF8((IntPtr)r) ?? ""; }
            finally { EspTracking.esp_free(r); }
        }
    }

    // From the photo's file (JPEG / PNG): one that is not, or too large, gives ok:false and why.
    public static string MapFile(ReadOnlySpan<byte> file, string? hintsJson)
    {
        if (file.IsEmpty) throw new ArgumentException("no photo");
        var hints = Encoding.UTF8.GetBytes((hintsJson ?? "") + "\0");
        fixed (byte* p = file)
        fixed (byte* hp = hints)
        {
            var r = EspTracking.esp_photo_map_file(p, file.Length, (sbyte*)hp);
            if (r == null) throw new ArgumentException("esp_photo_map_file refused the photo");
            try { return Marshal.PtrToStringUTF8((IntPtr)r) ?? ""; }
            finally { EspTracking.esp_free(r); }
        }
    }
}
