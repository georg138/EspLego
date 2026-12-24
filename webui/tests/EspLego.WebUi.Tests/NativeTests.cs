using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using EspLego.Native;

namespace EspLego.WebUi.Tests;

// The C ABI over lib/tracking, through the generated bindings. The golden
// files come from webui/native/tools/replay_dump (the library without the
// ABI); the firmware's host tests compare against the same files.
public class NativeTests
{
    // the summary format of lib/tracking/run_summary.cpp
    private static string Summary(TrackingPipeline p)
    {
        var sb = new StringBuilder();
        foreach (var g in p.Segments())
            sb.Append(g.type == 1 ? 'L' : 'R').Append(' ').Append(g.pieces).Append(' ')
              .Append((g.type == 1 ? 1 : -1) * (int)Math.Round(g.pieces * 22.5)).Append(' ')
              .Append(g.wide != 0 ? "R56" : "R40").Append(g.kink != 0 ? " kink" : "").Append('\n');
        sb.Append("---\n").Append(p.SaveLayout());
        return sb.ToString();
    }

    private static string Replay(string? layout)
    {
        using var p = new TrackingPipeline();
        if (layout != null) Assert.True(p.LoadLayout(File.ReadAllText(Repo.Data(layout))));
        Assert.True(p.ReplayFile(Repo.Data("run_033.csv"), 0.2f));
        return Summary(p);
    }

    [Fact]
    public void Replay_matches_the_host_replay()
    {
        Assert.Equal(File.ReadAllText(Repo.Golden("run_033.txt")), Replay(null));
    }

    [Fact]
    public void Replay_on_a_saved_layout_matches_the_host_replay()
    {
        Assert.Equal(File.ReadAllText(Repo.Golden("run_033.on_wrong_switches.txt")),
                     Replay("layout_wrong_switches.txt"));
    }

    [Fact]
    public void Replay_steps_are_spaced_and_the_last_one_is_the_end()
    {
        using var p = new TrackingPipeline();
        var steps = new List<EspState>();
        Assert.True(p.ReplayFile(Repo.Data("run_033.csv"), 1.0f, steps.Add));
        Assert.True(steps.Count > 10);
        for (var i = 2; i < steps.Count - 1; i++)
            Assert.True(steps[i].t_us - steps[i - 1].t_us >= 1_000_000 - 20_000);
        Assert.Equal(p.State().t_us, steps[^1].t_us);
    }

    [Fact]
    public void A_throwing_step_comes_out_as_an_exception()
    {
        using var p = new TrackingPipeline();
        Assert.Throws<InvalidOperationException>(() =>
            p.ReplayFile(Repo.Data("run_033.csv"), 1.0f, _ => throw new InvalidOperationException("boom")));
    }

    [Fact]
    public void Missing_file_is_false_not_a_crash()
    {
        using var p = new TrackingPipeline();
        Assert.False(p.ReplayFile("/nonexistent/run.csv", 1.0f));
        Assert.False(p.LoadLayout("not a layout"));
    }

    [Fact]
    public void Geometry_of_the_wrong_switches_layout_has_two_switches_61_cm_apart()
    {
        using var p = new TrackingPipeline();
        Assert.True(p.LoadLayout(File.ReadAllText(Repo.Data("layout_wrong_switches.txt"))));
        using var doc = JsonDocument.Parse(p.GeometryJson());
        var sw = doc.RootElement.GetProperty("switches").EnumerateArray().ToArray();
        Assert.Equal(2, sw.Length);
        var d = double.Hypot(sw[0][0].GetDouble() - sw[1][0].GetDouble(), sw[0][1].GetDouble() - sw[1][1].GetDouble());
        Assert.InRange(d, 59.5, 62.5);
        Assert.True(doc.RootElement.GetProperty("lines").GetArrayLength() > 10);
    }

    [Fact]
    public void Layout_round_trips_through_save_and_load()
    {
        using var a = new TrackingPipeline();
        Assert.True(a.LoadLayout(File.ReadAllText(Repo.Data("layout_wrong_switches.txt"))));
        var saved = a.SaveLayout();
        using var b = new TrackingPipeline();
        Assert.True(b.LoadLayout(saved));
        Assert.Equal(saved, b.SaveLayout());
        Assert.Equal(a.GeometryJson(), b.GeometryJson());
    }

    [Fact]
    public void Use_after_dispose_throws()
    {
        var p = new TrackingPipeline();
        p.Dispose();
        Assert.Throws<ObjectDisposedException>(() => p.State());
    }

    // A photo of an oval (4 straights, 8 R40 each way round), drawn here: one loop, no
    // switches; and an empty floor gives no layout, saying why.
    internal static byte[] OvalPhoto(int w, int h, bool track = true)
    {
        var px = new byte[w * h * 4];
        const double ppc = 5, half = 51.2 / 2, r = 32;
        for (var y = 0; y < h; y++)
            for (var x = 0; x < w; x++)
            {
                double X = (x - w / 2.0) / ppc, Y = (y - h / 2.0) / ppc;
                var d = Math.Abs(Math.Sqrt(Math.Pow(Math.Max(Math.Abs(X) - half, 0), 2) + Y * Y) - r);
                var on = track && d < 3.2;
                var i = (y * w + x) * 4;
                px[i] = (byte)(on ? 90 : 180); px[i + 1] = (byte)(on ? 90 : 140);
                px[i + 2] = (byte)(on ? 95 : 100); px[i + 3] = 255;
            }
        return px;
    }

    [Fact]
    public void A_photo_of_an_oval_gives_a_frozen_one_loop_layout()
    {
        var j = JsonDocument.Parse(PhotoReader.Map(OvalPhoto(900, 600), 900, 600, "")).RootElement;
        Assert.True(j.GetProperty("ok").GetBoolean(), j.GetProperty("why").GetString());
        Assert.Equal(1, j.GetProperty("routes").GetInt32());
        Assert.Equal(0, j.GetProperty("switch_count").GetInt32());
        Assert.Equal("s4 R8 s4 R8", j.GetProperty("loops")[0].GetProperty("pieces").GetString());
        Assert.StartsWith("frozen 1\n", j.GetProperty("layout").GetString());
        Assert.True(j.GetProperty("geometry").GetProperty("lines").GetArrayLength() > 0);

        var empty = JsonDocument.Parse(PhotoReader.Map(OvalPhoto(300, 200, false), 300, 200, null)).RootElement;
        Assert.False(empty.GetProperty("ok").GetBoolean());
        Assert.False(string.IsNullOrEmpty(empty.GetProperty("why").GetString()));
        var bad = JsonDocument.Parse(PhotoReader.Map(OvalPhoto(300, 200), 300, 200, "{\"track\":5}")).RootElement;
        Assert.False(bad.GetProperty("ok").GetBoolean());
        Assert.Throws<ArgumentException>(() => PhotoReader.Map(new byte[10], 300, 200, ""));
    }
}

// Alone, after the parallel tests: RSS is the whole process's, and a photo test running
// beside it (large buffers) counted as a leak here.
[CollectionDefinition("Serial", DisableParallelization = true)]
public class SerialCollection;

[Collection("Serial")]
public class LeakTests
{
    [Fact]
    public void A_hundred_pipelines_do_not_leak()
    {
        var layout = File.ReadAllText(Repo.Data("layout_wrong_switches.txt"));
        // Linux: the bytes glibc's malloc has handed out and not got back (RSS there also counts
        // what glibc keeps after a free, and the managed heap); elsewhere RSS
        static long Rss()
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
            if (OperatingSystem.IsLinux())
            {
                var m = MallInfo2();
                return (long)(m.uordblks + m.hblkhd);
            }
            return Process.GetCurrentProcess().WorkingSet64;
        }
        void One()
        {
            using var p = new TrackingPipeline();
            Assert.True(p.LoadLayout(layout));
            Assert.True(p.ReplayFile(Repo.Data("run_033.csv"), 5f));
            _ = p.GeometryJson();
            _ = p.SaveLayout();
        }
        for (var i = 0; i < 10; i++) One();  // warm up (allocator, JIT)
        var before = Rss();
        for (var i = 0; i < 100; i++) One();
        var grown = Rss() - before;
        // one replay holds a few MB while it runs; a leak of that per pipeline would be 100s of MB
        Assert.True(grown < 30L * 1024 * 1024, $"memory in use grew by {grown / 1024 / 1024} MB");
    }

    [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
    private struct MallInfo
    {
        public nuint arena, ordblks, smblks, hblks, hblkhd, usmblks, fsmblks, uordblks, fordblks, keepcost;
    }
    [System.Runtime.InteropServices.DllImport("libc", EntryPoint = "mallinfo2")]
    private static extern MallInfo MallInfo2();
}
