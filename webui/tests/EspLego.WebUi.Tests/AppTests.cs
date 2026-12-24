using System.Net;
using System.Net.Http.Json;
using System.Text;
using System.Text.Json;
using EspLego.WebUi;
using Microsoft.AspNetCore.Mvc.Testing;
using Microsoft.AspNetCore.TestHost;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.DependencyInjection.Extensions;

namespace EspLego.WebUi.Tests;

public class SyncTests
{
    [Fact]
    public async Task Downloads_new_runs_with_the_map_beside_them_and_leaves_the_rest()
    {
        using var tmp = new TempDir();
        var store = new RunStore(tmp.Path);
        var dev = new FakeDevice { Layout = "the map" };
        dev.Files["run_001.csv"] = "aaa"u8.ToArray();
        dev.Files["run_002.csv"] = "bbbb"u8.ToArray();

        var got = await RecordingSync.SyncOnceAsync(dev, store, default);

        Assert.Equal(["run_001.csv", "run_002.csv"], got);
        Assert.Equal("bbbb", File.ReadAllText(store.PathOf("run_002.csv")));
        Assert.Equal("the map", File.ReadAllText(store.LayoutPathOf("run_002.csv")));

        // a second pass downloads nothing, and the map beside a run stays the one of its time
        dev.Layout = "a newer map";
        Assert.Empty(await RecordingSync.SyncOnceAsync(dev, store, default));
        Assert.Equal("the map", File.ReadAllText(store.LayoutPathOf("run_001.csv")));

        dev.Files["run_003.csv"] = "c"u8.ToArray();
        Assert.Equal(["run_003.csv"], await RecordingSync.SyncOnceAsync(dev, store, default));
        Assert.Equal("a newer map", File.ReadAllText(store.LayoutPathOf("run_003.csv")));
        Assert.Empty(dev.Deleted);  // sync never deletes on the device
        Assert.Equal(3, store.List().Count);
    }

    [Fact]
    public async Task Offline_device_is_quietly_nothing()
    {
        using var tmp = new TempDir();
        var dev = new FakeDevice { Online = false };
        Assert.Empty(await RecordingSync.SyncOnceAsync(dev, new RunStore(tmp.Path), default));
    }

    [Fact]
    public async Task A_cut_off_download_leaves_no_run_behind_and_is_retried()
    {
        using var tmp = new TempDir();
        var store = new RunStore(tmp.Path);
        var dev = new FakeDevice { FailDownloads = true };
        dev.Files["run_005.csv"] = "0123456789"u8.ToArray();
        Assert.Empty(await RecordingSync.SyncOnceAsync(dev, store, default));
        Assert.Empty(store.List());
        Assert.Empty(Directory.GetFiles(Path.Combine(tmp.Path, "runs")));  // no .part either

        dev.FailDownloads = false;
        Assert.Equal(["run_005.csv"], await RecordingSync.SyncOnceAsync(dev, store, default));
    }

    [Fact]
    public async Task A_run_whose_size_changed_is_fetched_again()
    {
        using var tmp = new TempDir();
        var store = new RunStore(tmp.Path);
        var dev = new FakeDevice();
        dev.Files["run_007.csv"] = "abc"u8.ToArray();
        await RecordingSync.SyncOnceAsync(dev, store, default);
        dev.Files["run_007.csv"] = "abcdef"u8.ToArray();
        Assert.Equal(["run_007.csv"], await RecordingSync.SyncOnceAsync(dev, store, default));
        Assert.Equal("abcdef", File.ReadAllText(store.PathOf("run_007.csv")));
    }

    [Theory]
    [InlineData("run_033.csv", true)]
    [InlineData("run_1.csv", true)]
    [InlineData("../run_033.csv", false)]
    [InlineData("run_033.csv/../x", false)]
    [InlineData("run_033.layout.txt", false)]
    [InlineData("layout.txt", false)]
    [InlineData("run_.csv", false)]
    public void Only_plain_run_names_are_accepted(string name, bool ok) => Assert.Equal(ok, RunStore.IsRunName(name));

    [Fact]
    public void The_device_list_is_parsed_and_junk_is_dropped()
    {
        var l = DeviceClient.ParseList("run_001.csv 100\nrun_002.csv 2048\nevil/../x 5\nrun_003.csv notanumber\n");
        Assert.Equal([new DeviceFile("run_001.csv", 100), new DeviceFile("run_002.csv", 2048)], l);
    }
}

public class LiveTests
{
    [Fact]
    public async Task The_poller_reads_the_device_only_while_somebody_listens()
    {
        var dev = new FakeDevice();
        var hub = new LiveHub();
        var poller = new LivePoller(dev, hub);
        await poller.StartAsync(default);
        await Task.Delay(700);
        Assert.Equal(0, dev.StateReads);  // nobody connected: the CoreS3 may sleep

        using (var sub = hub.Subscribe())
        {
            using var cts = new CancellationTokenSource(3000);
            Assert.Equal(dev.State, await sub.Reader.ReadAsync(cts.Token));
            await Task.Delay(700);
            Assert.True(dev.StateReads >= 3);
            Assert.Equal(0, dev.WakeReads);  // watching doesn't keep the CoreS3 awake
        }
        await Task.Delay(400);  // the in-flight poll finishes
        var after = dev.StateReads;
        await Task.Delay(700);
        Assert.Equal(after, dev.StateReads);
        await poller.StopAsync(default);
    }

    [Fact]
    public async Task An_offline_device_is_published_as_offline_and_retried_slowly()
    {
        var dev = new FakeDevice { Online = false };
        var hub = new LiveHub();
        var poller = new LivePoller(dev, hub);
        await poller.StartAsync(default);
        using var sub = hub.Subscribe();
        using var cts = new CancellationTokenSource(3000);
        Assert.Equal(LiveHub.Offline, await sub.Reader.ReadAsync(cts.Token));
        await Task.Delay(1000);
        Assert.True(dev.StateReads <= 2);  // 2 s between tries, not 4 Hz
        await poller.StopAsync(default);
    }
}

public class ReplayTests
{
    private static (RunStore, LayoutStore, ReplayService) Make(TempDir tmp)
    {
        var runs = new RunStore(tmp.Path);
        File.Copy(Repo.Data("run_033.csv"), runs.PathOf("run_033.csv"));
        return (runs, new LayoutStore(tmp.Path), null!);
    }

    [Fact]
    public void A_replay_has_states_geometry_curves_and_the_final_layout()
    {
        using var tmp = new TempDir();
        var (runs, _, _) = Make(tmp);
        using var doc = JsonDocument.Parse(ReplayService.Run(runs.PathOf("run_033.csv"), "run_033.csv", null));
        var r = doc.RootElement;
        Assert.True(r.GetProperty("durationS").GetDouble() > 20);
        var states = r.GetProperty("states");
        Assert.True(states.GetArrayLength() > 100);
        Assert.Equal(r.GetProperty("fields").GetArrayLength(), states[0].GetArrayLength());
        Assert.True(r.GetProperty("geometries").GetArrayLength() >= 1);
        Assert.True(r.GetProperty("curves").GetArrayLength() >= 9);
        Assert.Contains("\n", r.GetProperty("layout").GetString());
        // states are at the replay step
        Assert.InRange(states[1][0].GetDouble() - states[0][0].GetDouble(), 0.19, 0.25);
    }

    [Fact]
    public async Task Same_inputs_make_the_same_key_and_the_second_ask_is_cached()
    {
        using var tmp = new TempDir();
        var (runs, layouts, _) = Make(tmp);
        var svc = new ReplayService(runs, layouts, tmp.Path);
        await svc.StartAsync(default);
        var job = svc.Enqueue("run_033.csv", "none");
        for (var i = 0; i < 200 && svc.Find(job.Key)?.Status is not (ReplayStatus.Done or ReplayStatus.Failed); i++) await Task.Delay(100);
        Assert.Equal(ReplayStatus.Done, svc.Find(job.Key)!.Status);
        Assert.True(File.Exists(svc.CachePath(job.Key)));
        var again = svc.Enqueue("run_033.csv", "none");
        Assert.Equal(job.Key, again.Key);
        Assert.Equal(ReplayStatus.Done, again.Status);
        // another start map is another result
        layouts.Save("wrong", File.ReadAllText(Repo.Data("layout_wrong_switches.txt")));
        Assert.NotEqual(job.Key, svc.Enqueue("run_033.csv", "snap:wrong").Key);
        await svc.StopAsync(default);
    }

    [Fact]
    public void Saved_layouts_must_be_readable_by_the_tracking_library()
    {
        using var tmp = new TempDir();
        var layouts = new LayoutStore(tmp.Path);
        Assert.False(layouts.Save("junk", "not a layout"));
        Assert.False(layouts.Save("../evil", File.ReadAllText(Repo.Data("layout_wrong_switches.txt"))));
        Assert.True(layouts.Save("wrong", File.ReadAllText(Repo.Data("layout_wrong_switches.txt"))));
        Assert.Equal(["wrong"], layouts.List().Select(l => l.Name));
        Assert.Contains("switches", LayoutStore.Geometry(layouts.Read("wrong")!));
        Assert.True(layouts.Delete("wrong"));
    }
}

public class ApiTests : IClassFixture<ApiTests.Factory>
{
    public sealed class Factory : WebApplicationFactory<Program>
    {
        public readonly TempDir Tmp = new();
        public readonly FakeDevice Device = new() { Layout = File.ReadAllText(Repo.Data("layout_wrong_switches.txt")) };

        protected override void ConfigureWebHost(Microsoft.AspNetCore.Hosting.IWebHostBuilder b)
        {
            b.UseSetting("Data:Dir", Tmp.Path);
            b.UseSetting("Sync:Enabled", "false");
            b.ConfigureTestServices(s => s.Replace(ServiceDescriptor.Singleton<IDevice>(Device)));
        }
    }

    private readonly Factory _f;
    public ApiTests(Factory f) => _f = f;

    private static StringContent Plain(string t) => new(t, Encoding.UTF8, "text/plain");

    [Fact]
    public async Task The_page_files_are_checked_again_on_every_load()
    {
        var c = _f.CreateClient();
        foreach (var path in new[] { "/", "/app.js", "/style.css" })
        {
            var r = await c.GetAsync(path);
            Assert.Equal(HttpStatusCode.OK, r.StatusCode);
            Assert.True(r.Headers.CacheControl?.NoCache, path);
        }
    }

    // As the page sends it: the photo's JPEG file (the real figure 8), not raw pixels
    [Fact]
    public async Task A_photo_file_is_read_and_a_file_that_is_no_photo_says_why()
    {
        var c = _f.CreateClient();
        MultipartFormDataContent Form(byte[] file) => new()
        {
            { new StringContent(""), "hints" }, { new ByteArrayContent(file), "image", "photo.jpg" },
        };
        var r = await c.PostAsync("/api/photo/map", Form(File.ReadAllBytes(Repo.Data("photo_fig8.jpg"))));
        Assert.Equal(HttpStatusCode.OK, r.StatusCode);
        var j = JsonDocument.Parse(await r.Content.ReadAsStringAsync()).RootElement;
        Assert.True(j.GetProperty("ok").GetBoolean());
        Assert.Equal(1381, j.GetProperty("w").GetInt32());
        Assert.Equal(2, j.GetProperty("routes").GetInt32());
        Assert.Equal(2, j.GetProperty("switch_count").GetInt32());

        r = await c.PostAsync("/api/photo/map", Form(Encoding.UTF8.GetBytes("this is not a photo at all")));
        Assert.Equal(HttpStatusCode.OK, r.StatusCode);
        j = JsonDocument.Parse(await r.Content.ReadAsStringAsync()).RootElement;
        Assert.False(j.GetProperty("ok").GetBoolean());
        Assert.Contains("JPEG", j.GetProperty("why").GetString());
    }

    [Fact]
    public async Task A_photo_is_read_into_a_layout_and_bad_ones_are_refused()
    {
        var c = _f.CreateClient();
        MultipartFormDataContent Form(int w, int h, byte[] px)
        {
            var f = new MultipartFormDataContent
            {
                { new StringContent(w.ToString()), "w" }, { new StringContent(h.ToString()), "h" },
                { new StringContent(""), "hints" }, { new ByteArrayContent(px), "rgba", "rgba" },
            };
            return f;
        }
        var r = await c.PostAsync("/api/photo/map", Form(900, 600, NativeTests.OvalPhoto(900, 600)));
        Assert.Equal(HttpStatusCode.OK, r.StatusCode);
        Assert.Contains("\"routes\":1", await r.Content.ReadAsStringAsync());
        Assert.Equal(HttpStatusCode.BadRequest, (await c.PostAsync("/api/photo/map", Form(900, 600, new byte[100]))).StatusCode);
        Assert.Equal(HttpStatusCode.BadRequest, (await c.PostAsync("/api/photo/map", Form(2000, 600, new byte[2000 * 600 * 4]))).StatusCode);
        Assert.Equal(HttpStatusCode.BadRequest, (await c.PostAsync("/api/photo/map", Plain("x"))).StatusCode);
    }

    [Fact]
    public async Task Commands_are_passed_to_the_device_and_state_and_geometry_proxied()
    {
        var c = _f.CreateClient();
        var r = await c.PostAsync("/api/cmd", Plain("auto on"));
        Assert.Equal(HttpStatusCode.Accepted, r.StatusCode);
        Assert.Contains("auto on", _f.Device.Commands);
        Assert.Equal(HttpStatusCode.BadRequest, (await c.PostAsync("/api/cmd", Plain("a\nb"))).StatusCode);
        Assert.Equal("{\"lines\":[]}", await c.GetStringAsync("/api/geometry"));
        Assert.Contains("drive", await c.GetStringAsync("/api/state"));

        _f.Device.Online = false;
        Assert.Equal(HttpStatusCode.ServiceUnavailable, (await c.GetAsync("/api/geometry")).StatusCode);
        Assert.Equal(HttpStatusCode.ServiceUnavailable, (await c.PostAsync("/api/cmd", Plain("stop"))).StatusCode);
        _f.Device.Online = true;
    }

    [Fact]
    public async Task Reading_state_and_geometry_does_not_wake_the_device_but_interaction_does()
    {
        var c = _f.CreateClient();
        var before = _f.Device.WakeReads;
        await c.GetStringAsync("/api/state");
        await c.GetStringAsync("/api/geometry");
        Assert.Equal(before, _f.Device.WakeReads);
        Assert.Equal(HttpStatusCode.NoContent, (await c.PostAsync("/api/wake", null)).StatusCode);
        Assert.Equal(before + 1, _f.Device.WakeReads);
    }

    [Fact]
    public async Task Layout_snapshots_save_upload_view_and_push()
    {
        var c = _f.CreateClient();
        Assert.Equal(HttpStatusCode.OK, (await c.PostAsync("/api/layouts/mine", null)).StatusCode);
        Assert.Equal(HttpStatusCode.BadRequest, (await c.PostAsync("/api/layouts/device", null)).StatusCode);
        Assert.Equal(HttpStatusCode.UnprocessableEntity, (await c.PutAsync("/api/layouts/junk", Plain("nope"))).StatusCode);
        Assert.Equal(HttpStatusCode.OK, (await c.PutAsync("/api/layouts/uploaded", Plain(_f.Device.Layout))).StatusCode);
        var list = await c.GetFromJsonAsync<JsonElement>("/api/layouts");
        Assert.Equal(2, list.GetProperty("snapshots").GetArrayLength());
        var geo = await c.GetFromJsonAsync<JsonElement>("/api/layouts/mine/geometry");
        Assert.Equal(2, geo.GetProperty("switches").GetArrayLength());
        Assert.Equal(HttpStatusCode.Accepted, (await c.PostAsync("/api/layouts/mine/push", null)).StatusCode);
        Assert.Equal(_f.Device.Layout, _f.Device.PutLayout);
        Assert.Equal(HttpStatusCode.OK, (await c.DeleteAsync("/api/layouts/mine")).StatusCode);
    }

    [Fact]
    public async Task Runs_sync_download_replay_and_delete()
    {
        var c = _f.CreateClient();
        _f.Device.Files["run_033.csv"] = File.ReadAllBytes(Repo.Data("run_033.csv"));
        Assert.Equal(HttpStatusCode.OK, (await c.PostAsync("/api/sync", null)).StatusCode);
        var runs = await c.GetFromJsonAsync<JsonElement>("/api/runs");
        Assert.Equal("run_033.csv", runs[0].GetProperty("name").GetString());
        Assert.Equal(_f.Device.Files["run_033.csv"].Length, (await c.GetByteArrayAsync("/api/runs/run_033.csv")).Length);
        Assert.Equal(HttpStatusCode.NotFound, (await c.GetAsync("/api/runs/..%2Fsecret")).StatusCode);

        var job = await (await c.PostAsync("/api/replay/run_033.csv?layout=run", null)).Content.ReadFromJsonAsync<JsonElement>();
        var key = job.GetProperty("key").GetString();
        HttpResponseMessage res = default!;
        for (var i = 0; i < 200; i++)
        {
            res = await c.GetAsync("/api/replay/" + key);
            if (res.StatusCode != HttpStatusCode.Accepted) break;
            await Task.Delay(100);
        }
        Assert.Equal(HttpStatusCode.OK, res.StatusCode);
        var r = await res.Content.ReadFromJsonAsync<JsonElement>();
        Assert.True(r.GetProperty("states").GetArrayLength() > 100);

        Assert.Equal(HttpStatusCode.OK, (await c.DeleteAsync("/api/runs/run_033.csv")).StatusCode);
        Assert.Equal(HttpStatusCode.NotFound, (await c.PostAsync("/api/replay/run_033.csv", null)).StatusCode);
    }

    [Fact]
    public async Task The_page_is_served()
    {
        var html = await _f.CreateClient().GetStringAsync("/");
        Assert.Contains("EspLego trains", html);
    }
}
