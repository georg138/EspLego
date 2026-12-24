using System.Text;
using EspLego.WebUi;

namespace EspLego.WebUi;

public static class Api
{
    private const int MaxBody = 70 * 1024;
    private const int MaxPhotoFile = 12 * 1024 * 1024;

    private static async Task<string> BodyAsync(HttpRequest req)
    {
        using var r = new StreamReader(req.Body, Encoding.UTF8);
        var buf = new char[MaxBody + 1];
        var n = await r.ReadBlockAsync(buf, 0, buf.Length);
        if (n > MaxBody) throw new BadHttpRequestException("body too large", 413);
        return new string(buf, 0, n);
    }

    private static IResult Text(int status, string body) => Results.Text(body, "text/plain", Encoding.UTF8, status);

    private static IResult Offline() => Results.Json(new { offline = true }, statusCode: 503);

    public static void MapEspLegoApi(this IEndpointRouteBuilder app)
    {
        // ---- live view: the device's state, pushed as Server-Sent Events ----
        app.MapGet("/live", async (HttpContext ctx, LiveHub hub, CancellationToken ct) =>
        {
            ctx.Response.Headers.ContentType = "text/event-stream";
            ctx.Response.Headers.CacheControl = "no-store";
            ctx.Response.Headers["X-Accel-Buffering"] = "no";  // proxies: do not buffer
            using var sub = hub.Subscribe();
            await ctx.Response.WriteAsync("retry: 2000\n\n", ct);
            try
            {
                while (!ct.IsCancellationRequested)
                {
                    using var tick = CancellationTokenSource.CreateLinkedTokenSource(ct);
                    tick.CancelAfter(TimeSpan.FromSeconds(15));
                    try
                    {
                        var json = await sub.Reader.ReadAsync(tick.Token);
                        await ctx.Response.WriteAsync($"data: {json}\n\n", ct);
                    }
                    catch (OperationCanceledException) when (!ct.IsCancellationRequested)
                    {
                        await ctx.Response.WriteAsync(": keepalive\n\n", ct);  // keeps proxies from closing it
                    }
                    await ctx.Response.Body.FlushAsync(ct);
                }
            }
            catch (OperationCanceledException) { }
        });

        // ---- proxy to the device (the browser never talks to it) ----
        app.MapGet("/api/state", async (LiveHub hub, IDevice dev, CancellationToken ct) =>
        {
            var s = hub.Latest ?? await dev.GetStateAsync(ct, wake: false);
            return s == null || s == LiveHub.Offline ? Offline() : Results.Text(s, "application/json");
        });
        app.MapGet("/api/geometry", async (IDevice dev, CancellationToken ct) =>
        {
            var g = await dev.GetGeometryAsync(ct, wake: false);
            return g == null ? Offline() : Results.Text(g, "application/json");
        });
        // The user did something in the page (throttled by the frontend): keep the CoreS3 awake.
        app.MapPost("/api/wake", async (IDevice dev, CancellationToken ct) =>
            await dev.GetStateAsync(ct, wake: true) == null ? Offline() : Results.NoContent());
        app.MapPost("/api/cmd", async (HttpRequest req, IDevice dev, CancellationToken ct) =>
        {
            var line = (await BodyAsync(req)).Trim();
            if (line.Length == 0 || line.Contains('\n')) return Text(400, "one command per request");
            var r = await dev.CommandAsync(line, ct);
            return Text(r.Status, r.Body);
        });

        // ---- recordings ----
        app.MapGet("/api/runs", (RunStore runs) => runs.List());
        app.MapPost("/api/sync", async (IDevice dev, RunStore runs, CancellationToken ct) =>
        {
            if (await dev.ListAsync(ct) == null) return Offline();
            return Results.Json(new { downloaded = await RecordingSync.SyncOnceAsync(dev, runs, ct) });
        });
        app.MapGet("/api/runs/{name}", (string name, RunStore runs) =>
            runs.Exists(name) ? Results.File(runs.PathOf(name), "text/csv", name) : Results.NotFound());
        app.MapDelete("/api/runs/{name}", async (string name, bool? device, RunStore runs, IDevice dev, CancellationToken ct) =>
        {
            if (!RunStore.IsRunName(name)) return Results.BadRequest();
            var onDevice = device == true && await dev.DeleteAsync(name, ct);
            var local = runs.Delete(name);
            return local || onDevice ? Results.Ok(new { local, device = onDevice }) : Results.NotFound();
        });

        // ---- replay ----
        app.MapPost("/api/replay/{run}", (string run, string? layout, ReplayService replay) =>
        {
            try { return Results.Json(replay.Enqueue(run, layout ?? "run")); }
            catch (FileNotFoundException) { return Results.NotFound(); }
            catch (Exception e) when (e is KeyNotFoundException or ArgumentException) { return Results.BadRequest(e.Message); }
        });
        app.MapGet("/api/replay/{key}", (string key, ReplayService replay) =>
        {
            if (key.Contains('/') || key.Contains("..")) return Results.BadRequest();
            var job = replay.Find(key);
            if (job == null) return Results.NotFound();
            return job.Status == ReplayStatus.Done
                ? Results.File(replay.CachePath(key), "application/json")
                : Results.Json(job, statusCode: job.Status == ReplayStatus.Failed ? 500 : 202);
        });

        // ---- a map from a photo: the browser sends the photo shrunk to at most 1600 px as raw
        // RGBA, with the user's corrections; nothing is stored ----
        app.MapPost("/api/photo/map", async (HttpRequest req, CancellationToken ct) =>
        {
            if (!req.HasFormContentType) return Results.BadRequest("a multipart form expected");
            var form = await req.ReadFormAsync(ct);
            var hints = form["hints"].ToString();
            if (hints.Length > MaxBody) return Results.BadRequest("hints too long");
            // the photo's file (JPEG from the page: a tenth of the raw pixels, so a slow line
            // uploads it before the proxy gives up), decoded and checked in the native library
            var image = form.Files["image"];
            if (image != null)
            {
                if (image.Length > MaxPhotoFile) return Results.BadRequest("photo file too large");
                var bytes = new byte[image.Length];
                await using (var s = image.OpenReadStream()) await s.ReadExactlyAsync(bytes, ct);
                return Results.Text(await Task.Run(() => EspLego.Native.PhotoReader.MapFile(bytes, hints), ct),
                                    "application/json", Encoding.UTF8);
            }
            if (!int.TryParse(form["w"], out var w) || !int.TryParse(form["h"], out var h) ||
                w < 64 || h < 64 || w > 1600 || h > 1600)
                return Results.BadRequest("w and h: 64..1600");
            var file = form.Files["rgba"];
            if (file == null || file.Length != (long)w * h * 4) return Results.BadRequest("rgba: w x h x 4 bytes");
            var buf = new byte[file.Length];
            await using (var s = file.OpenReadStream()) await s.ReadExactlyAsync(buf, ct);
            var json = await Task.Run(() => EspLego.Native.PhotoReader.Map(buf, w, h, hints), ct);
            return Results.Text(json, "application/json", Encoding.UTF8);
        });

        // ---- layouts: the device's map and saved snapshots ----
        app.MapGet("/api/layouts", async (LayoutStore layouts, IDevice dev, CancellationToken ct) =>
            Results.Json(new { device = await dev.GetLayoutAsync(ct) != null, snapshots = layouts.List() }));
        app.MapGet("/api/layouts/device", async (IDevice dev, CancellationToken ct) =>
        {
            var t = await dev.GetLayoutAsync(ct);
            return t == null ? Offline() : Results.Text(t, "text/plain", Encoding.UTF8);
        });
        app.MapGet("/api/layouts/device/geometry", async (IDevice dev, CancellationToken ct) =>
        {
            var t = await dev.GetLayoutAsync(ct);
            if (t == null) return Offline();
            var g = LayoutStore.Geometry(t);
            return g == null ? Results.UnprocessableEntity() : Results.Text(g, "application/json");
        });
        app.MapGet("/api/layouts/{name}", (string name, LayoutStore layouts) =>
            layouts.Read(name) is { } t ? Results.File(Encoding.UTF8.GetBytes(t), "text/plain", name + ".txt") : Results.NotFound());
        app.MapGet("/api/layouts/{name}/geometry", (string name, LayoutStore layouts) =>
            layouts.Read(name) is { } t && LayoutStore.Geometry(t) is { } g ? Results.Text(g, "application/json") : Results.NotFound());
        // snapshot the device's map ...
        app.MapPost("/api/layouts/{name}", async (string name, LayoutStore layouts, IDevice dev, CancellationToken ct) =>
        {
            if (!LayoutStore.IsValidName(name) || name == "device") return Results.BadRequest("bad name");
            var t = await dev.GetLayoutAsync(ct);
            if (t == null) return Offline();
            return layouts.Save(name, t) ? Results.Ok() : Results.UnprocessableEntity("the device's layout cannot be read");
        });
        // ... or upload a map
        app.MapPut("/api/layouts/{name}", async (string name, HttpRequest req, LayoutStore layouts) =>
        {
            if (!LayoutStore.IsValidName(name) || name == "device") return Results.BadRequest("bad name");
            return layouts.Save(name, await BodyAsync(req)) ? Results.Ok() : Results.UnprocessableEntity("not a layout");
        });
        app.MapDelete("/api/layouts/{name}", (string name, LayoutStore layouts) => layouts.Delete(name) ? Results.Ok() : Results.NotFound());
        app.MapPost("/api/layouts/{name}/push", async (string name, LayoutStore layouts, IDevice dev, CancellationToken ct) =>
        {
            if (layouts.Read(name) is not { } t) return Results.NotFound();
            var r = await dev.PutLayoutAsync(t, ct);
            return Text(r.Status, r.Body);
        });
    }
}
