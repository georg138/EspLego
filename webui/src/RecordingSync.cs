namespace EspLego.WebUi;

/// <summary>Copies new recordings off the device. Never deletes on the device: that is an explicit
/// UI action.</summary>
public static class RecordingSync
{
    /// <summary>One pass; returns the names downloaded (empty when the device is off or all is here).</summary>
    public static async Task<IReadOnlyList<string>> SyncOnceAsync(IDevice device, RunStore store, CancellationToken ct)
    {
        var files = await device.ListAsync(ct, wake: false);
        if (files == null) return [];
        var got = new List<string>();
        string? layout = null;
        var layoutAsked = false;
        foreach (var f in files.OrderBy(f => f.Name, StringComparer.Ordinal))
        {
            if (store.Exists(f.Name) && store.SizeOf(f.Name) == f.Size) continue;
            // the map as it is now, at download time (once per pass)
            if (!layoutAsked) { layout = await device.GetLayoutAsync(ct, wake: false); layoutAsked = true; }
            var ok = await store.SaveAsync(f.Name, s => device.DownloadAsync(f.Name, s, ct, wake: false), layout);
            if (!ok) break;  // the device went away or is busy: next pass
            got.Add(f.Name);
        }
        return got;
    }
}

/// <summary>Every minute while the device answers.</summary>
public sealed class RecordingSyncService(IDevice device, RunStore store, ILogger<RecordingSyncService> log) : BackgroundService
{
    private static readonly TimeSpan Every = TimeSpan.FromSeconds(60);

    protected override async Task ExecuteAsync(CancellationToken stop)
    {
        using var timer = new PeriodicTimer(Every);
        do
        {
            try
            {
                var got = await RecordingSync.SyncOnceAsync(device, store, stop);
                if (got.Count > 0) log.LogInformation("synced {Runs}", string.Join(", ", got));
            }
            catch (Exception e) when (!stop.IsCancellationRequested)
            {
                log.LogWarning(e, "recording sync failed");
            }
        } while (await timer.WaitForNextTickAsync(stop));
    }
}
