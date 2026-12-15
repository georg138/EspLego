using EspLego.WebUi;

namespace EspLego.WebUi.Tests;

public sealed class FakeDevice : IDevice
{
    public bool Online = true;
    public Dictionary<string, byte[]> Files = new();
    public string Layout = "";
    public string State = "{\"drive\":{}}";
    public string Geometry = "{\"lines\":[]}";
    public List<string> Commands = new();
    public string? PutLayout;
    public int StateReads;
    public bool FailDownloads;
    public List<string> Deleted = new();

    public int WakeReads;
    public Task<string?> GetStateAsync(CancellationToken ct, bool wake = true) { StateReads++; if (wake) WakeReads++; return Task.FromResult(Online ? State : null); }
    public Task<string?> GetGeometryAsync(CancellationToken ct, bool wake = true) => Task.FromResult(Online ? Geometry : null);
    public Task<string?> GetLayoutAsync(CancellationToken ct, bool wake = true) => Task.FromResult(Online ? Layout : null);

    public Task<DeviceReply> CommandAsync(string line, CancellationToken ct)
    {
        if (!Online) return Task.FromResult(new DeviceReply(503, "offline"));
        Commands.Add(line);
        return Task.FromResult(new DeviceReply(202, "queued"));
    }

    public Task<DeviceReply> PutLayoutAsync(string text, CancellationToken ct)
    {
        PutLayout = text;
        return Task.FromResult(new DeviceReply(202, "queued"));
    }

    public Task<IReadOnlyList<DeviceFile>?> ListAsync(CancellationToken ct, bool wake = true) =>
        Task.FromResult<IReadOnlyList<DeviceFile>?>(Online ? Files.Select(f => new DeviceFile(f.Key, f.Value.Length)).ToList() : null);

    public async Task<bool> DownloadAsync(string name, Stream dest, CancellationToken ct, bool wake = true)
    {
        if (!Online || !Files.TryGetValue(name, out var b)) return false;
        if (FailDownloads) { await dest.WriteAsync(b.AsMemory(0, b.Length / 2), ct); return false; }  // cut off halfway
        await dest.WriteAsync(b, ct);
        return true;
    }

    public Task<bool> DeleteAsync(string name, CancellationToken ct)
    {
        Deleted.Add(name);
        return Task.FromResult(Files.Remove(name));
    }
}

public sealed class TempDir : IDisposable
{
    public string Path { get; } = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "esplego-test-" + Guid.NewGuid().ToString("N")[..8]);
    public TempDir() => Directory.CreateDirectory(Path);
    public void Dispose() { try { Directory.Delete(Path, true); } catch { /* best effort */ } }
}
