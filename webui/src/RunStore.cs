using System.Text.RegularExpressions;

namespace EspLego.WebUi;

public sealed record RunInfo(string Name, long Size, DateTimeOffset Synced, bool HasLayout);

/// <summary>Recordings kept off the device: /data/runs/run_NNN.csv, and beside each the map the
/// device had when it was downloaded (run_NNN.layout.txt), so a replay can start from the map the
/// run was made on.</summary>
public sealed partial class RunStore
{
    private readonly string _dir;

    public RunStore(string dataDir)
    {
        _dir = Path.Combine(dataDir, "runs");
        Directory.CreateDirectory(_dir);
    }

    [GeneratedRegex(@"^run_\d{1,6}\.csv$")]
    private static partial Regex NameRe();

    /// <summary>Only plain "run_NNN.csv": nothing with a path in it ever reaches the disk.</summary>
    public static bool IsRunName(string name) => NameRe().IsMatch(name);

    public string PathOf(string name) => IsRunName(name) ? Path.Combine(_dir, name) : throw new ArgumentException("bad run name", nameof(name));
    public string LayoutPathOf(string name) => Path.ChangeExtension(PathOf(name), ".layout.txt");

    public bool Exists(string name) => IsRunName(name) && File.Exists(PathOf(name));
    public long SizeOf(string name) => new FileInfo(PathOf(name)).Length;

    public IReadOnlyList<RunInfo> List() =>
        Directory.EnumerateFiles(_dir, "run_*.csv")
            .Select(p => new FileInfo(p))
            .Where(f => IsRunName(f.Name))
            .OrderByDescending(f => f.Name, StringComparer.Ordinal)
            .Select(f => new RunInfo(f.Name, f.Length, f.LastWriteTimeUtc, File.Exists(LayoutPathOf(f.Name))))
            .ToList();

    public bool Delete(string name)
    {
        if (!Exists(name)) return false;
        File.Delete(PathOf(name));
        if (File.Exists(LayoutPathOf(name))) File.Delete(LayoutPathOf(name));
        return true;
    }

    /// <summary>Writes through a temp file: a download cut off halfway never looks like a run.</summary>
    public async Task<bool> SaveAsync(string name, Func<Stream, Task<bool>> fill, string? layoutText)
    {
        var path = PathOf(name);
        var tmp = path + ".part";
        try
        {
            await using (var f = File.Create(tmp))
                if (!await fill(f)) return false;
            File.Move(tmp, path, overwrite: true);
            if (layoutText != null) await File.WriteAllTextAsync(LayoutPathOf(name), layoutText);
            return true;
        }
        finally
        {
            if (File.Exists(tmp)) File.Delete(tmp);
        }
    }
}
