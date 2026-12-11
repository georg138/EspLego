using System.Text.RegularExpressions;
using EspLego.Native;

namespace EspLego.WebUi;

public sealed record LayoutInfo(string Name, long Size, DateTimeOffset Saved);

/// <summary>Saved map snapshots (/data/layouts/NAME.txt): the text the device keeps in /layout.txt.
/// They can be pushed back to the device and used to start a replay.</summary>
public sealed partial class LayoutStore
{
    public const int MaxBytes = 64 * 1024;  // the device refuses more

    private readonly string _dir;

    public LayoutStore(string dataDir)
    {
        _dir = Path.Combine(dataDir, "layouts");
        Directory.CreateDirectory(_dir);
    }

    [GeneratedRegex(@"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")]
    private static partial Regex NameRe();

    public static bool IsValidName(string name) => NameRe().IsMatch(name) && !name.Contains("..");

    private string PathOf(string name) => IsValidName(name) ? Path.Combine(_dir, name + ".txt") : throw new ArgumentException("bad layout name", nameof(name));

    public IReadOnlyList<LayoutInfo> List() =>
        Directory.EnumerateFiles(_dir, "*.txt").Select(p => new FileInfo(p))
            .Where(f => IsValidName(Path.GetFileNameWithoutExtension(f.Name)))
            .OrderByDescending(f => f.LastWriteTimeUtc)
            .Select(f => new LayoutInfo(Path.GetFileNameWithoutExtension(f.Name), f.Length, f.LastWriteTimeUtc)).ToList();

    public string? Read(string name) => IsValidName(name) && File.Exists(PathOf(name)) ? File.ReadAllText(PathOf(name)) : null;

    /// <summary>Keeps only text the tracking library can read, so a push never sends garbage to the device.</summary>
    public bool Save(string name, string text)
    {
        if (!IsValidName(name) || text.Length == 0 || text.Length > MaxBytes || !Readable(text)) return false;
        var tmp = PathOf(name) + ".part";
        File.WriteAllText(tmp, text);
        File.Move(tmp, PathOf(name), overwrite: true);
        return true;
    }

    public bool Delete(string name)
    {
        if (!IsValidName(name) || !File.Exists(PathOf(name))) return false;
        File.Delete(PathOf(name));
        return true;
    }

    public static bool Readable(string text)
    {
        using var p = new TrackingPipeline();
        return p.LoadLayout(text);
    }

    /// <summary>The geometry JSON (as the device's /api/geometry) of a layout text.</summary>
    public static string? Geometry(string text)
    {
        using var p = new TrackingPipeline();
        return p.LoadLayout(text) ? p.GeometryJson() : null;
    }
}
