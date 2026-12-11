namespace EspLego.WebUi.Tests;

/// <summary>Paths into the repository (found from the test's working directory).</summary>
internal static class Repo
{
    public static readonly string Root = Find();

    public static string Data(string name) => Path.Combine(Root, "train-tracker", "test", "data", name);
    public static string Golden(string name) => Path.Combine(Root, "webui", "tests", "golden", name);

    private static string Find()
    {
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
            if (Directory.Exists(Path.Combine(d.FullName, "train-tracker", "lib", "tracking"))) return d.FullName;
        throw new DirectoryNotFoundException("repo root not found above " + AppContext.BaseDirectory);
    }
}
