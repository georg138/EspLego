using System.Net;
using System.Net.Http.Headers;
using System.Text;

namespace EspLego.WebUi;

public sealed class DeviceOptions
{
    /// <summary>The CoreS3's address (Device__BaseUrl). A DHCP reservation, since mDNS does not
    /// resolve inside the container.</summary>
    public string BaseUrl { get; set; } = "http://192.168.0.105";
    /// <summary>The API_TOKEN of the firmware's secrets.h (Device__Token); commands need it.</summary>
    public string Token { get; set; } = "";
}

public sealed record DeviceFile(string Name, long Size);

public sealed record DeviceReply(int Status, string Body)
{
    public bool Ok => Status is >= 200 and < 300;
}

/// <summary>The CoreS3 as the web UI sees it. Every read answers null / false when the device does
/// not answer (asleep or off): that is normal, not an error.</summary>
public interface IDevice
{
    Task<string?> GetStateAsync(CancellationToken ct);
    Task<string?> GetGeometryAsync(CancellationToken ct);
    Task<DeviceReply> CommandAsync(string line, CancellationToken ct);
    Task<IReadOnlyList<DeviceFile>?> ListAsync(CancellationToken ct);
    /// <summary>Streams a finished recording into <paramref name="dest"/>; false if the device did not deliver all of it.</summary>
    Task<bool> DownloadAsync(string name, Stream dest, CancellationToken ct);
    Task<string?> GetLayoutAsync(CancellationToken ct);
    Task<DeviceReply> PutLayoutAsync(string text, CancellationToken ct);
    Task<bool> DeleteAsync(string name, CancellationToken ct);
}

/// <summary>Typed HttpClient to the CoreS3. The browser never talks to it directly: no CORS, and
/// the token stays on the server.</summary>
public sealed class DeviceClient(HttpClient http, Microsoft.Extensions.Options.IOptions<DeviceOptions> options) : IDevice
{
    private readonly string _token = options.Value.Token;

    private async Task<string?> GetTextAsync(string path, CancellationToken ct)
    {
        try
        {
            using var r = await http.GetAsync(path, ct);
            return r.IsSuccessStatusCode ? await r.Content.ReadAsStringAsync(ct) : null;
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException or IOException && !ct.IsCancellationRequested)
        {
            return null;
        }
    }

    public Task<string?> GetStateAsync(CancellationToken ct) => GetTextAsync("/api/state", ct);
    public Task<string?> GetGeometryAsync(CancellationToken ct) => GetTextAsync("/api/geometry", ct);
    public Task<string?> GetLayoutAsync(CancellationToken ct) => GetTextAsync("/layout.txt", ct);

    private async Task<DeviceReply> SendAsync(HttpMethod method, string path, string body, CancellationToken ct)
    {
        try
        {
            using var req = new HttpRequestMessage(method, path)
            {
                Content = new StringContent(body, new UTF8Encoding(false), new MediaTypeHeaderValue("text/plain")),
            };
            // WebServer on the CoreS3 puts text/plain bodies into the "plain" argument
            if (_token.Length > 0) req.Headers.Add("X-Token", _token);
            using var r = await http.SendAsync(req, ct);
            return new DeviceReply((int)r.StatusCode, (await r.Content.ReadAsStringAsync(ct)).Trim());
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException && !ct.IsCancellationRequested)
        {
            return new DeviceReply((int)HttpStatusCode.ServiceUnavailable, "device offline (asleep or off)");
        }
    }

    public Task<DeviceReply> CommandAsync(string line, CancellationToken ct) => SendAsync(HttpMethod.Post, "/api/cmd", line, ct);
    public Task<DeviceReply> PutLayoutAsync(string text, CancellationToken ct) => SendAsync(HttpMethod.Put, "/layout.txt", text, ct);

    public async Task<IReadOnlyList<DeviceFile>?> ListAsync(CancellationToken ct)
    {
        var t = await GetTextAsync("/list.txt", ct);
        return t == null ? null : ParseList(t);
    }

    /// <summary>"run_033.csv 12345" per line, as the device's /list.txt.</summary>
    public static List<DeviceFile> ParseList(string text)
    {
        var list = new List<DeviceFile>();
        foreach (var line in text.Split('\n', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            var p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (p.Length == 2 && long.TryParse(p[1], out var size) && RunStore.IsRunName(p[0])) list.Add(new DeviceFile(p[0], size));
        }
        return list;
    }

    public async Task<bool> DownloadAsync(string name, Stream dest, CancellationToken ct)
    {
        try
        {
            using var r = await http.GetAsync("/" + name, HttpCompletionOption.ResponseHeadersRead, ct);
            if (!r.IsSuccessStatusCode) return false;
            var expected = r.Content.Headers.ContentLength;
            await using var s = await r.Content.ReadAsStreamAsync(ct);
            await s.CopyToAsync(dest, ct);
            return expected == null || dest.Length == expected;
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException or IOException && !ct.IsCancellationRequested)
        {
            return false;
        }
    }

    public async Task<bool> DeleteAsync(string name, CancellationToken ct)
    {
        try
        {
            using var r = await http.PostAsync("/delete?f=" + Uri.EscapeDataString(name), null, ct);
            return r.IsSuccessStatusCode;
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException && !ct.IsCancellationRequested)
        {
            return false;
        }
    }
}
