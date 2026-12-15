using System.Threading.Channels;

namespace EspLego.WebUi;

/// <summary>Fan-out of the device's state to the connected browsers (Server-Sent Events). The poller
/// reads the device at 4 Hz only while somebody listens, so an idle UI does not keep the CoreS3
/// from going to sleep.</summary>
public sealed class LiveHub
{
    public const string Offline = "{\"offline\":true}";

    private readonly object _gate = new();
    private readonly List<Channel<string>> _subs = [];
    private TaskCompletionSource _someone = NewSignal();
    private string? _latest;

    private static TaskCompletionSource NewSignal() => new(TaskCreationOptions.RunContinuationsAsynchronously);

    public int Count { get { lock (_gate) return _subs.Count; } }

    /// <summary>The newest state seen (null before the first, or while nobody listens for long).</summary>
    public string? Latest { get { lock (_gate) return _latest; } }

    public sealed class Subscription(LiveHub hub, Channel<string> ch) : IDisposable
    {
        public ChannelReader<string> Reader => ch.Reader;
        public void Dispose() => hub.Remove(ch);
    }

    public Subscription Subscribe()
    {
        // only the newest matters: a slow browser skips states instead of queueing them
        var ch = Channel.CreateBounded<string>(new BoundedChannelOptions(1) { FullMode = BoundedChannelFullMode.DropOldest });
        lock (_gate)
        {
            _subs.Add(ch);
            if (_latest != null) ch.Writer.TryWrite(_latest);
            _someone.TrySetResult();
        }
        return new Subscription(this, ch);
    }

    private void Remove(Channel<string> ch)
    {
        lock (_gate)
        {
            _subs.Remove(ch);
            if (_subs.Count == 0)
            {
                _latest = null;
                _someone = NewSignal();
            }
        }
    }

    public void Publish(string json)
    {
        lock (_gate)
        {
            _latest = json;
            foreach (var s in _subs) s.Writer.TryWrite(json);
        }
    }

    /// <summary>Completes when at least one browser listens.</summary>
    public Task WaitForSubscriberAsync(CancellationToken ct)
    {
        lock (_gate) return _someone.Task.WaitAsync(ct);
    }
}

public sealed class LivePoller(IDevice device, LiveHub hub) : BackgroundService
{
    public static readonly TimeSpan Interval = TimeSpan.FromMilliseconds(250);
    public static readonly TimeSpan OfflineRetry = TimeSpan.FromSeconds(2);

    protected override async Task ExecuteAsync(CancellationToken stop)
    {
        while (!stop.IsCancellationRequested)
        {
            await hub.WaitForSubscriberAsync(stop);
            while (hub.Count > 0 && !stop.IsCancellationRequested)
            {
                var s = await device.GetStateAsync(stop, wake: false);  // watching is not using
                hub.Publish(s ?? LiveHub.Offline);
                await Task.Delay(s == null ? OfflineRetry : Interval, stop);
            }
        }
    }
}
