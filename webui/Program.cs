using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using EspLego.WebUi;

var builder = WebApplication.CreateBuilder(args);

builder.Services.Configure<DeviceOptions>(builder.Configuration.GetSection("Device"));
builder.Services.ConfigureHttpJsonOptions(o => o.SerializerOptions.Converters.Add(new JsonStringEnumConverter()));
builder.Services.AddHttpClient<IDevice, DeviceClient>((sp, c) =>
{
    var o = sp.GetRequiredService<Microsoft.Extensions.Options.IOptions<DeviceOptions>>().Value;
    c.BaseAddress = new Uri(o.BaseUrl);
    c.Timeout = TimeSpan.FromSeconds(10);  // a download of a long run takes a while
});

var dataDir = builder.Configuration["Data:Dir"] ?? "data";
builder.Services.AddSingleton(new RunStore(dataDir));
builder.Services.AddSingleton(new LayoutStore(dataDir));
builder.Services.AddSingleton<LiveHub>();
builder.Services.AddSingleton(sp => new ReplayService(sp.GetRequiredService<RunStore>(), sp.GetRequiredService<LayoutStore>(), dataDir));
builder.Services.AddHostedService(sp => sp.GetRequiredService<ReplayService>());
builder.Services.AddHostedService<LivePoller>();
if (builder.Configuration.GetValue("Sync:Enabled", true)) builder.Services.AddHostedService<RecordingSyncService>();

var app = builder.Build();
app.UseDefaultFiles();
// the page changes with every image: browsers check each file again (a cheap 304 when it
// did not change) instead of keeping an old app.js beside a new index.html
app.UseStaticFiles(new StaticFileOptions
{
    OnPrepareResponse = ctx => ctx.Context.Response.Headers.CacheControl = "no-cache",
});
app.MapEspLegoApi();
app.Run();

public partial class Program;
