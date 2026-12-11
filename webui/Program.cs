var app = WebApplication.CreateBuilder(args).Build();
app.MapGet("/", () => "esplego-webui");
app.Run();
