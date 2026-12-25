using Scanner.Web;

var builder = WebApplication.CreateBuilder(args);
builder.Services.AddSingleton<SessionStore>();
builder.Services.AddHostedService<SessionSweeper>();
var app = builder.Build();

if (app.Environment.IsDevelopment()) app.UseWebAssemblyDebugging();
app.MapScanApi();
app.MapStaticAssets();
app.MapFallbackToFile("index.html");
app.Run();
