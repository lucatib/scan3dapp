using System.Net;
using System.Net.Http.Json;
using System.Text.Json;

namespace Scanner.Web.Client;

public sealed record ServerSession(string Id, string Key);

/// <summary>A finished mesh's size and quality, as the server reports it.</summary>
public sealed record ScanResult(int Triangles, float WidthMm, float DepthMm, float HeightMm, float FullWidthMm,
    float FullDepthMm, float FullHeightMm, int Views, float MedianRms, float? MaxRms, double Seconds);

/// <summary>Calls to the scan API, with the key of the open session.</summary>
public sealed class ScanServer(HttpClient http)
{
    private sealed record Failure(string? Error);

    private static readonly JsonSerializerOptions Json = new(JsonSerializerDefaults.Web);

    /// <summary>The open session; null too once the server no longer knows it.</summary>
    public ServerSession? Session { get; set; }

    public string Url(string what) => $"api/sessions/{Session!.Id}/{what}";

    /// <exception cref="InvalidOperationException">The server refused: the message is its reason.</exception>
    public async Task<T> Post<T>(string url)
    {
        using var response = await Send(HttpMethod.Post, url);
        if (response.IsSuccessStatusCode) return (await response.Content.ReadFromJsonAsync<T>(Json))!;
        if (response.StatusCode == HttpStatusCode.NotFound) Session = null;
        var failure = await response.Content.ReadFromJsonAsync<Failure>(Json);
        throw new InvalidOperationException(failure?.Error ?? $"Error {(int)response.StatusCode}");
    }

    public async Task Delete()
    {
        if (Session is null) return;
        using var response = await Send(HttpMethod.Delete, $"api/sessions/{Session.Id}");
        Session = null;
    }

    private async Task<HttpResponseMessage> Send(HttpMethod method, string url)
    {
        using var request = new HttpRequestMessage(method, url);
        if (Session is not null) request.Headers.Add("X-Session-Key", Session.Key);
        return await http.SendAsync(request);
    }
}
