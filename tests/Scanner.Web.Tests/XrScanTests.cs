using System.Globalization;
using System.Net;
using System.Net.Http.Json;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text.Json;
using Microsoft.AspNetCore.Mvc.Testing;
using Scanner.Capture;
using Scanner.Core.Synthetic;
using Xunit.Abstractions;

namespace Scanner.Web.Tests;

/// <summary>A walk around a still box on a table, as WebXR would send it. Synthetic pictures.</summary>
public class XrScanTests(WebApplicationFactory<Program> factory, ITestOutputHelper output) : IClassFixture<WebApplicationFactory<Program>>
{
    private static readonly CameraIntrinsics Camera = new(540, 960, 760, 760, 269.5f, 479.5f);

    // The world's origin is where the session started, not the table: the piece stands 0.4 m below it.
    private static readonly Vector3 Floor = new(0.1f, -0.4f, -0.5f);
    private static readonly Vector3 Low = Floor + new Vector3(-0.030f, 0, -0.020f), High = Floor + new Vector3(0.030f, 0.050f, 0.020f);

    [Theory]
    [InlineData(false, true)]
    [InlineData(true, false)] // the browser's texture upside down, and no depth
    public async Task A_walk_around_the_piece_gives_a_mesh_of_the_right_size(bool upsideDown, bool depth)
    {
        var (client, session) = await Create();
        var random = new Random(1);
        float Noise(float size) => (float)(random.NextDouble() * 2 - 1) * size;
        JsonElement reply = default;
        for (int turn = 0; turn < 360; turn += 12)
        {
            float azimuth = turn * MathF.PI / 180, elevation = (35 + 10 * MathF.Sin(3 * azimuth)) * MathF.PI / 180;
            var eye = Floor + new Vector3(0, 0.02f, 0) + 0.38f * new Vector3(MathF.Cos(elevation) * MathF.Cos(azimuth),
                MathF.Sin(elevation), MathF.Cos(elevation) * MathF.Sin(azimuth));
            var aim = Floor + new Vector3(Noise(0.01f), 0.02f, Noise(0.01f));
            var pixels = Render(CameraPoses.LookAt(eye, aim));
            if (upsideDown) pixels = Flip(pixels);
            // The browser's pose is a few millimetres off the true one.
            var told = CameraPoses.LookAt(eye + new Vector3(Noise(0.002f), Noise(0.002f), Noise(0.002f)), aim);
            reply = await Send(client, $"{session}/xr/photos?width=540&height=960&fx=760&fy=760&cx=269.5&cy=479.5&pose={Gl(told)}", pixels);
            if (depth) await Send(client, $"{session}/xr/points", Points(random));
        }
        Assert.Equal(30, reply.GetProperty("views").GetInt32());
        Assert.InRange(reply.GetProperty("coveredDegrees").GetSingle(), 340, 360);

        var response = await client.PostAsync($"{session}/reconstruct", null);
        string text = await response.Content.ReadAsStringAsync();
        output.WriteLine($"REPORT {text}");
        Assert.True(response.IsSuccessStatusCode, text);
        var report = JsonDocument.Parse(text).RootElement;
        Assert.InRange(report.GetProperty("widthMm").GetSingle(), 54, 66);
        Assert.InRange(report.GetProperty("depthMm").GetSingle(), 34, 46);
        Assert.InRange(report.GetProperty("heightMm").GetSingle(), 44, 56);
        Assert.StartsWith("v ", await client.GetStringAsync($"{session}/mesh.obj"));
    }

    [Fact]
    public async Task Refuses_what_is_not_a_camera()
    {
        var (client, session) = await Create();
        var image = new ByteArrayContent(new byte[320 * 320]);
        foreach (string camera in (string[])["fx=300&fy=300&cx=160&cy=160&pose=1,2,3", "fx=NaN&fy=300&cx=160&cy=160&pose=" + Gl(Matrix4x4.Identity)])
            Assert.Equal(HttpStatusCode.BadRequest,
                (await client.PostAsync($"{session}/xr/photos?width=320&height=320&{camera}", image)).StatusCode);
        Assert.Equal(HttpStatusCode.BadRequest, (await client.PostAsync($"{session}/xr/points", new ByteArrayContent(new byte[13]))).StatusCode);
    }

    private async Task<(HttpClient Client, string Session)> Create()
    {
        var client = factory.CreateClient();
        var reply = await (await client.PostAsync("/api/sessions", null)).Content.ReadFromJsonAsync<JsonElement>();
        client.DefaultRequestHeaders.Add("X-Session-Key", reply.GetProperty("key").GetString());
        return (client, $"/api/sessions/{reply.GetProperty("id").GetString()}");
    }

    private static async Task<JsonElement> Send(HttpClient client, string url, byte[] body)
    {
        var response = await client.PostAsync(url, new ByteArrayContent(body));
        Assert.True(response.IsSuccessStatusCode, await response.Content.ReadAsStringAsync());
        return await response.Content.ReadFromJsonAsync<JsonElement>();
    }

    /// <summary>WebXR's view transform: OpenGL camera axes, 16 numbers by column.</summary>
    private static string Gl(Matrix4x4 m) => string.Join(',', new[]
    {
        m.M11, m.M12, m.M13, 0, -m.M21, -m.M22, -m.M23, 0, -m.M31, -m.M32, -m.M33, 0, m.M41, m.M42, m.M43, 1,
    }.Select(v => v.ToString("R", CultureInfo.InvariantCulture)));

    private static byte[] Flip(byte[] pixels) => pixels.Chunk(Camera.Width).Reverse().SelectMany(row => row).ToArray();

    /// <summary>Depth points of the table and the box's top, a centimetre rough as ARCore's are.</summary>
    private static byte[] Points(Random random)
    {
        var points = new Vector3[600];
        for (int i = 0; i < points.Length; i++)
        {
            float x = (float)random.NextDouble() * 0.4f - 0.2f, z = (float)random.NextDouble() * 0.4f - 0.2f;
            bool box = MathF.Abs(x) < 0.03f && MathF.Abs(z) < 0.02f;
            points[i] = Floor + new Vector3(x, (box ? 0.05f : 0) + ((float)random.NextDouble() - 0.5f) * 0.01f, z);
        }
        return MemoryMarshal.AsBytes(points.AsSpan()).ToArray();
    }

    private static byte[] Render(Matrix4x4 pose)
    {
        var k = Camera;
        var eye = pose.Translation;
        var pixels = new byte[k.Width * k.Height];
        Parallel.For(0, k.Height, v =>
        {
            for (int u = 0; u < k.Width; u++)
            {
                var direction = Vector3.Normalize(Vector3.TransformNormal(new Vector3((u - k.Cx) / k.Fx, (v - k.Cy) / k.Fy, 1), pose));
                Vector3 a = (Low - eye) / direction, b = (High - eye) / direction;
                Vector3 near = Vector3.Min(a, b), far = Vector3.Max(a, b);
                float enter = MathF.Max(near.X, MathF.Max(near.Y, near.Z)), leave = MathF.Min(far.X, MathF.Min(far.Y, far.Z));
                float t = enter > 0 && enter <= leave ? enter : (Floor.Y - eye.Y) / direction.Y;
                pixels[v * k.Width + u] = t > 0
                    ? (byte)Math.Clamp(SyntheticPhotoRenderer.SolidNoise(eye + t * direction), 0, 255) : (byte)0;
            }
        });
        return pixels;
    }
}
