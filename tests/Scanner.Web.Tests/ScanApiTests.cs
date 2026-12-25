using System.Net;
using System.Net.Http.Json;
using System.Numerics;
using System.Text.Json;
using Microsoft.AspNetCore.Mvc.Testing;
using Scanner.Capture;
using Scanner.Core.Synthetic;
using Scanner.Core.Turntable;
using Xunit.Abstractions;

namespace Scanner.Web.Tests;

/// <summary>The whole photo path on synthetic pictures: calibrate, turn, reconstruct, measure.</summary>
public class ScanApiTests(WebApplicationFactory<Program> factory, ITestOutputHelper output) : IClassFixture<WebApplicationFactory<Program>>
{
    private static readonly CameraIntrinsics Camera = new(960, 720, 790, 790, 488, 352);

    // The piece: a textured box, 60 x 40 mm on the mat and 50 mm tall.
    private static readonly Vector3 Low = new(-0.030f, 0, -0.020f), High = new(0.030f, 0.050f, 0.020f);

    [Fact]
    public async Task A_full_turn_gives_a_mesh_of_the_right_size()
    {
        var client = factory.CreateClient();
        var session = await Create(client);

        foreach (var (turn, elevation, distance) in new[]
                 {
                     (0f, 30f, 0.34f), (40f, 55f, 0.36f), (95f, 40f, 0.32f), (150f, 65f, 0.40f),
                     (210f, 35f, 0.33f), (260f, 50f, 0.38f), (320f, 70f, 0.35f),
                 })
        {
            var reply = await Send(client, $"{session}/calibration?width=960&height=720", Render(turn, elevation, distance));
            Assert.True(reply.GetProperty("kept").GetBoolean(), reply.ToString());
        }
        var calibration = await Post(client, $"{session}/calibration/solve");
        Assert.True(calibration.GetProperty("ok").GetBoolean(), calibration.ToString());
        Assert.InRange(calibration.GetProperty("focal").GetSingle(), 780, 800);

        for (int turn = 0; turn < 360; turn += 10)
        {
            var reply = await Send(client, $"{session}/photos?width=960&height=720&timestampMs={turn}&orientation=0",
                Render(turn, 38, 0.32f));
            Assert.True(reply.GetProperty("kept").GetBoolean(), reply.ToString());
        }

        var report = await Post(client, $"{session}/reconstruct");
        Assert.Equal(36, report.GetProperty("views").GetInt32());
        // Within two 3 mm voxels; the untrimmed size also counts the fringe on the top edge, so it is only reported.
        Assert.InRange(report.GetProperty("widthMm").GetSingle(), 54, 66);
        Assert.InRange(report.GetProperty("depthMm").GetSingle(), 34, 46);
        Assert.InRange(report.GetProperty("heightMm").GetSingle(), 44, 56);
        output.WriteLine($"REPORT {report}");
        Assert.StartsWith("v ", await client.GetStringAsync($"{session}/mesh.obj"));
    }

    [Fact]
    public async Task A_session_opens_only_with_its_key_and_photos_wait_for_calibration()
    {
        var client = factory.CreateClient();
        var session = await Create(client);

        var early = await client.PostAsync($"{session}/photos?width=320&height=320&timestampMs=0&orientation=0",
            new ByteArrayContent(new byte[320 * 320]));
        Assert.Equal(HttpStatusCode.Conflict, early.StatusCode);
        var wrong = await client.PostAsync($"{session}/calibration?width=320&height=320", new ByteArrayContent(new byte[10]));
        Assert.Equal(HttpStatusCode.BadRequest, wrong.StatusCode);
        var stranger = await factory.CreateClient().DeleteAsync(session);
        Assert.Equal(HttpStatusCode.NotFound, stranger.StatusCode);
        Assert.Equal(HttpStatusCode.NoContent, (await client.DeleteAsync(session)).StatusCode);
    }

    [Fact]
    public void A_turn_by_hand_is_complete_without_a_photo_in_every_sector()
    {
        var turn = Enumerable.Range(0, 67).Select(i => i * 5.35f).ToList(); // 0° to 353°
        Assert.Equal(360, ScanApi.Covered(turn), 0.1f);
        Assert.InRange(ScanApi.Covered(turn.Where(a => a is < 100 or > 140)), 320, 335);
        Assert.Equal(10, ScanApi.Covered([42f]));
        Assert.Equal(0, ScanApi.Covered([]));
    }

    [Theory]
    [InlineData("/mat/176.svg", "width=\"200mm\"")]
    [InlineData("/mat/210.svg", "width=\"240mm\"")]
    public async Task Serves_both_printed_mats(string url, string size) =>
        Assert.Contains(size, await factory.CreateClient().GetStringAsync(url));

    [Fact]
    public async Task Serves_the_installable_app()
    {
        var client = factory.CreateClient();
        string page = await client.GetStringAsync("/scan"); // any page falls back to the app
        Assert.Contains("_framework/blazor.webassembly.js", page);
        foreach (string file in (string[])["_framework/blazor.webassembly.js", "manifest.webmanifest", "js/camera.js", "icon-512.png"])
            Assert.Equal(HttpStatusCode.OK, (await client.GetAsync(file)).StatusCode);
    }

    private static async Task<string> Create(HttpClient client)
    {
        var reply = await Post(client, "/api/sessions?ringDiameterMm=210");
        client.DefaultRequestHeaders.Add("X-Session-Key", reply.GetProperty("key").GetString());
        return $"/api/sessions/{reply.GetProperty("id").GetString()}";
    }

    private static async Task<JsonElement> Post(HttpClient client, string url)
    {
        var response = await client.PostAsync(url, null);
        Assert.True(response.IsSuccessStatusCode, await response.Content.ReadAsStringAsync());
        return await response.Content.ReadFromJsonAsync<JsonElement>();
    }

    private static async Task<JsonElement> Send(HttpClient client, string url, byte[] pixels)
    {
        var response = await client.PostAsync(url, new ByteArrayContent(pixels));
        Assert.True(response.IsSuccessStatusCode, await response.Content.ReadAsStringAsync());
        return await response.Content.ReadFromJsonAsync<JsonElement>();
    }

    /// <summary>The mat and the box from a camera looking at them; turning the mat is the camera going the other way.</summary>
    private static byte[] Render(float turnDegrees, float elevationDegrees, float distance)
    {
        float azimuth = -turnDegrees * MathF.PI / 180, elevation = elevationDegrees * MathF.PI / 180;
        var eye = distance * new Vector3(MathF.Cos(elevation) * MathF.Cos(azimuth), MathF.Sin(elevation),
            MathF.Cos(elevation) * MathF.Sin(azimuth));
        var pose = CameraPoses.LookAt(eye, new Vector3(0, 0.02f, 0));
        var k = Camera;
        var pixels = new byte[k.Width * k.Height];
        Parallel.For(0, k.Height, v =>
        {
            for (int u = 0; u < k.Width; u++)
            {
                var ray = new Vector3((u - k.Cx) / k.Fx, (v - k.Cy) / k.Fy, 1);
                pixels[v * k.Width + u] = Shade(eye, Vector3.Normalize(Vector3.TransformNormal(ray, pose)));
            }
        });
        return pixels;
    }

    private static byte Shade(Vector3 eye, Vector3 direction)
    {
        var a = (Low - eye) / direction;
        var b = (High - eye) / direction;
        Vector3 near = Vector3.Min(a, b), far = Vector3.Max(a, b);
        float enter = MathF.Max(near.X, MathF.Max(near.Y, near.Z)), leave = MathF.Min(far.X, MathF.Min(far.Y, far.Z));
        if (enter > 0 && enter <= leave)
            return (byte)Math.Clamp(SyntheticPhotoRenderer.SolidNoise(eye + enter * direction), 0, 255);
        if (direction.Y >= 0) return 140;
        var p = eye - eye.Y / direction.Y * direction;
        if (p.X * p.X + p.Z * p.Z > TurntableMat.PlatterRadius * TurntableMat.PlatterRadius) return 140;
        for (int i = 0; i < TurntableMat.DotCount; i++)
        {
            float d = Vector3.Distance(p, TurntableMat.DotPosition(i));
            if (d > TurntableMat.DotRadius) continue;
            return (byte)(TurntableMat.Code[i] && d < TurntableMat.HoleRadius ? 235 : 25);
        }
        return 235;
    }
}
