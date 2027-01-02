using System.Numerics;
using Scanner.Capture.PointClouds;
using Scanner.Core.Fusion;
using Scanner.Core.Meshing;

namespace Scanner.Core.Tests.Meshing;

public class MeshCleanupTests
{
    [Fact]
    public void Smoothing_takes_noise_off_a_sphere_without_shrinking_it_and_leaves_the_base_alone()
    {
        const float Radius = 0.03f, Voxel = 0.002f;
        var volume = new TsdfVolume(Voxel, 4 * Voxel);
        for (int z = -20; z <= 20; z++)
        for (int y = -20; y <= 20; y++)
        for (int x = -20; x <= 20; x++)
            volume.Set(x, y, z, Math.Clamp((volume.VoxelToWorld(x, y, z).Length() - Radius) / (4 * Voxel), -1, 1), 1);
        var mesh = SurfaceNets.Extract(volume);
        var random = new Random(1);
        for (int i = 0; i < mesh.Positions.Count; i++)
            mesh.Positions[i] *= 1 + 0.03f * (random.NextSingle() * 2 - 1);
        int lowest = Enumerable.Range(0, mesh.Positions.Count).MinBy(i => mesh.Positions[i].Y);
        var base0 = mesh.Positions[lowest];
        float Noise() => MathF.Sqrt(mesh.Positions.Average(p => (p.Length() - Radius) * (p.Length() - Radius)));
        float before = Noise();

        MeshCleanup.Smooth(mesh, 10, new FittedSupportPlane(0, 0, base0.Y));

        Assert.True(Noise() < before / 2, $"{before} -> {Noise()}");
        Assert.InRange(mesh.Positions.Average(p => p.Length()), 0.99f * Radius, 1.01f * Radius);
        Assert.Equal(base0, mesh.Positions[lowest]);
        Assert.All(Enumerable.Range(0, mesh.Positions.Count).Where(i => i != lowest),
            i => Assert.True(Vector3.Dot(mesh.Normals[i], Vector3.Normalize(mesh.Positions[i])) > 0.8f));
    }
}
