using System.Numerics;
using Scanner.Capture.PointClouds;

namespace Scanner.Core.Meshing;

public static class MeshCleanup
{
    /// <summary>
    /// The piece standing on the table: drops the vertices on or below <paramref name="plane"/> (with its margin) and
    /// keeps every sizeable part: parts of at least <paramref name="minVertices"/> vertices and <paramref name="minFraction"/>
    /// of the largest part. Only when none is that large, the part nearest <paramref name="target"/>. Keeping the one part
    /// nearest the target instead made the result flip to a speck of noise that happened to lie closer. Parts that only
    /// touch through a gap of up to <paramref name="linkDistance"/> still count as connected, since a TSDF surface has
    /// small holes where no photo matched.
    /// </summary>
    public static TriangleMesh Piece(TriangleMesh mesh, Vector3 target, FittedSupportPlane? plane, float linkDistance,
        int minVertices = 30, float minFraction = 0.05f)
    {
        int n = mesh.Positions.Count;
        var keep = new bool[n];
        for (int i = 0; i < n; i++)
        {
            var p = mesh.Positions[i];
            keep[i] = plane is not { } table || p.Y > table.HeightAt(p.X, p.Z) + table.Margin;
        }

        // Union-find over kept vertices: joined by shared triangles and by proximity.
        var parent = Enumerable.Range(0, n).ToArray();
        int Find(int i)
        {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        }
        void Union(int a, int b) => parent[Find(a)] = Find(b);

        for (int t = 0; t < mesh.Indices.Count; t += 3)
        {
            int a = mesh.Indices[t], b = mesh.Indices[t + 1], c = mesh.Indices[t + 2];
            if (!keep[a] || !keep[b] || !keep[c]) continue;
            Union(a, b);
            Union(b, c);
        }
        var cells = new Dictionary<(int, int, int), List<int>>();
        for (int i = 0; i < n; i++)
        {
            if (!keep[i]) continue;
            var key = Cell(mesh.Positions[i], linkDistance);
            if (!cells.TryGetValue(key, out var list)) cells[key] = list = [];
            list.Add(i);
        }
        float linkSquared = linkDistance * linkDistance;
        foreach (var ((cx, cy, cz), list) in cells)
        for (int dz = -1; dz <= 1; dz++)
        for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
        {
            if (!cells.TryGetValue((cx + dx, cy + dy, cz + dz), out var other)) continue;
            foreach (int i in list)
            foreach (int j in other)
                if (i < j && Find(i) != Find(j) && Vector3.DistanceSquared(mesh.Positions[i], mesh.Positions[j]) <= linkSquared)
                    Union(i, j);
        }

        int nearest = -1;
        float best = float.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            if (!keep[i]) continue;
            float d = Vector3.DistanceSquared(mesh.Positions[i], target);
            if (d < best) { best = d; nearest = i; }
        }
        var result = new TriangleMesh();
        if (nearest < 0) return result;
        var sizes = new Dictionary<int, int>();
        for (int i = 0; i < n; i++)
            if (keep[i]) sizes[Find(i)] = sizes.GetValueOrDefault(Find(i)) + 1;
        int threshold = Math.Max(minVertices, (int)(minFraction * sizes.Values.Max()));
        var kept = sizes.Where(s => s.Value >= threshold).Select(s => s.Key).ToHashSet();
        if (kept.Count == 0) kept.Add(Find(nearest));
        var map = new int[n];
        for (int i = 0; i < n; i++)
        {
            map[i] = -1;
            if (!keep[i] || !kept.Contains(Find(i))) continue;
            map[i] = result.Positions.Count;
            result.Positions.Add(mesh.Positions[i]);
            result.Normals.Add(mesh.Normals[i]);
        }
        for (int t = 0; t < mesh.Indices.Count; t += 3)
        {
            int a = map[mesh.Indices[t]], b = map[mesh.Indices[t + 1]], c = map[mesh.Indices[t + 2]];
            if (a >= 0 && b >= 0 && c >= 0) result.Indices.AddRange([a, b, c]);
        }
        return result;
    }

    /// <summary>
    /// Moves every vertex within <paramref name="band"/> above the table down onto it. The carved solid ends in a voxel
    /// staircase just above the table, which reads as spikes along the bottom of the walls; flattened, the underside is
    /// a plane on the table and the walls meet it in a clean edge.
    /// </summary>
    public static void FlattenOnto(TriangleMesh mesh, FittedSupportPlane table, float band)
    {
        for (int i = 0; i < mesh.Positions.Count; i++)
        {
            var p = mesh.Positions[i];
            float floor = table.HeightAt(p.X, p.Z);
            if (p.Y - floor > band) continue;
            mesh.Positions[i] = p with { Y = floor };
        }
    }

    /// <summary>
    /// Takes the matching noise off the surface (Taubin): every round moves each vertex towards the average of its
    /// neighbours, then back out slightly further, so that the noise goes and the piece does not shrink. The vertices on
    /// <paramref name="table"/> stay, which keeps the base flat.
    /// </summary>
    public static void Smooth(TriangleMesh mesh, int rounds, FittedSupportPlane? table = null)
    {
        const float In = 0.5f, Out = -0.53f;
        int n = mesh.Positions.Count;
        var neighbours = new HashSet<int>[n];
        for (int i = 0; i < n; i++) neighbours[i] = [];
        for (int t = 0; t < mesh.Indices.Count; t += 3)
        for (int side = 0; side < 3; side++)
        {
            int a = mesh.Indices[t + side], b = mesh.Indices[t + (side + 1) % 3];
            neighbours[a].Add(b);
            neighbours[b].Add(a);
        }
        var current = mesh.Positions.ToArray();
        var fixedVertex = current.Select(p => table is { } s && p.Y - s.HeightAt(p.X, p.Z) < 1e-4f).ToArray();
        var next = new Vector3[n];
        for (int pass = 0; pass < 2 * rounds; pass++)
        {
            float step = pass % 2 == 0 ? In : Out;
            Parallel.For(0, n, i =>
            {
                next[i] = current[i];
                if (fixedVertex[i] || neighbours[i].Count == 0) return;
                var sum = Vector3.Zero;
                foreach (int j in neighbours[i]) sum += current[j];
                next[i] += step * (sum / neighbours[i].Count - current[i]);
            });
            (current, next) = (next, current);
        }

        var normals = new Vector3[n];
        for (int t = 0; t < mesh.Indices.Count; t += 3)
        {
            int a = mesh.Indices[t], b = mesh.Indices[t + 1], c = mesh.Indices[t + 2];
            var normal = Vector3.Cross(current[b] - current[a], current[c] - current[a]); // weighted by area
            normals[a] += normal;
            normals[b] += normal;
            normals[c] += normal;
        }
        for (int i = 0; i < n; i++)
        {
            mesh.Positions[i] = current[i];
            if (normals[i].LengthSquared() > 0) mesh.Normals[i] = Vector3.Normalize(normals[i]);
        }
    }

    private static (int, int, int) Cell(Vector3 p, float size) =>
        ((int)MathF.Floor(p.X / size), (int)MathF.Floor(p.Y / size), (int)MathF.Floor(p.Z / size));
}
