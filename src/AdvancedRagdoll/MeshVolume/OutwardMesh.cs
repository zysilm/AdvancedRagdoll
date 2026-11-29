// This Source Code Form is subject to the Mozilla Public License, v. 2.0.
using BepuPhysics.Collidables;
using BepuUtilities.Memory;

namespace AdvancedRagdoll.MeshVolume;

/// <summary>
/// A one-sided BEPU mesh whose solid side is the outside of a rendered surface. BEPU's triangles block only on the
/// side opposite to (B-A)x(C-A); rendered models wind their faces with that cross product pointing out (measured on the
/// game's models: 96 % of the area), so every face is reversed. From outside a body is held; a body that starts inside
/// sees only back faces and is let out instead of being trapped or thrown (docs/MESH_COLLIDERS.md §2.1).
/// </summary>
internal static class OutwardMesh
{
    public static Mesh Create(BodyMeshGeometry geometry, BufferPool bufferPool)
    {
        var count = geometry.Indices.Length / 3;
        bufferPool.Take<Triangle>(count, out var triangles);
        try
        {
            for (int i = 0; i < count; i++)
            {
                var a = geometry.Vertices[geometry.Indices[i * 3]];
                var b = geometry.Vertices[geometry.Indices[i * 3 + 1]];
                var c = geometry.Vertices[geometry.Indices[i * 3 + 2]];
                triangles[i] = new Triangle(a, c, b);
            }
            return new Mesh(triangles, System.Numerics.Vector3.One, bufferPool);
        }
        catch
        {
            bufferPool.Return(ref triangles);
            throw;
        }
    }
}
