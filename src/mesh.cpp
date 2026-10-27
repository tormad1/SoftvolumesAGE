#include "internal.hpp"
#include "triangle_projection.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace softvolume {

//signed tet volume sum around origin (3d version of shoelace formula, assumes closed outward mesh)
//https://en.wikipedia.org/wiki/Shoelace_formula
//https://en.wikipedia.org/wiki/Tetrahedron#Volume
double enclosedVolume(const Mesh &mesh) {
    if (mesh.vertices.empty() || mesh.faces.empty()) return 0.0;

    double sum = 0.0;
    const int n = static_cast<int>(mesh.vertices.size());
    for (const auto &f : mesh.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= n || f[1] >= n || f[2] >= n) {
            continue;
        }
        const Vec3 &a = mesh.vertices[f[0]];
        const Vec3 &b = mesh.vertices[f[1]];
        const Vec3 &c = mesh.vertices[f[2]];
        sum += a.dot(b.cross(c));
    }

    //clamp negative in case winding is flipped on a test mesh
    return std::max(0.0, sum / 6.0);
}

namespace detail {

//area weighted vertex normals from adjacent triangle cross products
//https://en.wikipedia.org/wiki/Vertex_normal
void computeNormals(Mesh &mesh) {
    mesh.normals.assign(mesh.vertices.size(), Vec3::Zero());
    const int n = static_cast<int>(mesh.vertices.size());

    //accummulate face normals weighted by 2x triangle area
    for (const auto &f : mesh.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= n || f[1] >= n || f[2] >= n) {
            continue;
        }
        const Vec3 &a = mesh.vertices[f[0]];
        const Vec3 &b = mesh.vertices[f[1]];
        const Vec3 &c = mesh.vertices[f[2]];
        const Vec3 fn = (b - a).cross(c - a);
        mesh.normals[f[0]] += fn;
        mesh.normals[f[1]] += fn;
        mesh.normals[f[2]] += fn;
    }

    for (auto &nr : mesh.normals) {
        const double len = nr.norm();
        if (len > 1e-12) {
            nr /= len;
        } else {
            //fallback if a vertex is isolated or zero lenght
            nr = Vec3(0.0, 1.0, 0.0);
        }
    }
}

//basic watertight manifold + winding check via directed half-edge counts
//https://en.wikipedia.org/wiki/Manifold
//https://en.wikipedia.org/wiki/Doubly_connected_edge_list
//todo: doesnt check if non-adjacent tris cross through eachother (#4)
MeshCheck checkMesh(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return {false, "empty mesh"};
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &v : m.vertices) {
        if (!v.allFinite()) return {false, "nan/inf vertex"};
    }

    struct EdgeCnt {
        int fwd = 0;
        int rev = 0;
    };
    std::unordered_map<std::uint64_t, EdgeCnt> edges;
    edges.reserve(m.faces.size() * 2);

    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) return {false, "face idx out of bounds"};
        if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) return {false, "degenerate face with duplicate verts"};
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        if ((b - a).cross(c - a).squaredNorm() <= 1e-24) return {false, "zero area triangle"};
        for (int k = 0; k < 3; ++k) {
            int u = f[k];
            int v = f[(k + 1) % 3];
            int lo = std::min(u, v);
            int hi = std::max(u, v);
            std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
            auto &cnt = edges[key];
            if (u < v) cnt.fwd++;
            else cnt.rev++;
        }
    }

    for (const auto &kv : edges) {
        int tot = kv.second.fwd + kv.second.rev;
        if (tot == 1) return {false, "open boundary edge (mesh not closed)"};
        if (tot > 2) return {false, "non-manifold edge shared by >2 tris"};
        if (kv.second.fwd != 1 || kv.second.rev != 1) return {false, "flipped winding on shared edge"};
    }

    //oops enclosedVolume clamps negatives to 0 so < 0.0 never caught inside-out meshes!
    if (enclosedVolume(m) <= 0.0) return {false, "mesh is inside out or zero vol"};
    return {true, ""};
}

}
}
