#include "internal.hpp"

#include <algorithm>
#include <cmath>

namespace age {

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

}
}
