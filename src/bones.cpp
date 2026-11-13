#include "internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace softvolume {

//project point onto nearest triangle on a bone mesh using bvh now
BoneAnchor attachBoneAnchor(const Bone &bone, const Vec3 &point) {
    if (bone.mesh.vertices.empty()) throw std::invalid_argument("Bone has no vertices");
    if (bone.isDot()) return BoneAnchor{bone.id, -1, Vec3(1.0, 0.0, 0.0)};
    if (bone.mesh.faces.empty()) throw std::invalid_argument("Non-dot bone has no faces");

    detail::SurfaceIndex bvh(bone.mesh);
    detail::ClosestHit hit = bvh.query(point);
    if (hit.face < 0) throw std::invalid_argument("Bone mesh had no valid faces");
    return BoneAnchor{bone.id, hit.face, hit.bary};
}

//reconstruct world point from stored barycentric weights
//https://en.wikipedia.org/wiki/Barycentric_coordinate_system
Vec3 evaluateBoneAnchor(const Bone &bone, const BoneAnchor &anchor) {
    if (bone.isDot()) {
        if (bone.mesh.vertices.empty()) throw std::out_of_range("Dot bone has no vertex");
        return bone.mesh.vertices.front();
    }
    if (anchor.face < 0 || anchor.face >= static_cast<int>(bone.mesh.faces.size())) {
        throw std::out_of_range("BoneAnchor face index out of range");
    }
    const Face &f = bone.mesh.faces[anchor.face];
    const int nv = static_cast<int>(bone.mesh.vertices.size());
    if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) {
        throw std::out_of_range("BoneAnchor references invalid face vertex");
    }
    return anchor.barycentric[0] * bone.mesh.vertices[f[0]] + anchor.barycentric[1] * bone.mesh.vertices[f[1]] + anchor.barycentric[2] * bone.mesh.vertices[f[2]];
}

namespace detail {

//6 connected flood fill from outside corners so trapped positive cavities get filled in
//https://en.wikipedia.org/wiki/Flood_fill
void fillInterior(Grid &grid) {
    if (grid.values.empty() || grid.size.minCoeff() <= 0) return;

    const int nx = grid.size.x();
    const int ny = grid.size.y();
    const int nz = grid.size.z();
    const int plane = nx * ny;
    std::vector<unsigned char> outside(grid.values.size(), 0);
    std::vector<int> stack;

    auto push = [&](int idx) {
        if (!outside[idx] && grid.values[idx] >= 0.0) {
            outside[idx] = 1;
            stack.push_back(idx);
        }
    };

    //seed from outer shell of grid
    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                if (x == 0 || y == 0 || z == 0 || x == nx - 1 || y == ny - 1 || z == nz - 1) {
                    push(grid.index(x, y, z));
                }
            }
        }
    }

    while (!stack.empty()) {
        const int idx = stack.back();
        stack.pop_back();
        const int x = idx % nx;
        const int y = (idx / nx) % ny;
        const int z = idx / plane;
        if (x > 0) push(idx - 1);
        if (x + 1 < nx) push(idx + 1);
        if (y > 0) push(idx - nx);
        if (y + 1 < ny) push(idx + nx);
        if (z > 0) push(idx - plane);
        if (z + 1 < nz) push(idx + plane);
    }

    //anything >= 0 that wasnt reached from the border is an interior pocket
    for (size_t i = 0; i < grid.values.size(); ++i) {
        if (!outside[i] && grid.values[i] >= 0.0) {
            grid.values[i] = -std::max(grid.values[i], 1e-6);
        }
    }
}

//recursive triangle subdivision to catch bone face middles poking out of curved hollows
//https://en.wikipedia.org/wiki/Subdivision_surface
static void scanExposedTri(const Vec3 &a, const Vec3 &b, const Vec3 &c, const SurfaceIndex &shellBvh, double tol, int depth, int &budget, std::vector<ExposedPoint> &out) {
    if (budget <= 0) return;
    budget--;

    Vec3 cen = (a + b + c) / 3.0;
    double sd = shellBvh.signedDistance(cen);
    if (sd > tol) {
        out.push_back({cen, sd});
        return;
    }

    double rad = std::max({(a - cen).norm(), (b - cen).norm(), (c - cen).norm()});
    //if centroid is deeper inside than triangle radius, whole triangle is safely inside
    if (-sd > rad + tol) return;
    //stop splitting when a bone face sits flush and coplanar with a shell triangle
    if (shellBvh.withinFace(a, b, c, tol * 2.0)) return;
    if (depth >= 6 || rad <= tol) return;

    Vec3 m01 = 0.5 * (a + b);
    Vec3 m12 = 0.5 * (b + c);
    Vec3 m20 = 0.5 * (c + a);

    //test the 3 edge midpoints first so protruding edges get caught right away without 4 child calls
    double s01 = shellBvh.signedDistance(m01);
    double s12 = shellBvh.signedDistance(m12);
    double s20 = shellBvh.signedDistance(m20);
    bool hitMid = false;
    if (s01 > tol) { out.push_back({m01, s01}); hitMid = true; }
    if (s12 > tol) { out.push_back({m12, s12}); hitMid = true; }
    if (s20 > tol) { out.push_back({m20, s20}); hitMid = true; }
    if (hitMid) return;

    scanExposedTri(a, m01, m20, shellBvh, tol, depth + 1, budget, out);
    scanExposedTri(m01, b, m12, shellBvh, tol, depth + 1, budget, out);
    scanExposedTri(m20, m12, c, shellBvh, tol, depth + 1, budget, out);
    scanExposedTri(m01, m12, m20, shellBvh, tol, depth + 1, budget, out);
}

//find bone vertices and face patches poking outside the fitted flesh shell
std::vector<ExposedPoint> exposedBonePoints(const Region &reg, const SurfaceIndex &shellBvh, double tol) {
    std::vector<ExposedPoint> out;
    if (shellBvh.empty()) return out;
    for (const auto &bn : reg.bones) {
        for (const auto &v : bn.mesh.vertices) {
            double sd = shellBvh.signedDistance(v);
            if (sd > tol) out.push_back({v, sd});
        }
        const int nv = static_cast<int>(bn.mesh.vertices.size());
        for (const auto &f : bn.mesh.faces) {
            if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
            int budget = 64;
            scanExposedTri(bn.mesh.vertices[f[0]], bn.mesh.vertices[f[1]], bn.mesh.vertices[f[2]], shellBvh, tol, 0, budget, out);
        }
    }
    if (!out.empty()) std::fprintf(stderr, "debug exposedBonePoints found %zu hits\n", out.size());
    return out;
}

}
}
