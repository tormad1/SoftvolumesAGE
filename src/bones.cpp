#include "internal.hpp"
#include "triangle_projection.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace softvolume {

//project point onto nearest triangle on a bone mesh (still linear scan for now)
BoneAnchor attachBoneAnchor(const Bone &bone, const Vec3 &point) {
    if (bone.mesh.vertices.empty()) {
        throw std::invalid_argument("Bone has no vertices");
    }
    if (bone.isDot()) {
        return BoneAnchor{bone.id, -1, Vec3(1.0, 0.0, 0.0)};
    }
    if (bone.mesh.faces.empty()) {
        throw std::invalid_argument("Non-dot bone has no faces");
    }

    int bestFace = 0;
    Vec3 bestBary(1.0, 0.0, 0.0);
    double bestDist2 = std::numeric_limits<double>::infinity();
    const int nv = static_cast<int>(bone.mesh.vertices.size());

    for (int fi = 0; fi < static_cast<int>(bone.mesh.faces.size()); ++fi) {
        const Face &f = bone.mesh.faces[fi];
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) {
            continue;
        }
        const Vec3 &a = bone.mesh.vertices[f[0]];
        const Vec3 &b = bone.mesh.vertices[f[1]];
        const Vec3 &c = bone.mesh.vertices[f[2]];
        const Vec3 bary = detail::closestBarycentric(point, a, b, c);
        const Vec3 closest = bary[0] * a + bary[1] * b + bary[2] * c;
        const double d2 = (closest - point).squaredNorm();
        if (d2 < bestDist2) {
            bestDist2 = d2;
            bestFace = fi;
            bestBary = bary;
        }
    }

    return BoneAnchor{bone.id, bestFace, bestBary};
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
    return anchor.barycentric[0] * bone.mesh.vertices[f[0]] +
           anchor.barycentric[1] * bone.mesh.vertices[f[1]] +
           anchor.barycentric[2] * bone.mesh.vertices[f[2]];
}

namespace detail {

//6-connected flood fill from outside corners so trapped positive cavities get filled in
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

}
}
