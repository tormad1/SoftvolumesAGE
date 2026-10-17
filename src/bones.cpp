#include "internal.hpp"

#include <limits>
#include <stdexcept>

namespace age {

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

}
