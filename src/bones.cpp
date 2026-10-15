#include "internal.hpp"

#include <limits>
#include <stdexcept>

namespace age {

//brute force nearest vertex on a bone (dot bone always maps to vertex 0)
VertexAnchor attachVertexAnchor(const Bone &bone, const Vec3 &point) {
    if (bone.mesh.vertices.empty()) {
        throw std::invalid_argument("Bone has no vertices");
    }
    if (bone.isDot()) {
        return VertexAnchor{bone.id, 0};
    }

    int bestIdx = 0;
    double bestDist2 = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(bone.mesh.vertices.size()); ++i) {
        const double d2 = (bone.mesh.vertices[i] - point).squaredNorm();
        if (d2 < bestDist2) {
            bestDist2 = d2;
            bestIdx = i;
        }
    }

    //still snaps straight to a corner vertex on low poly bones, see issue #1
    return VertexAnchor{bone.id, bestIdx};
}

Vec3 evaluateVertexAnchor(const Bone &bone, const VertexAnchor &anchor) {
    if (anchor.vertex < 0 || anchor.vertex >= static_cast<int>(bone.mesh.vertices.size())) {
        throw std::out_of_range("VertexAnchor index out of range");
    }
    return bone.mesh.vertices[anchor.vertex];
}

}
