#include "internal.hpp"

#include <limits>
#include <stdexcept>

namespace age {

//brute force nearest vertex on a bone mesh
VertexAnchor attachVertexAnchor(const MeshBone &bone, const Vec3 &point) {
    if (bone.mesh.vertices.empty()) {
        throw std::invalid_argument("MeshBone has no vertices");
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

    //this snaps straight onto a corner vertex which feels rough on low poly bones
    return VertexAnchor{bone.id, bestIdx};
}

Vec3 evaluateVertexAnchor(const MeshBone &bone, const VertexAnchor &anchor) {
    if (anchor.vertex < 0 || anchor.vertex >= static_cast<int>(bone.mesh.vertices.size())) {
        throw std::out_of_range("VertexAnchor index out of range");
    }
    return bone.mesh.vertices[anchor.vertex];
}

}
