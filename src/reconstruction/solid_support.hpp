#pragma once

#include "internal.hpp"
#include <utility>

namespace softvolume::detail {

//check if a bone is a valid closed solid and flip winding if it came in inside out
//https://en.wikipedia.org/wiki/Shoelace_formula
inline Mesh solidSupport(const Bone &bn) {
    if (bn.isDot() || bn.mesh.faces.empty()) return {};
    Mesh sol = bn.mesh;
    sol.normals.clear();

    //compute raw signed volume without clamping so we can catch inside out bones
    double sum = 0.0;
    const int nv = static_cast<int>(sol.vertices.size());
    for (const auto &f : sol.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) return {};
        sum += sol.vertices[f[0]].dot(sol.vertices[f[1]].cross(sol.vertices[f[2]]));
    }
    if (sum < 0.0) {
        for (auto &f : sol.faces) std::swap(f[1], f[2]);
    }
    if (!checkMesh(sol).ok) return {};
    computeNormals(sol);
    return sol;
}

}
