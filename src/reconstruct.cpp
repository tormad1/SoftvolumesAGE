#include "internal.hpp"

#include <cmath>

namespace softvolume {

bool ReconstructionResult::ok() const {
    for (const auto &d : diagnostics) {
        if (d.error) return false;
    }
    return true;
}

namespace {

//fast path: if a single closed bone already covers all control points and meets volume target just return it
bool useBareBone(const Region &reg, Mesh &out) {
    if (reg.bones.size() != 1 || reg.bones[0].isDot()) return false;
    detail::SurfaceIndex bvh;
    if (!detail::checkAndIndex(reg.bones[0].mesh, bvh).ok) return false;

    double bv = enclosedVolume(reg.bones[0].mesh);
    if (reg.targetVolume > bv) return false;

    for (const auto &pt : reg.points) {
        if (bvh.signedDistance(pt.position) >= 0.0) return false;
    }

    out = reg.bones[0].mesh;
    return true;
}

}

ReconstructionResult reconstruct(const ReconstructionRequest &request) {
    ReconstructionResult res;
    res.diagnostics = validate(request);
    if (!res.ok()) return res;

    for (const auto &reg : request.regions) {
        RegionResult rr;
        rr.id = reg.id;
        Mesh m;
        if (useBareBone(reg, m)) {
            rr.volume = enclosedVolume(m);
            rr.mesh = std::move(m);
        } else {
            res.diagnostics.push_back({"wip_solver", "shell solver not wired up yet", reg.id, 0, false});
        }
        res.regions.push_back(std::move(rr));
    }

    if (res.regions.size() == 1) res.exterior = res.regions[0].mesh;
    return res;
}

}
