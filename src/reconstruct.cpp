#include "internal.hpp"
#include "reconstruction/solid_support.hpp"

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
    Mesh sol = detail::solidSupport(reg.bones[0]);
    if (sol.faces.empty()) return false;

    detail::SurfaceIndex bvh(sol);
    double bv = enclosedVolume(sol);
    if (reg.targetVolume > bv + 1e-9) return false;

    //fixed strict < 0 check from before so points right on the bone surface still count as covered
    for (const auto &pt : reg.points) {
        if (bvh.signedDistance(pt.position) > 1e-6) return false;
    }

    out = std::move(sol);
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
