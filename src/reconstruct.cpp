#include "internal.hpp"

namespace softvolume {

bool ReconstructionResult::ok() const {
    for (const auto &d : diagnostics) {
        if (d.error) return false;
    }
    return true;
}

ReconstructionResult reconstruct(const ReconstructionRequest &request) {
    ReconstructionResult res;
    res.diagnostics = validate(request);
    if (!res.ok()) return res;

    //scrapped the metaball sdf idea, it bulged everywhere and couldnt do tightness properly
    //leaving a clean skeleton here while i build the surface nets + shell solver instead
    for (const auto &reg : request.regions) {
        RegionResult rr;
        rr.id = reg.id;
        res.regions.push_back(std::move(rr));
    }
    res.diagnostics.push_back({"wip_solver", "shell solver not wired up yet", 0, 0, false});
    return res;
}

}
