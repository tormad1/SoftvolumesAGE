#include <softvolume/animation.hpp>
#include "internal.hpp"

#include <algorithm>
#include <vector>

namespace softvolume {

//pimpl holding sequence binding signature and reference pose state across frames
struct PoseSolver::Impl {
    bool hasRef = false;
    ReconstructionRequest refReq;
    ReconstructionResult refRes;

    //check if a new pose matches the bound region, bone, and control point layout
    bool compatible(const ReconstructionRequest &req) const {
        if (!hasRef) return false;
        if (req.regions.size() != refReq.regions.size()) return false;
        if (req.couplings.size() != refReq.couplings.size()) return false;
        for (size_t i = 0; i < req.regions.size(); ++i) {
            const auto &a = req.regions[i];
            const auto &b = refReq.regions[i];
            if (a.id != b.id || a.bones.size() != b.bones.size() || a.points.size() != b.points.size()) return false;
            for (size_t bi = 0; bi < a.bones.size(); ++bi) {
                if (a.bones[bi].id != b.bones[bi].id) return false;
                if (a.bones[bi].mesh.vertices.size() != b.bones[bi].mesh.vertices.size()) return false;
                if (a.bones[bi].mesh.faces.size() != b.bones[bi].mesh.faces.size()) return false;
            }
            for (size_t pi = 0; pi < a.points.size(); ++pi) {
                if (a.points[pi].id != b.points[pi].id) return false;
            }
        }
        return true;
    }
};

PoseSolver::PoseSolver() : impl(std::make_unique<Impl>()) {}
PoseSolver::~PoseSolver() = default;
PoseSolver::PoseSolver(PoseSolver &&) noexcept = default;
PoseSolver &PoseSolver::operator=(PoseSolver &&) noexcept = default;

void PoseSolver::reset() {
    impl->hasRef = false;
    impl->refReq = {};
    impl->refRes = {};
}

PoseResult PoseSolver::solve(const ReconstructionRequest &req, PoseQuality quality) {
    (void)quality;
    PoseResult out;
    bool reuse = impl->compatible(req);
    out.reconstruction = reconstruct(req);
    out.pass = reuse ? PosePass::Full : PosePass::Initial;
    if (out.reconstruction.ok()) {
        impl->refReq = req;
        impl->refRes = out.reconstruction;
        impl->hasRef = true;
    }
    return out;
}

}
