#include <softvolume/animation.hpp>
#include "internal.hpp"
#include "rigid_motion.hpp"

#include <algorithm>
#include <limits>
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
    //hacky first carry idea: bind each reference vertex to its nearest bone and apply rigid bone transform
    //spoiler: tears ugly seams at every joint where neighboring vertices pick different bones (issue 19)
    Mesh carryByNearestBone(const Region &refReg, const Region &curReg, const Mesh &refMesh) const {
        Mesh out = refMesh;
        if (refReg.bones.empty() || curReg.bones.size() != refReg.bones.size()) return out;

        std::vector<detail::RigidMotion> xforms(refReg.bones.size());
        std::vector<detail::SurfaceIndex> refBvhs(refReg.bones.size());
        for (size_t bi = 0; bi < refReg.bones.size(); ++bi) {
            xforms[bi] = detail::fitRigidMotion(refReg.bones[bi].mesh.vertices, curReg.bones[bi].mesh.vertices);
            if (!refReg.bones[bi].isDot()) refBvhs[bi] = detail::SurfaceIndex(refReg.bones[bi].mesh);
        }

        for (size_t vi = 0; vi < out.vertices.size(); ++vi) {
            int bestBone = 0;
            double bestD = std::numeric_limits<double>::infinity();
            for (size_t bi = 0; bi < refReg.bones.size(); ++bi) {
                double d = refReg.bones[bi].isDot() ? (out.vertices[vi] - refReg.bones[bi].mesh.vertices[0]).norm() : refBvhs[bi].unsignedDistance(out.vertices[vi]);
                if (d < bestD) {
                    bestD = d;
                    bestBone = static_cast<int>(bi);
                }
            }
            out.vertices[vi] = xforms[bestBone].apply(out.vertices[vi]);
        }
        detail::computeNormals(out);
        return out;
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
    if (impl->compatible(req) && impl->refRes.regions.size() == req.regions.size()) {
        out.reconstruction.diagnostics = validate(req);
        if (!out.reconstruction.ok()) return out;
        for (size_t i = 0; i < req.regions.size(); ++i) {
            Mesh carried = impl->carryByNearestBone(impl->refReq.regions[i], req.regions[i], impl->refRes.regions[i].mesh);
            Mesh solved = detail::solveVolumeShell(req.regions[i], carried, req.regions[i].targetVolume, req.settings.maxIterations);
            RegionResult rr;
            rr.id = req.regions[i].id;
            rr.volume = enclosedVolume(solved);
            rr.mesh = std::move(solved);
            out.reconstruction.regions.push_back(std::move(rr));
        }
        if (out.reconstruction.regions.size() == 1) out.reconstruction.exterior = out.reconstruction.regions[0].mesh;
        out.pass = PosePass::Full;
        return out;
    }

    out.reconstruction = reconstruct(req);
    out.pass = PosePass::Initial;
    if (out.reconstruction.ok()) {
        impl->refReq = req;
        impl->refRes = out.reconstruction;
        impl->hasRef = true;
    }
    return out;
}

}
