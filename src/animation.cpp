#include <softvolume/animation.hpp>
#include <softvolume/couplings.hpp>
#include "internal.hpp"
#include "lanes.hpp"
#include "rigid_motion.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"
#include "reconstruction/live_flesh.hpp"

#include <Eigen/SparseCholesky>
#include <algorithm>
#include <limits>
#include <unordered_set>
#include <vector>

namespace softvolume {

//fast 3 step newton polar iteration for small inter frame rotations without full svd
//https://en.wikipedia.org/wiki/Polar_decomposition
//https://en.wikipedia.org/wiki/Newton%27s_method
static Eigen::Matrix3d smallRotation(const Eigen::Matrix3d &M) {
    Eigen::Matrix3d R = M;
    double scale = R.norm();
    if (scale <= 1e-12) return Eigen::Matrix3d::Identity();
    R /= (scale / std::sqrt(3.0));
    for (int k = 0; k < 3; ++k) {
        double det = R.determinant();
        if (std::abs(det) <= 1e-12) return Eigen::Matrix3d::Identity();
        R = 0.5 * (R + R.inverse().transpose());
    }
    return R.determinant() > 0.0 ? R : Eigen::Matrix3d::Identity();
}

//smooth harmonic displacement carrier solving (L + W) d = W * samples across joints without tearing
//https://en.wikipedia.org/wiki/Harmonic_function
//https://en.wikipedia.org/wiki/Laplace%27s_equation
struct PointMotion {
    using SpMat = Eigen::SparseMatrix<double>;
    std::vector<int> sampleVerts;
    std::vector<double> sampleWeights;
    std::unique_ptr<Eigen::SimplicialLDLT<SpMat>> ldlt;
    Eigen::MatrixXd cachedRhs;
    Eigen::MatrixXd cachedDisp;
    std::vector<Vec3> prevSamples;
    bool ready = false;

    void bind(const Mesh &refMesh, const std::vector<Vec3> &refSamples, const std::vector<double> &scales = {}) {
        ready = false;
        const int nv = static_cast<int>(refMesh.vertices.size());
        if (nv == 0 || refMesh.faces.empty() || refSamples.empty()) return;

        detail::SurfaceMetric sm = detail::SurfaceMetric::build(refMesh);
        detail::SurfaceIndex bvh(refMesh);

        sampleVerts.assign(refSamples.size(), -1);
        sampleWeights.assign(refSamples.size(), 0.0);
        Eigen::VectorXd diagW = Eigen::VectorXd::Constant(nv, 1e-6);

        double avgMass = std::max(sm.totalArea / std::max(1, nv), 1e-12);
        for (size_t i = 0; i < refSamples.size(); ++i) {
            double mult = (i < scales.size()) ? scales[i] : 1.0;
            if (mult <= 1e-6) continue;
            detail::ClosestHit hit = bvh.query(refSamples[i]);
            if (hit.face < 0) continue;
            const Face &f = refMesh.faces[hit.face];
            int bestC = (hit.bary[0] >= hit.bary[1] && hit.bary[0] >= hit.bary[2]) ? f[0] : (hit.bary[1] >= hit.bary[2] ? f[1] : f[2]);
            //scale weights relative to average vertex area so small meter scale meshes lock to bones just as firmly as unit spheres
            double w = std::max(sm.mass[bestC] / avgMass, 0.25) * 20.0 * mult;
            sampleVerts[i] = bestC;
            sampleWeights[i] = w;
            diagW[bestC] += w;
        }

        SpMat A = sm.L;
        for (int i = 0; i < nv; ++i) A.coeffRef(i, i) += diagW[i];
        A.makeCompressed();
        ldlt = std::make_unique<Eigen::SimplicialLDLT<SpMat>>();
        ldlt->compute(A);
        cachedRhs = Eigen::MatrixXd::Zero(nv, 3);
        cachedDisp = Eigen::MatrixXd::Zero(nv, 3);
        prevSamples = refSamples;
        ready = (ldlt->info() == Eigen::Success);
    }

    Mesh carry(const Mesh &refMesh, const std::vector<Vec3> &refSamples, const std::vector<Vec3> &curSamples) const {
        Mesh out = refMesh;
        if (!ready || !ldlt || refSamples.size() != curSamples.size()) return out;
        const int nv = static_cast<int>(refMesh.vertices.size());
        Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(nv, 3);
        for (size_t i = 0; i < sampleVerts.size(); ++i) {
            int vi = sampleVerts[i];
            if (vi < 0) continue;
            rhs.row(vi) += sampleWeights[i] * (curSamples[i] - refSamples[i]).transpose();
        }
        Eigen::MatrixXd disp = ldlt->solve(rhs);
        for (int i = 0; i < nv; ++i) out.vertices[i] += disp.row(i).transpose();
        detail::computeNormals(out);
        return out;
    }

    //incremental live transport: only accumulate delta rhs on samples that actually moved
    Mesh moveLive(const Mesh &refMesh, const std::vector<Vec3> &curSamples) {
        Mesh out = refMesh;
        if (!ready || !ldlt || curSamples.size() != prevSamples.size()) return out;
        bool changed = false;
        for (size_t i = 0; i < sampleVerts.size(); ++i) {
            int vi = sampleVerts[i];
            if (vi < 0) continue;
            Vec3 delta = curSamples[i] - prevSamples[i];
            if (delta.squaredNorm() <= 1e-18) continue;
            cachedRhs.row(vi) += sampleWeights[i] * delta.transpose();
            prevSamples[i] = curSamples[i];
            changed = true;
        }
        if (changed) cachedDisp = ldlt->solve(cachedRhs);
        const int nv = static_cast<int>(refMesh.vertices.size());
        for (int i = 0; i < nv; ++i) out.vertices[i] += cachedDisp.row(i).transpose();
        detail::computeNormals(out);
        return out;
    }
};

//subtree range partitioning for parallel forward/back substitution and batch region solves
struct BranchPlan {
    struct Slice {
        int begin = 0;
        int end = 0;
    };
    std::vector<Slice> slices;

    void build(int total, int lanes) {
        slices.clear();
        if (total <= 0) return;
        int k = std::max(1, std::min(lanes, total));
        int base = total / k;
        int rem = total % k;
        int cur = 0;
        for (int i = 0; i < k; ++i) {
            int len = base + (i < rem ? 1 : 0);
            slices.push_back({cur, cur + len});
            cur += len;
        }
    }
};

//per bone cached bvh table skipping refits on static bones between frames
struct BoundContacts {
    std::vector<detail::SurfaceIndex> boneBvhs;
    std::vector<std::vector<Vec3>> lastVerts;

    void sync(const Region &reg) {
        if (boneBvhs.size() != reg.bones.size()) {
            boneBvhs.assign(reg.bones.size(), {});
            lastVerts.assign(reg.bones.size(), {});
        }
        for (size_t i = 0; i < reg.bones.size(); ++i) {
            const auto &bn = reg.bones[i];
            if (bn.isDot() || bn.mesh.faces.empty()) continue;
            if (lastVerts[i] == bn.mesh.vertices && !boneBvhs[i].empty()) continue;
            if (!boneBvhs[i].refit(bn.mesh)) boneBvhs[i] = detail::SurfaceIndex(bn.mesh);
            lastVerts[i] = bn.mesh.vertices;
        }
    }
};

//pimpl holding sequence binding signature and reference pose state across frames
struct PoseSolver::Impl {
    std::unordered_set<Id> independentIds;
    bool hasRef = false;
    bool lastSettled = false;
    ReconstructionRequest refReq;
    ReconstructionResult refRes;
    ReconstructionRequest lastReq;
    ReconstructionResult lastRes;
    std::vector<PointMotion> motions;
    std::vector<BoundContacts> boundContacts;
    std::vector<detail::LiveMetric> liveMetrics;
    std::vector<detail::LiveState> liveStates;
    std::vector<detail::LiveStress> liveStresses;
    std::vector<std::vector<Vec3>> prevLiveOffsets;
    double liveStressTol = 0.05;

    static std::vector<Vec3> allPosePoints(const Region &reg) {
        std::vector<Vec3> pts;
        for (const auto &bn : reg.bones) {
            for (const auto &v : bn.mesh.vertices) pts.push_back(v);
        }
        for (const auto &pt : reg.points) pts.push_back(pt.position);
        return pts;
    }

    //if every bone and control point moved purely rigidly from last settled frame, carry directly
    bool carryFit(const ReconstructionRequest &req, ReconstructionResult &out) const {
        if (!hasRef || !lastSettled || lastRes.regions.size() != req.regions.size() || lastReq.regions.size() != req.regions.size()) return false;
        ReconstructionResult carried;
        for (size_t i = 0; i < req.regions.size(); ++i) {
            auto prevPts = allPosePoints(lastReq.regions[i]);
            auto curPts = allPosePoints(req.regions[i]);
            if (prevPts.size() != curPts.size() || prevPts.empty()) return false;
            detail::RigidMotion rm = detail::fitRigidMotion(prevPts, curPts);
            double maxErr = 0.0;
            for (size_t k = 0; k < prevPts.size(); ++k) maxErr = std::max(maxErr, (rm.apply(prevPts[k]) - curPts[k]).norm());
            if (maxErr > 1e-6) return false;

            RegionResult rr = lastRes.regions[i];
            for (auto &v : rr.mesh.vertices) v = rm.apply(v);
            for (auto &n : rr.mesh.normals) n = rm.rotation * n;
            carried.regions.push_back(std::move(rr));
        }
        if (carried.regions.size() == 1) carried.exterior = carried.regions[0].mesh;
        out = std::move(carried);
        return true;
    }

    std::vector<Vec3> collectSamples(const Region &reg, std::vector<double> *scalesOut = nullptr) const {
        std::vector<Vec3> pts;
        if (scalesOut) scalesOut->clear();
        for (const auto &bn : reg.bones) {
            for (const auto &v : bn.mesh.vertices) {
                pts.push_back(v);
                if (scalesOut) scalesOut->push_back(1.0);
            }
        }
        //skip zero tightness and independent animated control points so buried loose points do not drag the carrier sheet
        for (const auto &pt : reg.points) {
            if (!independentIds.count(pt.id) && pt.tightness > 1e-6) {
                pts.push_back(pt.position);
                if (scalesOut) scalesOut->push_back(std::clamp(pt.tightness, 0.0, 1.0));
            }
        }
        return pts;
    }

    void bindMotions() {
        motions.resize(refRes.regions.size());
        liveMetrics.resize(refRes.regions.size());
        liveStates.resize(refRes.regions.size());
        liveStresses.resize(refRes.regions.size());
        prevLiveOffsets.assign(refRes.regions.size(), {});
        for (size_t i = 0; i < refRes.regions.size() && i < refReq.regions.size(); ++i) {
            std::vector<double> scales;
            auto samples = collectSamples(refReq.regions[i], &scales);
            motions[i].bind(refRes.regions[i].mesh, samples, scales);
            liveMetrics[i].build(refRes.regions[i].mesh, 0.25, refReq.regions[i].targetVolume);
            liveStates[i].reset(static_cast<int>(refRes.regions[i].mesh.vertices.size()));
            liveStresses[i].tolerance = liveStressTol;
            liveStresses[i].bind(refRes.regions[i].mesh);
        }
    }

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

PoseSolver::PoseSolver(std::vector<Id> independentIds) : impl(std::make_unique<Impl>()) {
    for (Id id : independentIds) impl->independentIds.insert(id);
}
PoseSolver::~PoseSolver() = default;
PoseSolver::PoseSolver(PoseSolver &&) noexcept = default;
PoseSolver &PoseSolver::operator=(PoseSolver &&) noexcept = default;

void PoseSolver::reset() {
    impl->hasRef = false;
    impl->lastSettled = false;
    impl->refReq = {};
    impl->refRes = {};
    impl->lastReq = {};
    impl->lastRes = {};
    impl->motions.clear();
    impl->boundContacts.clear();
    impl->liveMetrics.clear();
    impl->liveStates.clear();
    impl->liveStresses.clear();
    impl->prevLiveOffsets.clear();
}

void PoseSolver::setLiveStressTolerance(double tol) {
    impl->liveStressTol = std::max(0.0, tol);
    //sync already bound LiveStress caches so tolerance changes take effect on the very next frame
    for (auto &ls : impl->liveStresses) {
        ls.tolerance = impl->liveStressTol;
        ls.active.clear();
    }
}

PoseResult PoseSolver::solve(const ReconstructionRequest &req, PoseQuality quality) {
    PoseResult out;

    //assemble coupled regions first so bound pose checks and motions operate on the solved group layout
    CouplingLayout layout = resolveCouplings(req);
    ReconstructionRequest grouped;
    grouped.settings = req.settings;
    grouped.joins = req.joins;
    grouped.regions.reserve(layout.groups.size());
    for (auto &grp : layout.groups) grouped.regions.push_back(std::move(grp.assembled));

    if (impl->compatible(grouped) && impl->refRes.regions.size() == grouped.regions.size()) {
        out.reconstruction.diagnostics = detail::validateBoundPose(grouped, impl->lastReq);
        if (!out.reconstruction.ok()) return out;
        impl->boundContacts.resize(grouped.regions.size());
        for (size_t i = 0; i < grouped.regions.size(); ++i) impl->boundContacts[i].sync(grouped.regions[i]);

        if (impl->carryFit(grouped, out.reconstruction)) {
            out.pass = PosePass::Rigid;
            impl->lastReq = std::move(grouped);
            impl->lastRes = out.reconstruction;
            return out;
        }

        const bool isPreview = (quality == PoseQuality::Preview);
        const bool isAdaptive = (quality == PoseQuality::Adaptive);
        const bool isLive = (quality == PoseQuality::Live);
        const int budget = isPreview ? 1 : (isAdaptive ? std::min(grouped.settings.maxIterations, 4) : grouped.settings.maxIterations);
        bool needFallback = false;

        const int nReg = static_cast<int>(grouped.regions.size());
        out.reconstruction.regions.resize(nReg);
        std::vector<unsigned char> folded(nReg, 0);
        BranchPlan plan;
        plan.build(nReg, detail::LanePool::instance().laneCount());

        detail::parallelFor(static_cast<int>(plan.slices.size()), [&](int si) {
            for (int i = plan.slices[si].begin; i < plan.slices[si].end; ++i) {
                //fast rigid bypass per region so single bone fingers curl cleanly at any angle without shear
                auto refAll = impl->allPosePoints(impl->refReq.regions[i]);
                auto curAll = impl->allPosePoints(grouped.regions[i]);
                Mesh solved;
                bool didRigid = false;
                if (refAll.size() == curAll.size() && !refAll.empty() && std::abs(grouped.regions[i].targetVolume - impl->refReq.regions[i].targetVolume) <= 1e-12) {
                    detail::RigidMotion rm = detail::fitRigidMotion(refAll, curAll);
                    double maxErr = 0.0;
                    for (size_t k = 0; k < refAll.size(); ++k) maxErr = std::max(maxErr, (rm.apply(refAll[k]) - curAll[k]).norm());
                    if (maxErr <= 1e-5) {
                        solved = impl->refRes.regions[i].mesh;
                        for (auto &v : solved.vertices) v = rm.apply(v);
                        for (auto &n : solved.normals) n = rm.rotation * n;
                        didRigid = true;
                    }
                }
                if (!didRigid) {
                    auto refPts = impl->collectSamples(impl->refReq.regions[i]);
                    auto curPts = impl->collectSamples(grouped.regions[i]);
                    Mesh carried = isLive ? impl->motions[i].moveLive(impl->refRes.regions[i].mesh, curPts) : impl->motions[i].carry(impl->refRes.regions[i].mesh, refPts, curPts);
                    if (isLive) {
                        std::vector<Vec3> carriedVerts = carried.vertices;
                        solved = std::move(carried);
                        //measure joint strain on the carried pose before surface clipping so static bone padding never wakes resting limbs
                        impl->liveStresses[i].evaluate(solved);
                        detail::clipSurfaceToBones(solved, grouped.regions[i], grouped.settings.cellSize * 0.1, &impl->boundContacts[i].boneBvhs);
                        detail::SurfaceIndex liveBvh(solved);
                        std::vector<detail::ShellContact> contacts;
                        for (const auto &pt : grouped.regions[i].points) {
                            bool hardPin = pt.tightness >= 1.0 - 1e-6;
                            double sd = liveBvh.empty() ? 0.0 : liveBvh.signedDistance(pt.position);
                            if (pt.tightness <= 1e-6 && !liveBvh.empty() && sd <= 0.0) continue;
                            int best = -1;
                            double bestD2 = std::numeric_limits<double>::infinity();
                            for (int vi = 0; vi < static_cast<int>(solved.vertices.size()); ++vi) {
                                double d2 = (solved.vertices[vi] - pt.position).squaredNorm();
                                if (d2 < bestD2) { bestD2 = d2; best = vi; }
                            }
                            if (best >= 0) {
                                Vec3 n = (best < static_cast<int>(solved.normals.size()) && solved.normals[best].norm() > 1e-9) ? solved.normals[best] : Vec3(0.0, 1.0, 0.0);
                                if (!hardPin && !liveBvh.empty()) {
                                    detail::ClosestHit hit = liveBvh.query(pt.position);
                                    Vec3 outDir = pt.position - hit.pt;
                                    //blend contact normal smoothly across sd=0 so points near the boundary never flip 90 degrees
                                    if (outDir.norm() > 1e-9 && sd > -0.004) {
                                        double w = std::clamp((sd + 0.004) / 0.005, 0.0, 1.0);
                                        Vec3 blended = (1.0 - w) * n + w * outDir.normalized();
                                        if (blended.norm() > 1e-9) n = blended.normalized();
                                    }
                                }
                                contacts.push_back({best, pt.position, n, hardPin});
                            }
                        }
                        detail::advanceLive(solved, impl->liveMetrics[i], contacts, grouped.regions[i].targetVolume, 6, &impl->liveStates[i], &impl->liveStresses[i]);
                        detail::finishSurface(solved, impl->refRes.regions[i].mesh.normals, &impl->liveStates[i]);
                        //smooth non rigid live residual over adjacent frames while resetting automatically on timeline scrubs
                        if (i < impl->prevLiveOffsets.size() && impl->prevLiveOffsets[i].size() == solved.vertices.size() && solved.vertices.size() == carriedVerts.size()) {
                            double maxJump = 0.0;
                            for (size_t vi = 0; vi < solved.vertices.size(); ++vi) {
                                Vec3 curOff = solved.vertices[vi] - carriedVerts[vi];
                                maxJump = std::max(maxJump, (curOff - impl->prevLiveOffsets[i][vi]).norm());
                            }
                            if (maxJump < 0.04) {
                                for (size_t vi = 0; vi < solved.vertices.size(); ++vi) {
                                    Vec3 curOff = solved.vertices[vi] - carriedVerts[vi];
                                    Vec3 dampOff = 0.65 * curOff + 0.35 * impl->prevLiveOffsets[i][vi];
                                    solved.vertices[vi] = carriedVerts[vi] + dampOff;
                                }
                                detail::clipSurfaceToBones(solved, grouped.regions[i], grouped.settings.cellSize * 0.1, &impl->boundContacts[i].boneBvhs);
                            }
                        }
                        if (i < impl->prevLiveOffsets.size() && solved.vertices.size() == carriedVerts.size()) {
                            impl->prevLiveOffsets[i].resize(solved.vertices.size());
                            for (size_t vi = 0; vi < solved.vertices.size(); ++vi) impl->prevLiveOffsets[i][vi] = solved.vertices[vi] - carriedVerts[vi];
                        }
                    } else {
                        if (isAdaptive) detail::clipSurfaceToBones(carried, grouped.regions[i], grouped.settings.cellSize * 0.15, &impl->boundContacts[i].boneBvhs);
                        solved = detail::solveVolumeShell(grouped.regions[i], carried, grouped.regions[i].targetVolume, budget, {}, false, 0.0, grouped.settings.volume, grouped.settings.stressReference);
                        if (isAdaptive) {
                            std::vector<detail::ShellContact> localContacts;
                            detail::projectLocalContacts(solved, localContacts, grouped.regions[i].targetVolume, 4);
                        }
                    }
                }
                if (!isPreview && !isLive && !detail::checkMesh(solved).ok) folded[i] = 1;
                RegionResult rr;
                rr.id = grouped.regions[i].id;
                rr.volume = enclosedVolume(solved);
                rr.residuals.meshValid = !folded[i];
                rr.mesh = std::move(solved);
                out.reconstruction.regions[i] = std::move(rr);
            }
        });
        for (unsigned char f : folded) {
            if (f) needFallback = true;
        }

        if (needFallback) {
            out.reconstruction = reconstruct(req);
            out.pass = PosePass::Fallback;
            out.fallbackReason = "carried mesh folded, rebuilt from scratch";
        } else {
            if (out.reconstruction.regions.size() == 1) out.reconstruction.exterior = out.reconstruction.regions[0].mesh;
            out.pass = isLive ? PosePass::Live : (isPreview ? PosePass::Preview : (isAdaptive ? PosePass::Adaptive : PosePass::Full));
            out.displayOnly = isPreview || isLive;
        }

        if (out.reconstruction.ok()) {
            impl->lastReq = std::move(grouped);
            if (!out.displayOnly) impl->lastRes = out.reconstruction;
            impl->lastSettled = !out.displayOnly;
        }
        return out;
    }

    out.reconstruction = reconstruct(req);
    out.pass = PosePass::Initial;
    if (out.reconstruction.ok()) {
        impl->refReq = std::move(grouped);
        impl->refRes = out.reconstruction;
        impl->lastReq = impl->refReq;
        impl->lastRes = out.reconstruction;
        impl->lastSettled = true;
        impl->bindMotions();
        impl->hasRef = true;
    }
    return out;
}

//solve regions without duplicating exterior mesh copy when caller runs wrapSkin right after
PoseResult PoseSolver::solveRegion(const ReconstructionRequest &req, PoseQuality quality) {
    PoseResult out = solve(req, quality);
    out.reconstruction.exterior = {};
    return out;
}

}
