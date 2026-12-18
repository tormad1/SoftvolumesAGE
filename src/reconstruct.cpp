#include "internal.hpp"
#include "grid_budget.hpp"
#include "lanes.hpp"
#include "reconstruction/solid_support.hpp"
#include <softvolume/couplings.hpp>
#include <softvolume/solve_frame.hpp>

#include <algorithm>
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

//seed a smooth volume matched fusiform span across bone attachment dots without splitting branches apart
Mesh seedDotSpan(const Region &reg, double cs) {
    std::vector<Vec3> anchors;
    anchors.reserve(reg.bones.size());
    for (const auto &bn : reg.bones) {
        if (!bn.mesh.vertices.empty()) anchors.push_back(bn.mesh.vertices.front());
    }
    if (anchors.size() < 2) return {};

    std::vector<Vec3> spine;
    if (anchors.size() == 2) {
        Vec3 p0 = anchors[0];
        Vec3 p2 = anchors[1];
        Vec3 chord = p2 - p0;
        double chordLen = chord.norm();
        if (chordLen <= 1e-6) return detail::extractDotCentered(0.5 * (p0 + p2), std::max(cs * 2.0, std::cbrt((3.0 * reg.targetVolume) / (4.0 * 3.141592653589793))), cs);
        Vec3 dir = chord / chordLen;
        Vec3 perpAcc = Vec3::Zero();
        double wAcc = 0.0;
        for (const auto &pt : reg.points) {
            if (pt.tightness <= 0.05) continue;
            if ((pt.position - p0).norm() < cs * 1.5 || (pt.position - p2).norm() < cs * 1.5) continue;
            double proj = std::clamp((pt.position - p0).dot(dir), 0.0, chordLen);
            Vec3 onChord = p0 + proj * dir;
            perpAcc += pt.tightness * (pt.position - onChord);
            wAcc += pt.tightness;
        }
        //offset Bezier control smoothly with shaping pull without overshooting past pulled points
        Vec3 p1 = 0.5 * (p0 + p2);
        if (wAcc > 1e-9) p1 += (0.65 / wAcc) * perpAcc;
        const int nSteps = 16;
        spine.reserve(nSteps + 1);
        for (int i = 0; i <= nSteps; ++i) {
            double u = static_cast<double>(i) / nSteps;
            double omu = 1.0 - u;
            spine.push_back((omu * omu) * p0 + (2.0 * omu * u) * p1 + (u * u) * p2);
        }
    } else {
        spine = anchors;
    }

    double totalLen = 0.0;
    for (size_t i = 0; i + 1 < spine.size(); ++i) totalLen += (spine[i + 1] - spine[i]).norm();
    if (totalLen <= 1e-6) return detail::extractDotCentered(spine.front(), std::max(cs * 2.0, 1e-4), cs);

    double rAvg = reg.targetVolume > 0.0 ? std::sqrt(reg.targetVolume / (3.141592653589793 * totalLen)) : cs * 1.5;
    double rMid = std::max(cs * 1.15, 1.32 * rAvg);
    double rEnd = std::clamp(0.30 * rMid, cs * 0.75, 0.75 * rMid);

    std::vector<double> spineRad(spine.size(), rEnd);
    double accum = 0.0;
    for (size_t i = 0; i < spine.size(); ++i) {
        if (i > 0) accum += (spine[i] - spine[i - 1]).norm();
        double u = std::clamp(accum / totalLen, 0.0, 1.0);
        double lobe = std::pow(std::sin(3.141592653589793 * u), 0.85);
        spineRad[i] = rEnd + (rMid - rEnd) * lobe;
    }

    //join pulled points back to the spine so they stay part of the same seed
    struct CtrlCap { Vec3 a; Vec3 b; double r; };
    std::vector<CtrlCap> caps;
    double capRad = std::clamp(0.45 * rMid, cs * 0.75, rMid);
    for (const auto &pt : reg.points) {
        if (pt.tightness <= 1e-6) continue;
        Vec3 bestS = spine.front();
        double bestD2 = 1e30;
        for (size_t i = 0; i + 1 < spine.size(); ++i) {
            Vec3 ab = spine[i + 1] - spine[i];
            double l2 = ab.squaredNorm();
            double t = l2 > 1e-18 ? std::clamp((pt.position - spine[i]).dot(ab) / l2, 0.0, 1.0) : 0.0;
            Vec3 cand = spine[i] + t * ab;
            double d2 = (pt.position - cand).squaredNorm();
            if (d2 < bestD2) { bestD2 = d2; bestS = cand; }
        }
        if (bestD2 > (0.35 * rMid) * (0.35 * rMid)) caps.push_back({bestS, pt.position, capRad});
    }

    Vec3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
    auto grow = [&](const Vec3 &v) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); };
    for (const auto &s : spine) grow(s);
    for (const auto &pt : reg.points) grow(pt.position);
    double pad = rMid + cs * 3.0;
    lo.array() -= pad;
    hi.array() += pad;
    Vec3 szD = ((hi - lo) / cs).array().ceil() + 3.0;
    detail::requireGrid("Dot span seed", szD, cs);

    Mesh bestMesh;
    for (int phase = 0; phase < 4; ++phase) {
        detail::Grid g;
        g.cell = cs;
        g.origin = lo + detail::gridPhaseOffset(phase, cs);
        g.size = szD.cast<int>();
        g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

        detail::parallelFor(g.size.z(), [&](int z) {
            for (int y = 0; y < g.size.y(); ++y) {
                for (int x = 0; x < g.size.x(); ++x) {
                    Vec3 p = g.point(x, y, z);
                    double d = 1e30;
                    for (size_t i = 0; i + 1 < spine.size(); ++i) {
                        Vec3 ab = spine[i + 1] - spine[i];
                        double l2 = ab.squaredNorm();
                        double t = l2 > 1e-18 ? std::clamp((p - spine[i]).dot(ab) / l2, 0.0, 1.0) : 0.0;
                        double r = spineRad[i] * (1.0 - t) + spineRad[i + 1] * t;
                        d = std::min(d, (p - (spine[i] + t * ab)).norm() - r);
                    }
                    for (const auto &c : caps) d = std::min(d, detail::pointSegmentDist(p, c.a, c.b) - c.r);
                    g.values[g.index(x, y, z)] = d;
                }
            }
        });

        detail::hintExterior(g, reg.facingPoints, cs * 0.75);
        detail::fillInterior(g);
        detail::smoothGrid(g, cs < 0.02 ? 2 : 1);
        detail::disambiguateGrid(g, 0.0);
        Mesh m = detail::extractSurfaceNets(g, 0.0);
        detail::relaxMesh(m, 3, 0.3);
        if (detail::checkMesh(m).ok) return m;
        if (bestMesh.faces.empty()) bestMesh = std::move(m);
    }
    return bestMesh;
}

//build a rough bounding capsule grid around bones and points to seed surface nets
Mesh seedFromGrid(const Region &reg, double cs, const std::vector<detail::SeamSegment> &seams = {}) {
    if (reg.bones.size() == 1 && reg.bones[0].isDot() && reg.points.empty() && !reg.bones[0].mesh.vertices.empty()) {
        double rad = reg.targetVolume > 0.0 ? std::cbrt((3.0 * reg.targetVolume) / (4.0 * 3.141592653589793)) : std::max(cs * 2.0, 1e-4);
        return detail::extractDotCentered(reg.bones[0].mesh.vertices.front(), rad, cs);
    }
    bool allDotSpan = !reg.modular && seams.empty() && reg.bones.size() >= 2 && std::all_of(reg.bones.begin(), reg.bones.end(), [](const Bone &b) { return b.isDot() && !b.mesh.vertices.empty(); });
    if (allDotSpan) {
        Mesh span = seedDotSpan(reg, cs);
        if (!span.faces.empty()) return span;
    }

    Vec3 lo(1e30, 1e30, 1e30);
    Vec3 hi(-1e30, -1e30, -1e30);
    auto grow = [&](const Vec3 &v) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); };

    double rad = std::max(cs * 1.5, 1e-4);
    std::vector<detail::SurfaceIndex> boneBvhs;
    double boneVol = 0.0;
    double boneArea = 0.0;
    for (const auto &bn : reg.bones) {
        for (const auto &v : bn.mesh.vertices) grow(v);
        boneBvhs.emplace_back(bn.isDot() ? Mesh{} : bn.mesh);
        if (!bn.isDot() && !bn.mesh.faces.empty()) {
            boneVol += enclosedVolume(bn.mesh);
            for (const auto &f : bn.mesh.faces) boneArea += 0.5 * (bn.mesh.vertices[f[1]] - bn.mesh.vertices[f[0]]).cross(bn.mesh.vertices[f[2]] - bn.mesh.vertices[f[0]]).norm();
        }
    }
    double estThick = boneArea > 1e-6 && reg.targetVolume > boneVol ? (reg.targetVolume - boneVol) / boneArea : rad;
    double coverTol = std::max(rad * 0.85, 0.75 * estThick);
    std::vector<Vec3> seedPts;
    for (const auto &pt : reg.points) {
        bool covered = false;
        if (pt.tightness <= 1e-6) {
            for (size_t bi = 0; bi < reg.bones.size(); ++bi) {
                double bd = reg.bones[bi].isDot() ? (pt.position - reg.bones[bi].mesh.vertices[0]).norm() : boneBvhs[bi].signedDistance(pt.position);
                if (bd <= coverTol) { covered = true; break; }
            }
        }
        if (!covered) {
            grow(pt.position);
            seedPts.push_back(pt.position);
        }
    }

    double pad = rad + cs * 3.0;
    lo.array() -= pad;
    hi.array() += pad;

    Vec3 szD = ((hi - lo) / cs).array().ceil() + 3.0;
    detail::requireGrid("Region seed", szD, cs);

    Mesh bestMesh;
    //try 4 half cell origin phases so unlucky saddle hits can resolve without refining the grid
    for (int phase = 0; phase < 4; ++phase) {
        detail::Grid g;
        if (reg.bones.size() > 1) {
            detail::BranchSamples bs;
            g = detail::sampleAssembly(reg, seams, cs, phase, &bs);
            detail::separateBranches(g, bs, seams, cs);
            detail::seedControlSpans(g, reg, cs);
        } else {
            g.cell = cs;
            g.origin = lo + detail::gridPhaseOffset(phase, cs);
            g.size = szD.cast<int>();
            g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

            detail::parallelFor(g.size.z(), [&](int z) {
                for (int y = 0; y < g.size.y(); ++y) {
                    for (int x = 0; x < g.size.x(); ++x) {
                        Vec3 p = g.point(x, y, z);
                        double d = 1e30;
                        for (size_t bi = 0; bi < reg.bones.size(); ++bi) {
                            const auto &bn = reg.bones[bi];
                            double bd = bn.isDot() ? (p - bn.mesh.vertices[0]).norm() - rad : boneBvhs[bi].signedDistance(p) - rad;
                            d = std::min(d, bd);
                        }
                        for (const auto &sp : seedPts) d = std::min(d, (p - sp).norm() - rad);
                        g.values[g.index(x, y, z)] = d;
                    }
                }
            });
        }

        detail::hintExterior(g, reg.facingPoints, cs * 0.75);
        detail::fillInterior(g);
        detail::smoothGrid(g, cs < 0.02 ? 2 : 1);
        detail::disambiguateGrid(g, 0.0);
        Mesh m = detail::extractSurfaceNets(g, 0.0);
        detail::relaxMesh(m, 3, 0.3);
        //accept first valid seed mesh so multi bone loops like radius and ulna skip redundant phases
        if (detail::checkMesh(m).ok) return m;
        if (bestMesh.faces.empty()) bestMesh = std::move(m);
    }
    return bestMesh;
}

//measure how well the fitted shell obeys mesh validity, volume target, pins, and loose point enclosure
ConstraintResiduals measureRegion(const Region &reg, const Mesh &m, std::vector<Diagnostic> &diags) {
    ConstraintResiduals cr;
    detail::SurfaceIndex bvh;
    detail::MeshCheck chk = detail::checkAndIndex(m, bvh);
    cr.meshValid = chk.ok;
    if (chk.ok) detail::rememberPose(m, bvh);
    else diags.push_back({"invalid_mesh", chk.why, reg.id, 0, true});

    double vol = enclosedVolume(m);
    if (reg.targetVolume > 0.0) cr.volumeError = std::abs(vol - reg.targetVolume) / reg.targetVolume;
    if (cr.volumeError > 0.02) diags.push_back({"volume_mismatch", "fitted volume missed target by more than 2 percent", reg.id, 0, false});

    if (!bvh.empty()) {
        for (const auto &pt : reg.points) {
            double sd = bvh.signedDistance(pt.position);
            if (pt.tightness >= 1.0 - 1e-6) {
                cr.maxPinError = std::max(cr.maxPinError, std::abs(sd));
            } else if (sd > 0.0) {
                cr.maxOutsidePoint = std::max(cr.maxOutsidePoint, sd);
            }
        }
        auto exposed = detail::exposedBonePoints(reg, bvh, 1e-4);
        for (const auto &ep : exposed) cr.maxBoneExposure = std::max(cr.maxBoneExposure, ep.depth);

        //sample along guide links to make sure the shell actually covers bridge spans
        detail::GuideSurface gs(reg);
        for (const auto &seg : gs.links) {
            for (int k = 1; k < 4; ++k) {
                Vec3 sample = seg.first + (0.25 * k) * seg.second;
                double sd = bvh.signedDistance(sample);
                if (sd > 0.0) cr.maxOutsidePoint = std::max(cr.maxOutsidePoint, sd);
            }
        }
    }
    if (cr.maxPinError > 1e-2) diags.push_back({"pin_miss", "hard pin point missed shell surface", reg.id, 0, false});
    if (cr.maxOutsidePoint > 1e-2) diags.push_back({"point_outside", "loose control point sits outside shell", reg.id, 0, false});
    if (cr.maxBoneExposure > 1e-3) diags.push_back({"bone_exposed", "bone vertex pokes outside flesh shell", reg.id, 0, false});
    return cr;
}

//shrink cell size proportionally for small regions like fingers while keeping large limbs coarse
double regionCell(const Region &reg, double cfgCs) {
    if (reg.targetVolume <= 0.0) return cfgCs;
    double charLen = std::cbrt(reg.targetVolume);
    return std::min(cfgCs, std::max(0.40 * cfgCs, 0.14 * charLen));
}

//fit one region and refit with extra bone support contacts if bones poke out
RegionResult fitRegion(const Region &reg, const SolverSettings &cfg, std::vector<Diagnostic> &diags, const std::vector<detail::SeamSegment> &seams = {}) {
    RegionResult rr;
    rr.id = reg.id;
    Mesh m;
    if (useBareBone(reg, m)) {
        rr.volume = enclosedVolume(m);
        rr.residuals = measureRegion(reg, m, diags);
        rr.mesh = std::move(m);
        return rr;
    }

    double regCs = regionCell(reg, cfg.cellSize);
    Mesh seed;
    if (reg.bones.size() == 1 && !reg.bones[0].isDot()) seed = detail::inflateBoneSeed(reg.bones[0], reg.targetVolume, regCs);
    if (seed.faces.empty()) seed = seedFromGrid(reg, regCs, seams);

    std::vector<Vec3> supportPts;
    ConstraintResiduals cr;
    std::vector<Diagnostic> lastDiags;
    Mesh bestM;
    ConstraintResiduals bestCr;
    std::vector<Diagnostic> bestDiags;
    auto betterFit = [](const ConstraintResiduals &cand, const ConstraintResiduals &best) {
        if (cand.meshValid != best.meshValid) return cand.meshValid;
        auto residualSum = [](const ConstraintResiduals &r) { return r.maxBoneExposure + r.maxPinError + r.maxOutsidePoint + r.volumeError; };
        if (!cand.meshValid) return residualSum(cand) < residualSum(best);
        bool candVolOk = cand.volumeError <= 0.05;
        bool bestVolOk = best.volumeError <= 0.05;
        if (candVolOk != bestVolOk) return candVolOk;
        if (!candVolOk) return cand.volumeError < best.volumeError;
        double candMax = std::max({cand.maxBoneExposure, cand.maxPinError, cand.maxOutsidePoint}) + cand.volumeError;
        double bestMax = std::max({best.maxBoneExposure, best.maxPinError, best.maxOutsidePoint}) + best.volumeError;
        return candMax < bestMax;
    };
    auto keepBest = [&]() {
        if (bestM.faces.empty() || betterFit(cr, bestCr)) {
            bestM = m;
            bestCr = cr;
            bestDiags = lastDiags;
        }
    };

    FitWork work;
    auto runPasses = [&](const Mesh &curSeed, bool softenPins, double cs, StressReference stressRef) {
        Mesh passBestM;
        ConstraintResiduals passBestCr;
        std::vector<Diagnostic> passBestDiags;
        for (int pass = 0; pass < 4; ++pass) {
            work.passes++;
            lastDiags.clear();
            m = detail::solveVolumeShell(reg, curSeed, reg.targetVolume, cfg.maxIterations, supportPts, softenPins, cs * 1.5, cfg.volume, stressRef);
            cr = measureRegion(reg, m, lastDiags);
            if (passBestM.faces.empty() || betterFit(cr, passBestCr)) {
                passBestM = m;
                passBestCr = cr;
                passBestDiags = lastDiags;
            } else if (!cr.meshValid && passBestCr.meshValid && passBestCr.volumeError <= 0.05) {
                //do not overwrite a valid volume matched shell if extra support pushes fold a crease
                break;
            }
            if (cr.meshValid && cr.volumeError <= 0.05 && cr.maxBoneExposure <= 1e-3) break;

            detail::SurfaceIndex bvh(m);
            auto exposed = detail::exposedBonePoints(reg, bvh, 1e-4);
            if (exposed.empty()) break;

            //sort deepest exposed bone points first, dedupe nearby ones, and cap per pass
            std::sort(exposed.begin(), exposed.end(), [](const detail::ExposedPoint &a, const detail::ExposedPoint &b) { return a.depth > b.depth; });
            double minGap2 = (0.5 * cs) * (0.5 * cs);
            int added = 0;
            for (const auto &ep : exposed) {
                if (added >= 24) break;
                bool dup = false;
                for (const auto &old : supportPts) {
                    if ((old - ep.pt).squaredNorm() < minGap2) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) {
                    supportPts.push_back(ep.pt);
                    added++;
                }
            }
            if (added == 0) break;
        }
        if (!passBestM.faces.empty()) {
            m = std::move(passBestM);
            cr = passBestCr;
            lastDiags = std::move(passBestDiags);
        }
        keepBest();
    };

    runPasses(seed, false, regCs, cfg.stressReference);

    //if 2 hard pins sat too close and folded the mesh or missed, retry with nearby pins softened
    if ((!bestCr.meshValid || bestCr.maxPinError > 1e-2) && detail::hasClosePins(reg, regCs * 1.5)) {
        work.retries++;
        work.lastRetry = FitRetry::ClosePins;
        runPasses(seed, true, regCs, cfg.stressReference);
    }

    //fallback to rest shape preservation on seed if curvature smoothing folded a bent crease or lost volume
    if ((!bestCr.meshValid || bestCr.volumeError > 0.05) && cfg.stressReference == StressReference::Surface && !seed.faces.empty()) {
        supportPts.clear();
        work.retries++;
        runPasses(seed, false, regCs, StressReference::Displacement);
    }

    Mesh fineSeed;
    //if mesh still folds, loses volume or pins miss, try half cell size grid once within grid memory budget
    if (!bestCr.meshValid || bestCr.volumeError > 0.05 || bestCr.maxPinError > 1e-2 || bestCr.maxOutsidePoint > 1e-2) {
        double fineCs = 0.5 * regCs;
        try {
            fineSeed = seedFromGrid(reg, fineCs, seams);
            if (!fineSeed.faces.empty()) {
                work.retries++;
                work.lastRetry = FitRetry::FinerGrid;
                supportPts.clear();
                runPasses(fineSeed, false, fineCs, cfg.stressReference);
            }
        } catch (const std::length_error &) {
            lastDiags.push_back({"grid_budget_retry", "finer grid retry skipped because it exceeded memory budget", reg.id, 0, false});
        }
    }

    //retry a folded fine fit without pulling the shell away from its rest shape
    if ((!bestCr.meshValid || bestCr.volumeError > 0.05) && cfg.stressReference == StressReference::Surface && !fineSeed.faces.empty()) {
        supportPts.clear();
        work.retries++;
        runPasses(fineSeed, false, 0.5 * regCs, StressReference::Displacement);
    }

    //last resort if grid pinched a narrow joint gap: try slightly coarser voxel step preserving rest seed
    if (!bestCr.meshValid || bestCr.volumeError > 0.05) {
        try {
            double coarseCs = 1.25 * regCs;
            Mesh coarseSeed = seedFromGrid(reg, coarseCs, seams);
            if (!coarseSeed.faces.empty()) {
                supportPts.clear();
                work.retries++;
                runPasses(coarseSeed, false, coarseCs, StressReference::Displacement);
            }
        } catch (const std::length_error &) {
        }
    }

    if (!bestM.faces.empty()) {
        m = std::move(bestM);
        cr = bestCr;
        lastDiags = std::move(bestDiags);
    }

    if (cfg.settleIterations > 0 && (!cr.meshValid || cr.maxPinError > 1e-3 || cr.volumeError > 0.01)) {
        SettlingResult sr = resumeFit(reg, m, cfg);
        if (sr.residuals.meshValid || !cr.meshValid) {
            m = std::move(sr.mesh);
            cr = sr.residuals;
            lastDiags.clear();
            cr = measureRegion(reg, m, lastDiags);
        }
    }

    diags.insert(diags.end(), lastDiags.begin(), lastDiags.end());
    rr.volume = enclosedVolume(m);
    rr.residuals = cr;
    rr.work = work;
    rr.mesh = std::move(m);
    return rr;
}

void appendMesh(Mesh &dst, const Mesh &src) {
    int base = static_cast<int>(dst.vertices.size());
    dst.vertices.insert(dst.vertices.end(), src.vertices.begin(), src.vertices.end());
    dst.normals.insert(dst.normals.end(), src.normals.begin(), src.normals.end());
    for (const auto &f : src.faces) dst.faces.emplace_back(f[0] + base, f[1] + base, f[2] + base);
}

//capsule segment distance used to bridge joined regions in early exterior union
//https://en.wikipedia.org/wiki/Capsule_(geometry)
struct CapsuleBridge {
    Vec3 a = Vec3::Zero();
    Vec3 b = Vec3::Zero();
    double rad = 0.05;

    double dist(const Vec3 &p) const {
        Vec3 ab = b - a;
        double len2 = ab.squaredNorm();
        double t = len2 > 1e-18 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
        return (p - (a + t * ab)).norm() - rad;
    }
};

//early exterior assembly combining regions with explicit joins or auto joint bridges
//note: autoJoinBones welds nearby fingers together into a mitten, prob gonna scrap auto joining (issue 10)
void buildExterior(const ReconstructionRequest &req, ReconstructionResult &res) {
    if (res.regions.empty()) return;
    if (res.regions.size() == 1) {
        res.exterior = res.regions[0].mesh;
        return;
    }

    std::vector<CapsuleBridge> bridges;
    auto findPointPos = [&](Id id, Vec3 &out) -> bool {
        for (const auto &reg : req.regions) {
            for (const auto &pt : reg.points) {
                if (pt.id == id) {
                    out = pt.position;
                    return true;
                }
            }
        }
        return false;
    };

    for (const auto &j : req.joins) {
        Vec3 a, b;
        if (findPointPos(j.first, a) && findPointPos(j.second, b)) bridges.push_back({a, b, std::max(j.radius, 1e-4)});
    }

    if (bridges.empty()) {
        for (const auto &rr : res.regions) appendMesh(res.exterior, rr.mesh);
        bool anyModular = false;
        for (const auto &reg : req.regions) {
            if (reg.modular) anyModular = true;
        }
        if (anyModular && detail::SurfaceIndex(res.exterior).intersectsSelf()) {
            res.diagnostics.push_back({"module_contact", "independent modular flesh volumes overlap while keeping separate volume targets", 0, 0, false});
        }
        return;
    }

    //voxel union of all region shells + capsule bridges
    Vec3 lo(1e30, 1e30, 1e30);
    Vec3 hi(-1e30, -1e30, -1e30);
    std::vector<detail::SurfaceIndex> bvhs;
    for (const auto &rr : res.regions) {
        for (const auto &v : rr.mesh.vertices) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); }
        bvhs.emplace_back(rr.mesh);
    }
    double cs = req.settings.cellSize;
    lo.array() -= cs * 3.0;
    hi.array() += cs * 3.0;

    Vec3 szD = ((hi - lo) / cs).array().ceil() + 2.0;
    detail::requireGrid("Joined exterior", szD, cs);
    detail::Grid g;
    g.cell = cs;
    g.origin = lo;
    g.size = szD.cast<int>();
    g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

    for (int z = 0; z < g.size.z(); ++z) {
        for (int y = 0; y < g.size.y(); ++y) {
            for (int x = 0; x < g.size.x(); ++x) {
                Vec3 p = g.point(x, y, z);
                double d = 1e30;
                for (const auto &bvh : bvhs) d = std::min(d, bvh.signedDistance(p));
                for (const auto &br : bridges) d = std::min(d, br.dist(p));
                g.values[g.index(x, y, z)] = d;
            }
        }
    }

    detail::fillInterior(g);
    detail::disambiguateGrid(g, 0.0);
    res.exterior = detail::extractSurfaceNets(g, 0.0);
    detail::relaxMesh(res.exterior, 2, 0.25);
}

}

ReconstructionResult reconstruct(const ReconstructionRequest &request) {
    ReconstructionResult res;
    res.diagnostics = validate(request);
    if (!res.ok()) return res;

    CouplingLayout layout = resolveCouplings(request);
    res.diagnostics.insert(res.diagnostics.end(), layout.diagnostics.begin(), layout.diagnostics.end());
    if (!res.ok()) return res;

    const int nGrp = static_cast<int>(layout.groups.size());
    res.regions.resize(nGrp);
    std::vector<std::vector<Diagnostic>> grpDiags(nGrp);
    detail::parallelFor(nGrp, [&](int gi) {
        const auto &grp = layout.groups[gi];
        if (grp.maxAliasGap > 1e-3) {
            grpDiags[gi].push_back({"coupling_alias_gap", "coupled control points did not coincide, averaged their positions", grp.assembled.id, 0, false});
        }
        std::vector<detail::SeamSegment> seams;
        seams.reserve(grp.seams.size());
        for (const auto &sp : grp.seams) seams.push_back({sp.first, sp.second});
        res.regions[gi] = fitRegion(grp.assembled, request.settings, grpDiags[gi], seams);
    });
    for (const auto &gd : grpDiags) res.diagnostics.insert(res.diagnostics.end(), gd.begin(), gd.end());
    buildExterior(request, res);
    return res;
}

//continue settling an existing shell mesh without rebuilding the voxel seed from scratch
SettlingResult resumeFit(const Region &reg, const Mesh &startMesh, const SolverSettings &settings) {
    SettlingResult out;
    out.mesh = startMesh;
    if (out.mesh.vertices.empty() || out.mesh.faces.empty()) return out;

    int extraIters = settings.settleIterations > 0 ? settings.settleIterations : settings.maxIterations;
    int chunk = std::max(4, std::min(extraIters, 16));
    std::vector<Vec3> supportPts;
    std::vector<Diagnostic> scratch;

    while (out.iterationsRun < extraIters) {
        int step = std::min(chunk, extraIters - out.iterationsRun);
        out.mesh = detail::solveVolumeShell(reg, out.mesh, reg.targetVolume, step, supportPts, false, settings.cellSize * 1.5);
        out.iterationsRun += step;
        scratch.clear();
        out.residuals = measureRegion(reg, out.mesh, scratch);

        if (out.residuals.meshValid && out.residuals.maxPinError <= 1e-3 && out.residuals.maxBoneExposure <= 1e-3 && out.residuals.volumeError <= 0.01) {
            out.converged = true;
            break;
        }
        detail::SurfaceIndex bvh(out.mesh);
        auto exposed = detail::exposedBonePoints(reg, bvh, 1e-4);
        int added = 0;
        for (const auto &ep : exposed) {
            if (added >= 16) break;
            supportPts.push_back(ep.pt);
            added++;
        }
    }
    return out;
}

//solve in local frame coordinates then map output meshes and volumes back to world space
ReconstructionResult reconstructInFrame(const ReconstructionRequest &req, const SolveFrame &frame) {
    ReconstructionResult res;
    if (!frame.valid()) {
        res.diagnostics.push_back({"bad_frame", "SolveFrame is not finite or rotation is not orthonormal", 0, 0, true});
        return res;
    }

    const double s = frame.scale;
    const double s3 = s * s * s;
    ReconstructionRequest local = req;
    local.settings.cellSize *= s;
    for (auto &j : local.joins) j.radius *= s;
    for (auto &reg : local.regions) {
        reg.targetVolume *= s3;
        for (auto &bn : reg.bones) {
            for (auto &v : bn.mesh.vertices) v = frame.toLocal(v);
            bn.mesh.normals.clear();
        }
        for (auto &pt : reg.points) pt.position = frame.toLocal(pt.position);
        for (auto &fp : reg.facingPoints) fp = frame.toLocal(fp);
    }

    res = reconstruct(local);
    auto mapMesh = [&](Mesh &m) {
        for (auto &v : m.vertices) v = frame.toWorld(v);
        //fixed forgotten normal rotation when mapping local meshes back to world frame
        for (auto &n : m.normals) n = frame.rotation * n;
    };
    for (auto &rr : res.regions) {
        mapMesh(rr.mesh);
        rr.volume /= s3;
        rr.residuals.maxPinError /= s;
        rr.residuals.maxOutsidePoint /= s;
        rr.residuals.maxBoneExposure /= s;
    }
    mapMesh(res.exterior);
    return res;
}

}
