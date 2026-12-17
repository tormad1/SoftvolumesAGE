#include <softvolume/couplings.hpp>
#include "internal.hpp"
#include "grid_budget.hpp"
#include "lanes.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <unordered_map>

namespace softvolume {
namespace {

//disjoint set union (union find) with path compression for grouping coupled points and regions
//https://en.wikipedia.org/wiki/Disjoint-set_data_structure
struct Dsu {
    std::vector<int> parent;

    explicit Dsu(int n) : parent(n) { std::iota(parent.begin(), parent.end(), 0); }

    int find(int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    void unite(int a, int b) {
        int ra = find(a);
        int rb = find(b);
        if (ra != rb) parent[rb] = ra;
    }
};

}

CouplingLayout resolveCouplings(const ReconstructionRequest &req) {
    CouplingLayout out;
    const int nReg = static_cast<int>(req.regions.size());
    if (nReg == 0) return out;

    //map every control point id to its region index and local point index
    struct PtRef {
        int regIdx = -1;
        int ptIdx = -1;
    };
    std::unordered_map<Id, PtRef> ptMap;
    struct GuideCache {
        std::vector<Id> regionIds;
        std::vector<std::unique_ptr<detail::GuideSurface>> surfaces;
    };
    static thread_local GuideCache guideCache;
    if (guideCache.regionIds.size() != static_cast<size_t>(nReg)) {
        guideCache.regionIds.assign(nReg, 0);
        guideCache.surfaces.clear();
        guideCache.surfaces.resize(nReg);
    }
    std::vector<unsigned char> guideSynced(nReg, 0);
    auto guideFor = [&](int ri) -> detail::GuideSurface & {
        const Region &reg = req.regions[ri];
        if (guideCache.regionIds[ri] != reg.id) {
            guideCache.regionIds[ri] = reg.id;
            guideCache.surfaces[ri].reset();
        }
        auto &surface = guideCache.surfaces[ri];
        if (!surface) surface = std::make_unique<detail::GuideSurface>(reg);
        else if (!guideSynced[ri]) {
            if (!surface->sync(reg)) surface = std::make_unique<detail::GuideSurface>(reg);
        }
        guideSynced[ri] = 1;
        return *surface;
    };
    for (int ri = 0; ri < nReg; ++ri) {
        for (int pi = 0; pi < static_cast<int>(req.regions[ri].points.size()); ++pi) {
            ptMap[req.regions[ri].points[pi].id] = {ri, pi};
        }
    }

    Dsu regDsu(nReg);
    std::vector<std::pair<Id, Id>> validCouplings;
    for (const auto &c : req.couplings) {
        auto itA = ptMap.find(c.first);
        auto itB = ptMap.find(c.second);
        if (itA == ptMap.end() || itB == ptMap.end()) {
            out.diagnostics.push_back({"bad_coupling", "coupling references missing control point id", 0, c.first, true});
            continue;
        }
        regDsu.unite(itA->second.regIdx, itB->second.regIdx);
        validCouplings.emplace_back(c.first, c.second);
    }

    //collect region indices per connected component
    std::unordered_map<int, std::vector<int>> compMap;
    std::vector<int> roots;
    for (int ri = 0; ri < nReg; ++ri) {
        int r = regDsu.find(ri);
        if (!compMap.count(r)) roots.push_back(r);
        compMap[r].push_back(ri);
    }

    for (int r : roots) {
        CoupledGroup grp;
        grp.regionIndices = compMap[r];
        //sort regions by id so assembled group id and point averaging stay deterministic
        std::sort(grp.regionIndices.begin(), grp.regionIndices.end(), [&](int a, int b) { return req.regions[a].id < req.regions[b].id; });
        Region &asmReg = grp.assembled;
        asmReg.id = req.regions[grp.regionIndices.front()].id;

        std::vector<ControlPoint> allPts;
        std::unordered_map<Id, int> localIdx;
        for (int ri : grp.regionIndices) {
            const Region &src = req.regions[ri];
            asmReg.targetVolume += src.targetVolume;
            asmReg.modular = asmReg.modular || src.modular;
            for (const auto &bn : src.bones) asmReg.bones.push_back(bn);
            for (const auto &fp : src.facingPoints) asmReg.facingPoints.push_back(fp);
            for (const auto &pt : src.points) {
                localIdx[pt.id] = static_cast<int>(allPts.size());
                allPts.push_back(pt);
            }
            for (const auto &g : src.guides) asmReg.guides.push_back(g);
        }

        //group coupled aliases inside this component so coupled points share an averaged target
        Dsu ptDsu(static_cast<int>(allPts.size()));
        for (const auto &vc : validCouplings) {
            if (vc.first == vc.second) {
                out.diagnostics.push_back({"self_coupling", "coupling links a point id to itself", asmReg.id, vc.first, false});
                continue;
            }
            auto ia = localIdx.find(vc.first);
            auto ib = localIdx.find(vc.second);
            if (ia != localIdx.end() && ib != localIdx.end()) ptDsu.unite(ia->second, ib->second);
        }

        //guard against combined targetVolume overflowing double or sitting below solid bone sum
        if (!std::isfinite(asmReg.targetVolume)) {
            out.diagnostics.push_back({"coupled_volume_overflow", "summed targetVolume across coupled group overflowed", asmReg.id, 0, true});
        } else if (asmReg.targetVolume > 0.0) {
            double boneVol = 0.0;
            for (const auto &bn : asmReg.bones) {
                if (!bn.isDot() && !bn.mesh.faces.empty()) boneVol += enclosedVolume(bn.mesh);
            }
            if (asmReg.targetVolume + 1e-9 < boneVol) {
                out.diagnostics.push_back({"coupled_volume_small", "coupled targetVolume is smaller than enclosed bone volume", asmReg.id, 0, false});
            }
        }

        std::unordered_map<int, std::vector<int>> aliasSets;
        std::vector<int> aliasRoots;
        for (int i = 0; i < static_cast<int>(allPts.size()); ++i) {
            int ar = ptDsu.find(i);
            if (!aliasSets.count(ar)) aliasRoots.push_back(ar);
            aliasSets[ar].push_back(i);
        }

        for (int ar : aliasRoots) {
            auto &members = aliasSets[ar];
            //sort alias members by point id so representative id and float sum never depend on input order
            std::sort(members.begin(), members.end(), [&](int a, int b) { return allPts[a].id < allPts[b].id; });
            Vec3 avg = Vec3::Zero();
            double maxT = 0.0;
            for (int idx : members) {
                avg += allPts[idx].position;
                maxT = std::max(maxT, allPts[idx].tightness);
            }
            avg /= static_cast<double>(members.size());
            for (int idx : members) {
                grp.maxAliasGap = std::max(grp.maxAliasGap, (allPts[idx].position - avg).norm());
            }
            ControlPoint merged = allPts[members.front()];
            merged.position = avg;
            merged.tightness = maxT;
            asmReg.points.push_back(merged);

            //record seam links from merged coupled point to each coupled member's bone anchor
            if (members.size() >= 2) {
                for (int idx : members) {
                    int ownerReg = ptMap[allPts[idx].id].regIdx;
                    Vec3 anch = guideFor(ownerReg).closest(allPts[idx].position);
                    grp.seams.emplace_back(anch, avg);
                }
            }
        }
        std::sort(asmReg.points.begin(), asmReg.points.end(), [](const ControlPoint &a, const ControlPoint &b) { return a.id < b.id; });

        out.groups.push_back(std::move(grp));
    }

    return out;
}

namespace detail {

//collect control points that sit outside the bone solids so they drive one sided flesh pads
std::vector<Vec3> freeControls(const Region &reg, double tol) {
    std::vector<SurfaceIndex> bvhs;
    double boneVol = 0.0;
    double boneArea = 0.0;
    for (const auto &bn : reg.bones) {
        if (!bn.isDot() && !bn.mesh.faces.empty()) {
            bvhs.emplace_back(bn.mesh);
            boneVol += enclosedVolume(bn.mesh);
            for (const auto &f : bn.mesh.faces) boneArea += 0.5 * (bn.mesh.vertices[f[1]] - bn.mesh.vertices[f[0]]).cross(bn.mesh.vertices[f[2]] - bn.mesh.vertices[f[0]]).norm();
        }
    }
    double estThick = (boneArea > 1e-6 && reg.targetVolume > boneVol) ? (reg.targetVolume - boneVol) / boneArea : tol;
    double zeroTol = std::max(tol, 0.75 * estThick);
    std::vector<Vec3> out;
    for (const auto &pt : reg.points) {
        double lim = (pt.tightness <= 1e-6) ? zeroTol : tol;
        bool covered = false;
        for (const auto &bvh : bvhs) {
            if (bvh.signedDistance(pt.position) <= lim) {
                covered = true;
                break;
            }
        }
        if (!covered) out.push_back(pt.position);
    }
    return out;
}

//swell grid on the side of each free control point toward its nearest bone anchor without puffing the bare side
static double spreadControls(const Vec3 &p, const std::vector<Vec3> &freePts, const std::vector<Vec3> &anchors, double rad) {
    double best = 1e30;
    for (size_t i = 0; i < freePts.size(); ++i) {
        double d = pointSegmentDist(p, anchors[i], freePts[i]) - rad;
        best = std::min(best, d);
    }
    return best;
}

//sample per bone distances and explicit coupling seam segments onto a padded grid
Grid sampleAssembly(const Region &reg, const std::vector<SeamSegment> &seams, double cs, int phase, BranchSamples *branches) {
    Vec3 lo(1e30, 1e30, 1e30);
    Vec3 hi(-1e30, -1e30, -1e30);
    auto grow = [&](const Vec3 &v) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); };

    std::vector<SurfaceIndex> bvhs;
    bvhs.reserve(reg.bones.size());
    for (const auto &bn : reg.bones) {
        for (const auto &v : bn.mesh.vertices) grow(v);
        bvhs.emplace_back(bn.isDot() ? Mesh{} : bn.mesh);
    }
    std::vector<Vec3> freePts = freeControls(reg, cs * 0.25);
    for (const auto &fp : freePts) grow(fp);
    for (const auto &s : seams) { grow(s.anchor); grow(s.site); }

    double boneVol = 0.0;
    double boneArea = 0.0;
    for (const auto &bn : reg.bones) {
        if (!bn.isDot() && !bn.mesh.faces.empty()) {
            boneVol += enclosedVolume(bn.mesh);
            for (const auto &f : bn.mesh.faces) boneArea += 0.5 * (bn.mesh.vertices[f[1]] - bn.mesh.vertices[f[0]]).cross(bn.mesh.vertices[f[2]] - bn.mesh.vertices[f[0]]).norm();
        }
    }
    double estThick = (boneArea > 1e-6 && reg.targetVolume > boneVol) ? (reg.targetVolume - boneVol) / boneArea : cs * 1.4;
    double rad = std::max(cs * 1.4, 1e-4);
    double spreadRad = std::clamp(std::max(rad, 0.85 * estThick), cs * 1.1, cs * 2.2);
    double pad = std::max(rad, spreadRad) + cs * 3.0;
    lo.array() -= pad;
    hi.array() += pad;

    Vec3 szD = ((hi - lo) / cs).array().ceil() + 3.0;
    requireGrid("Assembly sample", szD, cs);

    Grid g;
    g.cell = cs;
    g.origin = lo + gridPhaseOffset(phase, cs);
    g.size = szD.cast<int>();
    const size_t total = static_cast<size_t>(g.size.prod());
    g.values.resize(total, 1.0);
    if (branches) {
        branches->owner.assign(total, -1);
        branches->secondGap.assign(total, 1e30);
    }

    std::vector<Vec3> freeAnchors;
    freeAnchors.reserve(freePts.size());
    GuideSurface gs(reg);
    for (const auto &fp : freePts) freeAnchors.push_back(gs.closest(fp));

    const double barrier = 0.6 * cs;
    parallelFor(g.size.z(), [&](int z) {
        for (int y = 0; y < g.size.y(); ++y) {
            for (int x = 0; x < g.size.x(); ++x) {
                Vec3 p = g.point(x, y, z);
                int bestBone = -1;
                double d1 = 1e30;
                double d2 = 1e30;
                for (size_t bi = 0; bi < reg.bones.size(); ++bi) {
                    const auto &bn = reg.bones[bi];
                    double bd = bn.isDot() ? (p - bn.mesh.vertices[0]).norm() - rad : bvhs[bi].signedDistance(p) - rad * 0.35;
                    if (bd < d1) {
                        d2 = d1;
                        d1 = bd;
                        bestBone = static_cast<int>(bi);
                    } else if (bd < d2) {
                        d2 = bd;
                    }
                }
                double seamD = 1e30;
                for (const auto &s : seams) seamD = std::min(seamD, pointSegmentDist(p, s.anchor, s.site) - rad * 0.75);

                double d = std::min(d1, seamD);
                d = std::min(d, spreadControls(p, freePts, freeAnchors, spreadRad));

                //voronoi bisector barrier keeps competing unjoined bones from webbing together
                //https://en.wikipedia.org/wiki/Voronoi_diagram
                if (reg.bones.size() >= 2 && d < 0.0 && seamD > 0.0 && (d2 - d1) < barrier) {
                    d = std::max(d, 0.5 * (barrier - (d2 - d1)));
                }
                int idx = g.index(x, y, z);
                g.values[idx] = d;
                if (branches) {
                    branches->owner[idx] = bestBone;
                    branches->secondGap[idx] = d2 - d1;
                }
            }
        }
    });
    return g;
}

}
}
