#include <softvolume/couplings.hpp>

#include <algorithm>
#include <cmath>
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
            auto ia = localIdx.find(vc.first);
            auto ib = localIdx.find(vc.second);
            if (ia != localIdx.end() && ib != localIdx.end()) ptDsu.unite(ia->second, ib->second);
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
        }
        std::sort(asmReg.points.begin(), asmReg.points.end(), [](const ControlPoint &a, const ControlPoint &b) { return a.id < b.id; });

        out.groups.push_back(std::move(grp));
    }

    return out;
}

}
