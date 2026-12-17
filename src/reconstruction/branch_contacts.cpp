#include "internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <vector>

namespace softvolume::detail {

//group inside voxels where two different bones meet into 26 connected contact patches
//https://en.wikipedia.org/wiki/Connected-component_labeling
//https://en.wikipedia.org/wiki/Breadth-first_search
std::vector<BranchPatch> findBranchPatches(const Grid &g, const BranchSamples &bs) {
    std::vector<BranchPatch> patches;
    if (g.values.empty() || bs.owner.size() != g.values.size()) return patches;

    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    const size_t total = g.values.size();

    //mark every inside voxel that has a 26 neighbor owned by a different bone
    std::vector<unsigned char> isBorder(total, 0);
    std::vector<std::pair<int, int>> pairAt(total, {-1, -1});

    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                int idx = g.index(x, y, z);
                if (g.values[idx] >= 0.0 || bs.owner[idx] < 0) continue;
                int ownA = bs.owner[idx];

                for (int dz = -1; dz <= 1 && !isBorder[idx]; ++dz) {
                    int nz0 = z + dz;
                    if (nz0 < 0 || nz0 >= nz) continue;
                    for (int dy = -1; dy <= 1 && !isBorder[idx]; ++dy) {
                        int ny0 = y + dy;
                        if (ny0 < 0 || ny0 >= ny) continue;
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            int nx0 = x + dx;
                            if (nx0 < 0 || nx0 >= nx) continue;
                            int nb = g.index(nx0, ny0, nz0);
                            if (g.values[nb] < 0.0 && bs.owner[nb] >= 0 && bs.owner[nb] != ownA) {
                                isBorder[idx] = 1;
                                pairAt[idx] = {std::min(ownA, bs.owner[nb]), std::max(ownA, bs.owner[nb])};
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    //26 connected bfs to collect contact patches
    std::vector<unsigned char> seen(total, 0);
    std::queue<int> q;
    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                int start = g.index(x, y, z);
                if (!isBorder[start] || seen[start]) continue;

                BranchPatch bp;
                bp.boneA = pairAt[start].first;
                bp.boneB = pairAt[start].second;
                seen[start] = 1;
                q.push(start);

                while (!q.empty()) {
                    int cur = q.front();
                    q.pop();
                    bp.voxels.push_back(cur);
                    int cx = cur % nx;
                    int cy = (cur / nx) % ny;
                    int cz = cur / (nx * ny);

                    for (int dz = -1; dz <= 1; ++dz) {
                        int nz0 = cz + dz;
                        if (nz0 < 0 || nz0 >= nz) continue;
                        for (int dy = -1; dy <= 1; ++dy) {
                            int ny0 = cy + dy;
                            if (ny0 < 0 || ny0 >= ny) continue;
                            for (int dx = -1; dx <= 1; ++dx) {
                                int nx0 = cx + dx;
                                if (nx0 < 0 || nx0 >= nx) continue;
                                int nb = g.index(nx0, ny0, nz0);
                                //fixed patch leak: only group border voxels belonging to the same bone pair
                                if (isBorder[nb] && !seen[nb] && pairAt[nb] == pairAt[start]) {
                                    seen[nb] = 1;
                                    q.push(nb);
                                }
                            }
                        }
                    }
                }
                patches.push_back(std::move(bp));
            }
        }
    }
    return patches;
}

//cut every multi bone contact patch that does not touch an explicit coupling seam
void separateBranches(Grid &g, const BranchSamples &bs, const std::vector<SeamSegment> &seams, double cs) {
    auto patches = findBranchPatches(g, bs);
    if (patches.empty()) return;

    const int nx = g.size.x();
    const int ny = g.size.y();
    const double seamTol = cs * 1.5;

    for (const auto &bp : patches) {
        bool joinedBySeam = false;
        for (int idx : bp.voxels) {
            int x = idx % nx;
            int y = (idx / nx) % ny;
            int z = idx / (nx * ny);
            Vec3 p = g.point(x, y, z);
            for (const auto &s : seams) {
                if (pointSegmentDist(p, s.anchor, s.site) <= seamTol) {
                    joinedBySeam = true;
                    break;
                }
            }
            if (joinedBySeam) break;
        }
        if (joinedBySeam) continue;

        //raise unjoined branch contact voxels positive so diagonal webbing gets cleanly sliced open
        for (int idx : bp.voxels) g.values[idx] = std::max(g.values[idx], 0.25 * cs);
    }
}

//recover control point coverage if branch cutting clipped too close to an explicit control point
void seedControlSpans(Grid &g, const Region &reg, double cs) {
    if (g.values.empty() || reg.points.empty()) return;
    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    const double invC = 1.0 / std::max(cs, 1e-12);
    const double rad = cs * 1.25;

    for (const auto &pt : reg.points) {
        Vec3 rel = (pt.position - g.origin) * invC;
        int cx = std::clamp(static_cast<int>(std::round(rel.x())), 0, nx - 1);
        int cy = std::clamp(static_cast<int>(std::round(rel.y())), 0, ny - 1);
        int cz = std::clamp(static_cast<int>(std::round(rel.z())), 0, nz - 1);
        //buried zero tightness points already enclosed inside the grid need no extra puffing
        if (pt.tightness <= 1e-6 && g.values[g.index(cx, cy, cz)] < -0.1 * cs) continue;
        int span = 2;
        int x0 = std::max(0, static_cast<int>(std::floor(rel.x())) - span);
        int x1 = std::min(nx - 1, static_cast<int>(std::ceil(rel.x())) + span);
        int y0 = std::max(0, static_cast<int>(std::floor(rel.y())) - span);
        int y1 = std::min(ny - 1, static_cast<int>(std::ceil(rel.y())) + span);
        int z0 = std::max(0, static_cast<int>(std::floor(rel.z())) - span);
        int z1 = std::min(nz - 1, static_cast<int>(std::ceil(rel.z())) + span);

        for (int z = z0; z <= z1; ++z) {
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    double d = (g.point(x, y, z) - pt.position).norm() - rad;
                    int idx = g.index(x, y, z);
                    if (d < g.values[idx]) g.values[idx] = d;
                }
            }
        }
    }
}

}
