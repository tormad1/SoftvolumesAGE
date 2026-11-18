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
                                if (isBorder[nb] && !seen[nb]) {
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

}
