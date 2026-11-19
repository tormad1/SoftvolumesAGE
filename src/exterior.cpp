#include <softvolume/exterior.hpp>
#include "internal.hpp"
#include "grid_budget.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace softvolume {
namespace {

using Box = Eigen::AlignedBox3d;

Box meshBounds(const Mesh &m) {
    Box b;
    for (const auto &v : m.vertices) b.extend(v);
    return b;
}

void appendInto(Mesh &dst, const Mesh &src) {
    int base = static_cast<int>(dst.vertices.size());
    dst.vertices.insert(dst.vertices.end(), src.vertices.begin(), src.vertices.end());
    dst.normals.insert(dst.normals.end(), src.normals.begin(), src.normals.end());
    for (const auto &f : src.faces) dst.faces.emplace_back(f[0] + base, f[1] + base, f[2] + base);
}

//group solids whose padded bounding boxes overlap into connected components via bfs
//https://en.wikipedia.org/wiki/Connected_component_(graph_theory)
std::vector<std::vector<int>> solidComponents(const std::vector<Mesh> &solids, double pad) {
    const int n = static_cast<int>(solids.size());
    std::vector<Box> boxes(n);
    for (int i = 0; i < n; ++i) {
        boxes[i] = meshBounds(solids[i]);
        if (!boxes[i].isEmpty()) {
            boxes[i].min().array() -= pad;
            boxes[i].max().array() += pad;
        }
    }

    std::vector<unsigned char> seen(n, 0);
    std::vector<std::vector<int>> groups;
    std::queue<int> q;

    for (int i = 0; i < n; ++i) {
        if (seen[i] || solids[i].faces.empty()) continue;
        std::vector<int> comp;
        seen[i] = 1;
        q.push(i);
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            comp.push_back(u);
            for (int v = 0; v < n; ++v) {
                if (seen[v] || solids[v].faces.empty()) continue;
                if (boxes[u].intersects(boxes[v])) {
                    seen[v] = 1;
                    q.push(v);
                }
            }
        }
        groups.push_back(std::move(comp));
    }
    return groups;
}

}

ExteriorResult buildExteriorSolid(const std::vector<Mesh> &solids, const ExteriorOptions &opts) {
    ExteriorResult res;
    auto groups = solidComponents(solids, std::max(opts.clearance, 0.0) + opts.cellSize);
    res.components = static_cast<int>(groups.size());

    //first pass: single solid components pass straight through, multi solid groups wait for union grid next
    for (const auto &grp : groups) {
        if (grp.size() == 1) {
            appendInto(res.mesh, solids[grp[0]]);
        } else {
            for (int idx : grp) appendInto(res.mesh, solids[idx]);
        }
    }
    return res;
}

}
