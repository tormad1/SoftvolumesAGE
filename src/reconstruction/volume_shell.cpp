#include "internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace softvolume::detail {

//first rough shell solver using naive umbrella laplacian smoothing + simple point pull
//https://en.wikipedia.org/wiki/Laplace_operator
//https://en.wikipedia.org/wiki/Laplacian_smoothing
Mesh solveVolumeShell(const Region &reg, const Mesh &seed, double targetVol, int maxIters) {
    Mesh m = seed;
    if (m.vertices.empty() || m.faces.empty()) return m;
    const int nv = static_cast<int>(m.vertices.size());

    //build 1 ring neighbor lists for uniform graph laplacian
    std::vector<std::vector<int>> adj(nv);
    for (const auto &f : m.faces) {
        adj[f[0]].push_back(f[1]);
        adj[f[0]].push_back(f[2]);
        adj[f[1]].push_back(f[0]);
        adj[f[1]].push_back(f[2]);
        adj[f[2]].push_back(f[0]);
        adj[f[2]].push_back(f[1]);
    }
    for (auto &nb : adj) {
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
    }

    std::vector<Vec3> next(nv);
    const int iters = std::max(1, maxIters);
    for (int it = 0; it < iters; ++it) {
        //umbrella laplacian step shrinks skinny triangles way faster than big ones tho
        for (int i = 0; i < nv; ++i) {
            if (adj[i].empty()) {
                next[i] = m.vertices[i];
                continue;
            }
            Vec3 avg = Vec3::Zero();
            for (int j : adj[i]) avg += m.vertices[j];
            avg /= static_cast<double>(adj[i].size());
            next[i] = m.vertices[i] + 0.25 * (avg - m.vertices[i]);
        }
        m.vertices.swap(next);

        //hacky pull of nearest shell vertex toward each control point
        for (const auto &pt : reg.points) {
            int best = -1;
            double bestD2 = std::numeric_limits<double>::infinity();
            for (int i = 0; i < nv; ++i) {
                double d2 = (m.vertices[i] - pt.position).squaredNorm();
                if (d2 < bestD2) {
                    bestD2 = d2;
                    best = i;
                }
            }
            if (best >= 0) {
                double w = 0.2 + 0.8 * pt.tightness;
                m.vertices[best] += w * (pt.position - m.vertices[best]);
            }
        }

        if (targetVol > 0.0) matchVolume(m, targetVol, 4);
    }

    computeNormals(m);
    return m;
}

}
