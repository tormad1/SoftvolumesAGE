#include <softvolume/redistribution.hpp>
#include "reconstruction/volume_constraints.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace softvolume {

//trapezoidal local swept volume estimate using mean volume gradient times vertex displacement
SweptVolumeReport sweptVolumes(const Mesh &before, const Mesh &after) {
    SweptVolumeReport rep;
    if (before.vertices.size() != after.vertices.size() || before.faces.size() != after.faces.size()) return rep;
    const size_t nv = before.vertices.size();
    rep.perVertex.assign(nv, 0.0);

    auto g0 = detail::volumeGradient(before);
    auto g1 = detail::volumeGradient(after);
    for (size_t i = 0; i < nv; ++i) {
        Vec3 dx = after.vertices[i] - before.vertices[i];
        double dv = 0.5 * (g0[i] + g1[i]).dot(dx);
        rep.perVertex[i] = dv;
        if (dv > 0.0) rep.gained += dv;
        else rep.lost += -dv;
    }
    return rep;
}

//multi source dijkstra over mesh edges to check how far volume redistribution travels
//https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm
std::vector<double> surfacePathDistances(const Mesh &m, const std::vector<int> &seeds) {
    const int nv = static_cast<int>(m.vertices.size());
    std::vector<double> dist(nv, std::numeric_limits<double>::infinity());
    if (nv == 0 || seeds.empty()) return dist;

    std::vector<std::vector<std::pair<int, double>>> adj(nv);
    auto addEdge = [&](int a, int b) {
        double w = (m.vertices[a] - m.vertices[b]).norm();
        adj[a].emplace_back(b, w);
        adj[b].emplace_back(a, w);
    };
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        addEdge(f[0], f[1]);
        addEdge(f[1], f[2]);
        addEdge(f[2], f[0]);
    }

    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
    for (int s : seeds) {
        if (s >= 0 && s < nv && dist[s] > 0.0) {
            dist[s] = 0.0;
            pq.emplace(0.0, s);
        }
    }

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) continue;
        for (const auto &nb : adj[u]) {
            double nd = d + nb.second;
            if (nd < dist[nb.first]) {
                dist[nb.first] = nd;
                pq.emplace(nd, nb.first);
            }
        }
    }
    return dist;
}

}
