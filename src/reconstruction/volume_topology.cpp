#include "internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_set>

namespace softvolume::detail {

//4 half cell grid origin phases to dodge unlucky saddle alignments before shrinking cellSize
Vec3 gridPhaseOffset(int phase, double cs) {
    if (phase == 1) return Vec3(0.5 * cs, 0.0, 0.0);
    if (phase == 2) return Vec3(0.0, 0.5 * cs, 0.0);
    if (phase == 3) return Vec3(0.0, 0.0, 0.5 * cs);
    return Vec3::Zero();
}

//carve small positive exterior tangent balls around facingPoints so narrow gaps stay open
void hintExterior(Grid &g, const std::vector<Vec3> &facing, double rad) {
    if (facing.empty() || g.values.empty() || rad <= 0.0) return;
    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    const double invC = 1.0 / std::max(g.cell, 1e-12);

    for (const auto &fp : facing) {
        Vec3 rel = (fp - g.origin) * invC;
        int span = static_cast<int>(std::ceil(rad * invC)) + 1;
        //fixed off by one upper bound clamp (was nx instead of nx - 1)
        int x0 = std::max(0, static_cast<int>(std::floor(rel.x())) - span);
        int x1 = std::min(nx - 1, static_cast<int>(std::ceil(rel.x())) + span);
        int y0 = std::max(0, static_cast<int>(std::floor(rel.y())) - span);
        int y1 = std::min(ny - 1, static_cast<int>(std::ceil(rel.y())) + span);
        int z0 = std::max(0, static_cast<int>(std::floor(rel.z())) - span);
        int z1 = std::min(nz - 1, static_cast<int>(std::ceil(rel.z())) + span);

        for (int z = z0; z <= z1; ++z) {
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    double d = rad - (g.point(x, y, z) - fp).norm();
                    if (d > 0.0) {
                        int idx = g.index(x, y, z);
                        g.values[idx] = std::max(g.values[idx], d);
                    }
                }
            }
        }
    }
}

//3d separable [1 2 1]/4 binomial blur to soften blocky voxel steps before extraction
//https://en.wikipedia.org/wiki/Binomial_coefficient
//https://en.wikipedia.org/wiki/Gaussian_blur
void smoothGrid(Grid &g, int passes) {
    if (g.size.minCoeff() < 3 || g.values.size() < static_cast<size_t>(g.size.prod())) return;
    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    //fixed in place blur drift from last commit by ping ponging with a scratch buffer
    std::vector<double> tmp = g.values;

    for (int p = 0; p < passes; ++p) {
        tmp = g.values;
        for (int z = 1; z < nz - 1; ++z) {
            for (int y = 1; y < ny - 1; ++y) {
                for (int x = 1; x < nx - 1; ++x) {
                    int i = g.index(x, y, z);
                    tmp[i] = 0.25 * g.values[g.index(x - 1, y, z)] + 0.5 * g.values[i] + 0.25 * g.values[g.index(x + 1, y, z)];
                }
            }
        }
        g.values.swap(tmp);
        tmp = g.values;
        for (int z = 1; z < nz - 1; ++z) {
            for (int y = 1; y < ny - 1; ++y) {
                for (int x = 1; x < nx - 1; ++x) {
                    int i = g.index(x, y, z);
                    tmp[i] = 0.25 * g.values[g.index(x, y - 1, z)] + 0.5 * g.values[i] + 0.25 * g.values[g.index(x, y + 1, z)];
                }
            }
        }
        g.values.swap(tmp);
        tmp = g.values;
        for (int z = 1; z < nz - 1; ++z) {
            for (int y = 1; y < ny - 1; ++y) {
                for (int x = 1; x < nx - 1; ++x) {
                    int i = g.index(x, y, z);
                    tmp[i] = 0.25 * g.values[g.index(x, y, z - 1)] + 0.5 * g.values[i] + 0.25 * g.values[g.index(x, y, z + 1)];
                }
            }
        }
        g.values.swap(tmp);
    }
}

namespace {

//check if a subset of the 8 cube corners is one connected piece along cube edges
//https://en.wikipedia.org/wiki/Digital_topology
bool oneComponent(int bits) {
    if (bits == 0) return true;
    int start = 0;
    while (((bits >> start) & 1) == 0) start++;
    int seen = 1 << start;
    int q[8];
    int head = 0;
    int tail = 0;
    q[tail++] = start;
    while (head < tail) {
        int u = q[head++];
        for (int b = 0; b < 3; ++b) {
            int v = u ^ (1 << b);
            if (((bits >> v) & 1) && ((seen >> v) & 1) == 0) {
                seen |= (1 << v);
                q[tail++] = v;
            }
        }
    }
    return seen == bits;
}

//256 entry table: cell is manifold safe iff both inside corners and outside corners are 1 connected piece
std::array<unsigned char, 256> makeSimpleTable() {
    std::array<unsigned char, 256> tbl{};
    for (int mask = 0; mask < 256; ++mask) {
        tbl[mask] = (oneComponent(mask) && oneComponent((~mask) & 255)) ? 1 : 0;
    }
    return tbl;
}

}

//nudge corners on ambiguous saddle cells so surface nets wont make non manifold pinch verts
void disambiguateGrid(Grid &g, double iso) {
    if (g.size.minCoeff() < 2 || g.values.size() < static_cast<size_t>(g.size.prod())) return;
    static const auto simpleCell = makeSimpleTable();
    const int cx = g.size.x() - 1;
    const int cy = g.size.y() - 1;
    const int cz = g.size.z() - 1;
    const double nudge = 1e-6 * std::max(g.cell, 1e-4);

    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    //prune isolated single corner negative specks so they never spawn microscopic degenerate crumbs
    for (int z = 1; z < nz - 1; ++z) {
        for (int y = 1; y < ny - 1; ++y) {
            for (int x = 1; x < nx - 1; ++x) {
                int idx = g.index(x, y, z);
                if (g.values[idx] >= iso) continue;
                int negNb = (g.values[g.index(x - 1, y, z)] < iso) + (g.values[g.index(x + 1, y, z)] < iso) + (g.values[g.index(x, y - 1, z)] < iso) + (g.values[g.index(x, y + 1, z)] < iso) + (g.values[g.index(x, y, z - 1)] < iso) + (g.values[g.index(x, y, z + 1)] < iso);
                if (negNb == 0) g.values[idx] = iso + nudge;
            }
        }
    }

    //run multiple passes because flipping one corner can introduce a saddle in a neighbor cube
    for (int pass = 0; pass < 4; ++pass) {
        int fixes = 0;
        for (int z = 0; z < cz; ++z) {
            for (int y = 0; y < cy; ++y) {
                for (int x = 0; x < cx; ++x) {
                    int cIdx[8];
                    int mask = 0;
                    for (int c = 0; c < 8; ++c) {
                        cIdx[c] = g.index(x + (c & 1), y + ((c >> 1) & 1), z + ((c >> 2) & 1));
                        if (g.values[cIdx[c]] < iso) mask |= (1 << c);
                    }
                    if (simpleCell[mask]) continue;

                    //flip whichever corner closest to iso makes the cell simple again
                    int bestC = -1;
                    double bestGap = 1e30;
                    for (int c = 0; c < 8; ++c) {
                        int flipped = mask ^ (1 << c);
                        if (!simpleCell[flipped]) continue;
                        double gap = std::abs(g.values[cIdx[c]] - iso);
                        if (gap < bestGap) {
                            bestGap = gap;
                            bestC = c;
                        }
                    }
                    if (bestC >= 0) {
                        bool wasIn = (mask >> bestC) & 1;
                        g.values[cIdx[bestC]] = wasIn ? (iso + nudge) : (iso - nudge);
                        fixes++;
                    }
                }
            }
        }
        if (fixes == 0) break;
    }
}

//surface nets isosurface extraction (dual of marching cubes, puts one vertex per crossing cube)
//https://en.wikipedia.org/wiki/Marching_cubes
//https://en.wikipedia.org/wiki/Dual_contouring
Mesh extractSurfaceNets(const Grid &g, double iso) {
    Mesh m;
    if (g.size.minCoeff() < 2 || g.values.size() < static_cast<size_t>(g.size.prod())) return m;

    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    const int cx = nx - 1;
    const int cy = ny - 1;
    const int cz = nz - 1;
    //use size_t indexing so large grids never overflow signed 32 bit int multiplication
    auto cellId = [&](int x, int y, int z) -> size_t { return static_cast<size_t>(x) + static_cast<size_t>(cx) * (static_cast<size_t>(y) + static_cast<size_t>(cy) * static_cast<size_t>(z)); };

    //12 edges of a unit cube indexed by corner bits (dx + 2*dy + 4*dz)
    static constexpr int cubeEdges[12][2] = { {0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7} };

    std::vector<int> cellVert(static_cast<size_t>(cx) * static_cast<size_t>(cy) * static_cast<size_t>(cz), -1);

    //pass 1: average all sign changing edge crossings inside each active cube
    for (int z = 0; z < cz; ++z) {
        for (int y = 0; y < cy; ++y) {
            for (int x = 0; x < cx; ++x) {
                double cv[8];
                Vec3 cp[8];
                int mask = 0;
                for (int c = 0; c < 8; ++c) {
                    int dx = c & 1;
                    int dy = (c >> 1) & 1;
                    int dz = (c >> 2) & 1;
                    cv[c] = g.values[g.index(x + dx, y + dy, z + dz)];
                    cp[c] = g.point(x + dx, y + dy, z + dz);
                    if (cv[c] < iso) mask |= (1 << c);
                }
                if (mask == 0 || mask == 255) continue;

                Vec3 avg = Vec3::Zero();
                int hits = 0;
                for (int e = 0; e < 12; ++e) {
                    int a = cubeEdges[e][0];
                    int b = cubeEdges[e][1];
                    bool inA = cv[a] < iso;
                    bool inB = cv[b] < iso;
                    if (inA == inB) continue;
                    double denom = cv[b] - cv[a];
                    double t = std::abs(denom) > 1e-14 ? std::clamp((iso - cv[a]) / denom, 2e-3, 1.0 - 2e-3) : 0.5;
                    avg += cp[a] + t * (cp[b] - cp[a]);
                    hits++;
                }
                if (hits == 0) continue;

                int vid = static_cast<int>(m.vertices.size());
                m.vertices.push_back(avg / static_cast<double>(hits));
                cellVert[cellId(x, y, z)] = vid;
            }
        }
    }

    auto emitQuad = [&](int v0, int v1, int v2, int v3, bool flip) {
        if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) return;
        if (flip) std::swap(v1, v3);
        //split along the shorter diagonal to avoid super skinny triangles
        double d02 = (m.vertices[v0] - m.vertices[v2]).squaredNorm();
        double d13 = (m.vertices[v1] - m.vertices[v3]).squaredNorm();
        if (d02 <= d13) {
            m.faces.emplace_back(v0, v1, v2);
            m.faces.emplace_back(v0, v2, v3);
        } else {
            m.faces.emplace_back(v1, v2, v3);
            m.faces.emplace_back(v1, v3, v0);
        }
    };

    //pass 2: emit one quad for each interior grid edge that crosses iso
    for (int z = 1; z < nz - 1; ++z) {
        for (int y = 1; y < ny - 1; ++y) {
            for (int x = 0; x < nx - 1; ++x) {
                bool in0 = g.values[g.index(x, y, z)] < iso;
                bool in1 = g.values[g.index(x + 1, y, z)] < iso;
                if (in0 == in1) continue;
                emitQuad(cellVert[cellId(x, y - 1, z - 1)], cellVert[cellId(x, y, z - 1)], cellVert[cellId(x, y, z)], cellVert[cellId(x, y - 1, z)], !in0);
            }
        }
    }

    //fixed y edge quad order so right hand rule actually points +Y instead of -Y
    for (int z = 1; z < nz - 1; ++z) {
        for (int y = 0; y < ny - 1; ++y) {
            for (int x = 1; x < nx - 1; ++x) {
                bool in0 = g.values[g.index(x, y, z)] < iso;
                bool in1 = g.values[g.index(x, y + 1, z)] < iso;
                if (in0 == in1) continue;
                emitQuad(cellVert[cellId(x - 1, y, z - 1)], cellVert[cellId(x - 1, y, z)], cellVert[cellId(x, y, z)], cellVert[cellId(x, y, z - 1)], !in0);
            }
        }
    }

    for (int z = 0; z < nz - 1; ++z) {
        for (int y = 1; y < ny - 1; ++y) {
            for (int x = 1; x < nx - 1; ++x) {
                bool in0 = g.values[g.index(x, y, z)] < iso;
                bool in1 = g.values[g.index(x, y, z + 1)] < iso;
                if (in0 == in1) continue;
                emitQuad(cellVert[cellId(x - 1, y - 1, z)], cellVert[cellId(x, y - 1, z)], cellVert[cellId(x, y, z)], cellVert[cellId(x - 1, y, z)], !in0);
            }
        }
    }

    computeNormals(m);
    return m;
}

//simple uniform laplacian smoothing to take the boxy staircase look out of surface nets
//https://en.wikipedia.org/wiki/Laplacian_smoothing
void relaxMesh(Mesh &m, int iters, double lambda) {
    if (m.vertices.empty() || m.faces.empty() || iters <= 0) return;
    const int nv = static_cast<int>(m.vertices.size());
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
    for (int it = 0; it < iters; ++it) {
        for (int i = 0; i < nv; ++i) {
            if (adj[i].empty()) {
                next[i] = m.vertices[i];
                continue;
            }
            Vec3 avg = Vec3::Zero();
            for (int j : adj[i]) avg += m.vertices[j];
            avg /= static_cast<double>(adj[i].size());
            next[i] = m.vertices[i] + lambda * (avg - m.vertices[i]);
        }
        m.vertices.swap(next);
    }
    computeNormals(m);
}

//push vertices along normals using dV / area steps until enclosedVolume matches targetVol
//https://en.wikipedia.org/wiki/Newton%27s_method
void matchVolume(Mesh &m, double targetVol, int iters) {
    if (m.vertices.empty() || m.faces.empty() || targetVol <= 0.0) return;
    if (m.normals.size() != m.vertices.size()) computeNormals(m);

    for (int it = 0; it < iters; ++it) {
        double cur = enclosedVolume(m);
        double err = targetVol - cur;
        if (std::abs(err) <= 1e-6 * std::max(targetVol, 1.0)) break;

        double area = 0.0;
        for (const auto &f : m.faces) {
            Vec3 e0 = m.vertices[f[1]] - m.vertices[f[0]];
            Vec3 e1 = m.vertices[f[2]] - m.vertices[f[0]];
            area += 0.5 * e0.cross(e1).norm();
        }
        if (area <= 1e-12) break;

        double step = 0.8 * err / area;
        for (size_t i = 0; i < m.vertices.size(); ++i) m.vertices[i] += step * m.normals[i];
        computeNormals(m);
    }
}

//extract an isolated dot sphere centered at local zero then translate so big world coords stay exact
Mesh extractDotCentered(const Vec3 &center, double rad, double cs) {
    double pad = rad + cs * 3.0;
    int dim = std::max(4, static_cast<int>(std::ceil((2.0 * pad) / cs)) + 2);
    Grid g;
    g.cell = cs;
    g.origin = Vec3(-0.5 * (dim - 1) * cs, -0.5 * (dim - 1) * cs, -0.5 * (dim - 1) * cs);
    g.size = Eigen::Vector3i(dim, dim, dim);
    g.values.resize(static_cast<size_t>(dim) * static_cast<size_t>(dim) * static_cast<size_t>(dim), 1.0);

    for (int z = 0; z < dim; ++z) {
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                g.values[g.index(x, y, z)] = g.point(x, y, z).norm() - rad;
            }
        }
    }
    Mesh m = extractSurfaceNets(g, 0.0);
    relaxMesh(m, 3, 0.3);
    for (auto &v : m.vertices) v += center;
    computeNormals(m);
    return m;
}

//compute euler characteristic V - E + F (equals 2 for a single closed genus 0 shell with no handles)
//https://en.wikipedia.org/wiki/Euler_characteristic
int eulerCharacteristic(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return 0;
    std::unordered_set<int> usedVerts;
    std::unordered_set<std::uint64_t> edges;
    edges.reserve(m.faces.size() * 2);

    for (const auto &f : m.faces) {
        usedVerts.insert(f[0]);
        usedVerts.insert(f[1]);
        usedVerts.insert(f[2]);
        for (int k = 0; k < 3; ++k) {
            int a = f[k];
            int b = f[(k + 1) % 3];
            std::uint64_t lo = static_cast<std::uint64_t>(std::min(a, b));
            std::uint64_t hi = static_cast<std::uint64_t>(std::max(a, b));
            edges.insert((lo << 32) | hi);
        }
    }
    return static_cast<int>(usedVerts.size()) - static_cast<int>(edges.size()) + static_cast<int>(m.faces.size());
}

}
