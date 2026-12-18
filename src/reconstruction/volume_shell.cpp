#include "internal.hpp"
#include "reconstruction/solid_support.hpp"
#include "reconstruction/surface_flow.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"

#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace softvolume::detail {

namespace {

//map tightness in [0, 1) to spring stiffness t / (1 - t); t >= 1 becomes an exact hard pin
double tightnessStiff(double t) {
    double c = std::clamp(t, 0.0, 1.0);
    if (c >= 1.0 - 1e-6) return 1e6;
    return c / (1.0 - c);
}

//sparse cholesky solver for cotangent + biharmonic shell energy
//https://en.wikipedia.org/wiki/Sparse_matrix
//https://en.wikipedia.org/wiki/Cholesky_decomposition
struct SurfaceEnergy {
    using SpMat = Eigen::SparseMatrix<double>;
    SpMat base;
    Eigen::VectorXd mass;
    PoseFactors factors;
    bool ready = false;

    void init(const Mesh &m, double targetVol = 0.0, double bendScale = 0.25) {
        SurfaceMetric sm = SurfaceMetric::build(m);
        double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
        double charLen = targetVol > 0.0 ? std::cbrt(targetVol) : std::sqrt(std::max(sm.totalArea, 1e-8) / 12.566370614359172);
        //mild physical bending floor avoids 1 vertex pimples at fine cell sizes without locking the shell
        double physLen = 0.045 * charLen;
        double bendW = std::max(h2 * bendScale, physLen * physLen);
        base = sm.energy(1.0, bendW);
        mass = sm.mass;
    }

    bool factor(const Eigen::VectorXd &diagExtra) {
        SpMat A = base;
        //floor diagonal shift so flat patches never trip NumericalIssue in SimplicialLDLT
        for (int i = 0; i < diagExtra.size(); ++i) A.coeffRef(i, i) += std::max(diagExtra[i], 1e-9);
        A.makeCompressed();
        ready = factors.factor(A);
        return ready;
    }

    Eigen::MatrixXd solve(const Eigen::MatrixXd &rhs) const { return factors.solve(rhs); }
};

//fnv1a hash over mesh topology and rest positions for single entry shell cache
//https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function
std::uint64_t hashShell(const Mesh &m) {
    std::uint64_t h = 14695981039346656037ULL;
    auto mix = [&](std::uint64_t v) { h ^= v; h *= 1099511628211ULL; };
    mix(static_cast<std::uint64_t>(m.vertices.size()));
    mix(static_cast<std::uint64_t>(m.faces.size()));
    for (const auto &f : m.faces) {
        mix(static_cast<std::uint64_t>(f[0]));
        mix(static_cast<std::uint64_t>(f[1]));
        mix(static_cast<std::uint64_t>(f[2]));
    }
    for (const auto &v : m.vertices) {
        for (int k = 0; k < 3; ++k) {
            std::uint64_t bits = 0;
            double val = v[k];
            std::memcpy(&bits, &val, sizeof(bits));
            mix(bits);
        }
    }
    return h;
}

struct ShellCache {
    std::uint64_t key = 0;
    size_t nv = 0;
    size_t nf = 0;
    double targetVol = 0.0;
    SurfaceEnergy energy;
    bool valid = false;
};

thread_local ShellCache gShellCache;

struct StackedPair {
    int a = -1;
    int b = -1;
    Vec3 axis = Vec3(0.0, 1.0, 0.0);
};

//detect control point pairs stacked on the same shell vertex or nearly along the same ray
std::vector<StackedPair> stackedSites(const Region &reg, const std::vector<int> &ptVert, const Mesh &seed) {
    std::vector<StackedPair> pairs;
    const int np = static_cast<int>(reg.points.size());
    if (np < 2 || seed.vertices.empty()) return pairs;

    Vec3 cen = Vec3::Zero();
    for (const auto &v : seed.vertices) cen += v;
    cen /= static_cast<double>(seed.vertices.size());

    for (int i = 0; i < np; ++i) {
        for (int j = i + 1; j < np; ++j) {
            bool sameVert = (ptVert[i] >= 0 && ptVert[i] == ptVert[j]);
            Vec3 di = reg.points[i].position - cen;
            Vec3 dj = reg.points[j].position - cen;
            double li = di.norm();
            double lj = dj.norm();
            bool sameRay = (li > 1e-9 && lj > 1e-9 && (di / li).dot(dj / lj) > 0.985);
            if (!sameVert && !sameRay) continue;

            Vec3 diff = reg.points[j].position - reg.points[i].position;
            double dl = diff.norm();
            Vec3 ax = dl > 1e-9 ? Vec3(diff / dl) : (li > 1e-9 ? Vec3(di / li) : Vec3(0.0, 1.0, 0.0));
            pairs.push_back({i, j, ax});
        }
    }
    return pairs;
}

//spread stacked control points onto distinct neighbor vertices and align their contact directions
void alignSites(const Region &reg, const Mesh &seed, std::vector<int> &ptVert, std::vector<ShellContact> &contacts) {
    auto pairs = stackedSites(reg, ptVert, seed);
    if (pairs.empty()) return;

    const int nv = static_cast<int>(seed.vertices.size());
    std::vector<std::vector<int>> adj(nv);
    for (const auto &f : seed.faces) {
        adj[f[0]].push_back(f[1]);
        adj[f[0]].push_back(f[2]);
        adj[f[1]].push_back(f[0]);
        adj[f[1]].push_back(f[2]);
        adj[f[2]].push_back(f[0]);
        adj[f[2]].push_back(f[1]);
    }

    std::vector<unsigned char> used(nv, 0);
    for (int vi : ptVert) {
        if (vi >= 0 && vi < nv) used[vi] = 1;
    }

    for (const auto &pr : pairs) {
        if (pr.a < 0 || pr.b < 0 || pr.a >= static_cast<int>(contacts.size()) || pr.b >= static_cast<int>(contacts.size())) continue;
        //only align contact normals when pr.axis actually points outward along the shell normal, never sideways along a tangent
        if (std::abs(contacts[pr.a].normal.dot(pr.axis)) > 0.85) {
            contacts[pr.a].normal = (contacts[pr.a].normal.dot(pr.axis) < 0.0) ? Vec3(-pr.axis) : pr.axis;
        }
        if (std::abs(contacts[pr.b].normal.dot(pr.axis)) > 0.85) {
            contacts[pr.b].normal = (contacts[pr.b].normal.dot(pr.axis) < 0.0) ? Vec3(-pr.axis) : pr.axis;
        }

        if (ptVert[pr.a] >= 0 && ptVert[pr.a] == ptVert[pr.b]) {
            int moveIdx = (reg.points[pr.a].tightness >= reg.points[pr.b].tightness) ? pr.b : pr.a;
            int shared = ptVert[moveIdx];
            int bestNb = -1;
            double bestD2 = std::numeric_limits<double>::infinity();
            for (int nb : adj[shared]) {
                if (used[nb]) continue;
                double d2 = (seed.vertices[nb] - reg.points[moveIdx].position).squaredNorm();
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestNb = nb;
                }
            }
            if (bestNb >= 0) {
                used[bestNb] = 1;
                ptVert[moveIdx] = bestNb;
                contacts[moveIdx].vert = bestNb;
            }
        }
    }
}

//average vertex normals with neighbors a few times so inflation doesnt crease sharp edges
void smoothedNormals(Mesh &m, int passes) {
    computeNormals(m);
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
    std::vector<Vec3> tmp(nv);
    for (int p = 0; p < passes; ++p) {
        for (int i = 0; i < nv; ++i) {
            Vec3 s = m.normals[i];
            for (int j : adj[i]) s += m.normals[j];
            double len = s.norm();
            tmp[i] = len > 1e-12 ? Vec3(s / len) : m.normals[i];
        }
        m.normals.swap(tmp);
    }
}

//1 to 4 midpoint triangle subdivision so coarse bone meshes get enough resolution
//https://en.wikipedia.org/wiki/Subdivision_surface
void refineMesh(Mesh &m) {
    std::unordered_map<std::uint64_t, int> midMap;
    auto midpoint = [&](int a, int b) -> int {
        int lo = std::min(a, b);
        int hi = std::max(a, b);
        std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
        auto it = midMap.find(key);
        if (it != midMap.end()) return it->second;
        int idx = static_cast<int>(m.vertices.size());
        m.vertices.push_back(0.5 * (m.vertices[a] + m.vertices[b]));
        midMap.emplace(key, idx);
        return idx;
    };

    std::vector<Face> nextFaces;
    nextFaces.reserve(m.faces.size() * 4);
    for (const auto &f : m.faces) {
        int m01 = midpoint(f[0], f[1]);
        int m12 = midpoint(f[1], f[2]);
        int m20 = midpoint(f[2], f[0]);
        nextFaces.emplace_back(f[0], m01, m20);
        nextFaces.emplace_back(m01, f[1], m12);
        nextFaces.emplace_back(m20, m12, f[2]);
        nextFaces.emplace_back(m01, m12, m20);
    }
    m.faces.swap(nextFaces);
    computeNormals(m);
}

}

//check if any two hard pinned control points sit closer than minGap where they can fold shared edges
//fixed from last commit: ignore loose points since only stiff pins fight over a shared edge
bool hasClosePins(const Region &reg, double minGap) {
    if (reg.points.size() < 2 || minGap <= 0.0) return false;
    double gap2 = minGap * minGap;
    for (size_t i = 0; i < reg.points.size(); ++i) {
        if (reg.points[i].tightness < 0.95) continue;
        for (size_t j = i + 1; j < reg.points.size(); ++j) {
            if (reg.points[j].tightness < 0.95) continue;
            if ((reg.points[i].position - reg.points[j].position).squaredNorm() < gap2) return true;
        }
    }
    return false;
}

//inflate a single closed mesh bone outward to make a cleaner starting shell than voxels
Mesh inflateBoneSeed(const Bone &bn, double targetVol, double cs) {
    Mesh m = solidSupport(bn);
    if (m.faces.empty()) return {};

    //subdivide until longest edge is roughly near cellSize (cap at 3 rounds)
    for (int round = 0; round < 3; ++round) {
        double maxE = 0.0;
        for (const auto &f : m.faces) {
            maxE = std::max(maxE, (m.vertices[f[1]] - m.vertices[f[0]]).norm());
            maxE = std::max(maxE, (m.vertices[f[2]] - m.vertices[f[1]]).norm());
            maxE = std::max(maxE, (m.vertices[f[0]] - m.vertices[f[2]]).norm());
        }
        if (maxE <= cs * 1.5 || m.faces.size() > 6000) break;
        refineMesh(m);
    }

    smoothedNormals(m, 2);
    double pad = std::max(cs * 0.5, 1e-4);
    for (size_t i = 0; i < m.vertices.size(); ++i) m.vertices[i] += pad * m.normals[i];
    if (targetVol > enclosedVolume(m)) matchVolume(m, targetVol, 8);
    computeNormals(m);
    //concave bones can fold when pushed along normals, bail out to voxel grid if invalid
    if (!checkMesh(m).ok) return {};
    return m;
}

//sparse volume shell solver using SurfaceEnergy + active set contact projection
Mesh solveVolumeShell(const Region &reg, const Mesh &seed, double targetVol, int maxIters, const std::vector<Vec3> &supportPts, bool reduceNearbyPins, double minPinGap, VolumeLock volLock, StressReference stressRef) {
    Mesh m = seed;
    if (m.vertices.empty() || m.faces.empty()) return m;
    const int nv = static_cast<int>(m.vertices.size());

    //when retrying close pins soften the second pin in any pair closer than minPinGap
    std::vector<double> effTight(reg.points.size(), 0.0);
    for (size_t k = 0; k < reg.points.size(); ++k) effTight[k] = reg.points[k].tightness;
    if (reduceNearbyPins && minPinGap > 0.0) {
        double gap2 = minPinGap * minPinGap;
        for (size_t i = 0; i < reg.points.size(); ++i) {
            if (effTight[i] < 0.95) continue;
            for (size_t j = i + 1; j < reg.points.size(); ++j) {
                if (effTight[j] < 0.95) continue;
                if ((reg.points[i].position - reg.points[j].position).squaredNorm() < gap2) effTight[j] = 0.92;
            }
        }
    }

    Eigen::MatrixXd rest(nv, 3);
    for (int i = 0; i < nv; ++i) rest.row(i) = m.vertices[i].transpose();

    //find closest shell vertex for each control point and extra bone support contacts
    std::vector<int> ptVert(reg.points.size(), -1);
    std::vector<ShellContact> contacts;
    contacts.reserve(reg.points.size() + supportPts.size());
    auto nearestVert = [&](const Vec3 &pos) -> int {
        int best = -1;
        double bestD2 = std::numeric_limits<double>::infinity();
        for (int i = 0; i < nv; ++i) {
            double d2 = (m.vertices[i] - pos).squaredNorm();
            if (d2 < bestD2) {
                bestD2 = d2;
                best = i;
            }
        }
        return best;
    };

    SurfaceIndex seedBvh(m);
    std::vector<int> ptContactIdx(reg.points.size(), -1);
    for (size_t k = 0; k < reg.points.size(); ++k) {
        bool hardPin = effTight[k] >= 1.0 - 1e-6;
        if (effTight[k] <= 1e-6 && !seedBvh.empty() && seedBvh.signedDistance(reg.points[k].position) <= 0.0) {
            ptVert[k] = -1;
            continue;
        }
        int best = nearestVert(reg.points[k].position);
        ptVert[k] = best;
        if (best >= 0) {
            Vec3 n = (best < static_cast<int>(m.normals.size()) && m.normals[best].norm() > 1e-9) ? m.normals[best] : Vec3(0.0, 1.0, 0.0);
            if (!hardPin && !seedBvh.empty()) {
                ClosestHit hit = seedBvh.query(reg.points[k].position);
                Vec3 outDir = reg.points[k].position - hit.pt;
                if (outDir.norm() > 1e-9 && seedBvh.signedDistance(reg.points[k].position) > 0.0) n = outDir.normalized();
            }
            ptContactIdx[k] = static_cast<int>(contacts.size());
            contacts.push_back({best, reg.points[k].position, n, hardPin});
        }
    }
    if (contacts.size() == reg.points.size()) alignSites(reg, m, ptVert, contacts);

    for (const auto &sp : supportPts) {
        int best = nearestVert(sp);
        if (best >= 0) {
            Vec3 n = (best < static_cast<int>(m.normals.size()) && m.normals[best].norm() > 1e-9) ? m.normals[best] : Vec3(0.0, 1.0, 0.0);
            contacts.push_back({best, sp, n, false});
        }
    }

    std::uint64_t key = hashShell(seed);
    if (!gShellCache.valid || gShellCache.key != key || gShellCache.nv != seed.vertices.size() || gShellCache.nf != seed.faces.size() || std::abs(gShellCache.targetVol - targetVol) > 1e-12) {
        gShellCache.energy.init(m, targetVol);
        gShellCache.key = key;
        gShellCache.nv = seed.vertices.size();
        gShellCache.nf = seed.faces.size();
        gShellCache.targetVol = targetVol;
        gShellCache.valid = true;
    }
    SurfaceEnergy &en = gShellCache.energy;
    //normalize lumped mass to O(1) to match dimensionless cotangent laplacian L
    double meanM = std::max(en.mass.mean(), 1e-12);
    std::vector<std::vector<int>> vertAdj(nv);
    for (const auto &f : m.faces) {
        vertAdj[f[0]].push_back(f[1]);
        vertAdj[f[0]].push_back(f[2]);
        vertAdj[f[1]].push_back(f[0]);
        vertAdj[f[1]].push_back(f[2]);
        vertAdj[f[2]].push_back(f[0]);
        vertAdj[f[2]].push_back(f[1]);
    }
    for (auto &nb : vertAdj) { std::sort(nb.begin(), nb.end()); nb.erase(std::unique(nb.begin(), nb.end()), nb.end()); }

    Eigen::VectorXd normM = en.mass / meanM;
    double prox = 3.0;
    Eigen::VectorXd extra = prox * normM;
    auto addPointSpring = [&](Eigen::MatrixXd *rhsOut, Eigen::VectorXd *diagOut, size_t k, int vi) {
        bool hardPin = effTight[k] >= 1.0 - 1e-6;
        double ks = std::min(tightnessStiff(effTight[k]), 80.0);
        if (ks <= 0.0) return;
        if (hardPin || vertAdj[vi].empty()) {
            double w = ks * std::max(normM[vi], 0.25);
            if (diagOut) (*diagOut)[vi] += w;
            if (rhsOut) rhsOut->row(vi) += w * reg.points[k].position.transpose();
            return;
        }
        //spread intermediate springs smoothly across 1 ring patch to avoid single vertex pimples
        double centerW = 0.5 * ks * std::max(normM[vi], 0.25);
        if (diagOut) (*diagOut)[vi] += centerW;
        if (rhsOut) rhsOut->row(vi) += centerW * reg.points[k].position.transpose();
        double nbShare = (0.5 * ks) / static_cast<double>(vertAdj[vi].size());
        for (int nb : vertAdj[vi]) {
            double nw = nbShare * std::max(normM[nb], 0.25);
            if (diagOut) (*diagOut)[nb] += nw;
            if (rhsOut) rhsOut->row(nb) += nw * reg.points[k].position.transpose();
        }
    };
    for (size_t k = 0; k < reg.points.size(); ++k) {
        int vi = ptVert[k];
        if (vi >= 0) addPointSpring(nullptr, &extra, k, vi);
    }

    if (!en.factor(extra)) {
        computeNormals(m);
        return m;
    }

    //Surface mode minimizes absolute surface curvature; Displacement mode preserves rest seed detail
    Eigen::MatrixXd baseRest = (stressRef == StressReference::Displacement) ? Eigen::MatrixXd(en.base * rest) : Eigen::MatrixXd::Zero(nv, 3);
    const int iters = std::max(1, std::min(maxIters, 16));

    //vector aitken dynamic under relaxation to stop active set contacts from bouncing
    //https://en.wikipedia.org/wiki/Aitken%27s_delta-squared_process
    Eigen::MatrixXd prevR = Eigen::MatrixXd::Zero(nv, 3);
    bool havePrevR = false;
    double omega = 1.0;
    std::vector<unsigned char> warmActive(contacts.size(), 0);

    for (int it = 0; it < iters; ++it) {
        Eigen::MatrixXd curX(nv, 3);
        for (int i = 0; i < nv; ++i) curX.row(i) = m.vertices[i].transpose();

        Eigen::MatrixXd rhs = baseRest;
        for (int i = 0; i < nv; ++i) rhs.row(i) += (prox * normM[i]) * m.vertices[i].transpose();
        for (size_t k = 0; k < reg.points.size(); ++k) {
            int vi = ptVert[k];
            if (vi >= 0) addPointSpring(&rhs, nullptr, k, vi);
        }

        Eigen::MatrixXd sol = en.solve(rhs);
        Eigen::MatrixXd curR = sol - curX;
        if (havePrevR) {
            Eigen::MatrixXd diff = curR - prevR;
            double denom = diff.squaredNorm();
            if (denom > 1e-18) {
                double num = (prevR.array() * diff.array()).sum();
                //tightened clamp from [0, 2] to [0.1, 1.0] because over relaxation was folding contacts
                omega = std::clamp(-omega * num / denom, 0.1, 1.0);
            }
        }
        prevR = curR;
        havePrevR = true;

        Eigen::MatrixXd blended = curX + omega * curR;
        for (int i = 0; i < nv; ++i) m.vertices[i] = blended.row(i).transpose();
        //if any zero tightness point ended up outside after a shell step, wake up an outward contact for it
        SurfaceIndex stepBvh;
        bool builtStepBvh = false;
        for (size_t k = 0; k < reg.points.size(); ++k) {
            if (effTight[k] > 1e-6 || ptContactIdx[k] >= 0) continue;
            if (!builtStepBvh) { stepBvh = SurfaceIndex(m); builtStepBvh = true; }
            if (!stepBvh.empty() && stepBvh.signedDistance(reg.points[k].position) > 1e-5) {
                int best = nearestVert(reg.points[k].position);
                if (best >= 0) {
                    ClosestHit hit = stepBvh.query(reg.points[k].position);
                    Vec3 outDir = reg.points[k].position - hit.pt;
                    Vec3 n = outDir.norm() > 1e-9 ? Vec3(outDir.normalized()) : ((best < static_cast<int>(m.normals.size()) && m.normals[best].norm() > 1e-9) ? m.normals[best] : Vec3(0.0, 1.0, 0.0));
                    ptContactIdx[k] = static_cast<int>(contacts.size());
                    contacts.push_back({best, reg.points[k].position, n, false});
                    warmActive.push_back(1);
                }
            }
        }
        projectFactoredContacts(m, en.factors, contacts, warmActive, targetVol, 4);

        //smooth local volume transfer weight so displaced flesh bulges near contacts first
        //fixed divide by zero when default transport == 0
        if (volLock.transport > 1e-12 && targetVol > 0.0) {
            std::vector<Vec3> gV = volumeGradient(m);
            double err = targetVol - signedVolumeRaw(m);
            if (std::abs(err) > 1e-6 * std::max(targetVol, 1.0)) {
                Eigen::VectorXd wt = Eigen::VectorXd::Ones(nv);
                if (volLock.implicitFlow) {
                    Eigen::VectorXd src = Eigen::VectorXd::Zero(nv);
                    for (const auto &c : contacts) {
                        if (c.vert >= 0 && c.vert < nv) src[c.vert] += 1.0;
                    }
                    SurfaceMetric curSm = SurfaceMetric::build(m);
                    SurfaceFlow flow;
                    if (flow.init(curSm, volLock.transport)) wt = flow.diffuse(src).cwiseMax(0.05);
                } else {
                    double invT = 1.0 / volLock.transport;
                    for (const auto &c : contacts) {
                        if (c.vert >= 0 && c.vert < nv) wt[c.vert] += invT;
                    }
                }
                double denomV = 0.0;
                for (int i = 0; i < nv; ++i) denomV += wt[i] * gV[i].squaredNorm();
                if (denomV > 1e-18) {
                    double lam = 0.5 * err / denomV;
                    for (int i = 0; i < nv; ++i) m.vertices[i] += (lam * wt[i]) * gV[i];
                }
            }
        }
    }

    computeNormals(m);
    return m;
}

}
