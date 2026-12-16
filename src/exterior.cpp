#include <softvolume/animation.hpp>
#include <softvolume/exterior.hpp>
#include "internal.hpp"
#include "grid_budget.hpp"
#include "lanes.hpp"
#include "rigid_motion.hpp"
#include "reconstruction/solid_support.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_set>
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

//sample signed distance union of a connected group of solids onto a voxel grid
detail::Grid sampleGroup(const std::vector<Mesh> &solids, const std::vector<int> &grp, const std::vector<detail::SurfaceIndex> &bvhs, double cs, double clearance) {
    Box bounds;
    for (int idx : grp) bounds.extend(meshBounds(solids[idx]));
    double pad = std::max(clearance, 0.0) + cs * 3.0;
    bounds.min().array() -= pad;
    bounds.max().array() += pad;

    Vec3 szD = ((bounds.max() - bounds.min()) / cs).array().ceil() + 2.0;
    detail::requireGrid("Exterior union", szD, cs);

    detail::Grid g;
    g.cell = cs;
    g.origin = bounds.min();
    g.size = szD.cast<int>();
    g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

    for (int z = 0; z < g.size.z(); ++z) {
        for (int y = 0; y < g.size.y(); ++y) {
            for (int x = 0; x < g.size.x(); ++x) {
                Vec3 p = g.point(x, y, z);
                double d = 1e30;
                for (int idx : grp) d = std::min(d, bvhs[idx].signedDistance(p) - clearance);
                g.values[g.index(x, y, z)] = d;
            }
        }
    }
    return g;
}

//flood fill exterior air along tet edges (axis + face/body diagonals of kuhn tets) so narrow diagonal toe gaps stay open
//https://en.wikipedia.org/wiki/Flood_fill
void sealedAir(detail::Grid &g) {
    if (g.values.empty() || g.size.minCoeff() <= 0) return;
    const int nx = g.size.x();
    const int ny = g.size.y();
    const int nz = g.size.z();
    const int plane = nx * ny;

    //14 kuhn tet edge directions (6 axis + 6 face diagonals + 2 main body diagonals)
    static constexpr int dirs[14][3] = { {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {1, 1, 0}, {-1, -1, 0}, {1, 0, 1}, {-1, 0, -1}, {0, 1, 1}, {0, -1, -1}, {1, 1, 1}, {-1, -1, -1} };

    std::vector<unsigned char> openAir(g.values.size(), 0);
    std::vector<int> stk;
    auto push = [&](int idx) {
        if (!openAir[idx] && g.values[idx] >= 0.0) {
            openAir[idx] = 1;
            stk.push_back(idx);
        }
    };

    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                if (x == 0 || y == 0 || z == 0 || x == nx - 1 || y == ny - 1 || z == nz - 1) push(g.index(x, y, z));
            }
        }
    }

    while (!stk.empty()) {
        int cur = stk.back();
        stk.pop_back();
        int x = cur % nx;
        int y = (cur / nx) % ny;
        int z = cur / plane;
        for (const auto &d : dirs) {
            int xx = x + d[0];
            int yy = y + d[1];
            int zz = z + d[2];
            if (xx >= 0 && xx < nx && yy >= 0 && yy < ny && zz >= 0 && zz < nz) push(g.index(xx, yy, zz));
        }
    }

    for (size_t i = 0; i < g.values.size(); ++i) {
        if (!openAir[i] && g.values[i] >= 0.0) g.values[i] = -std::max(g.values[i], 1e-6);
    }
}

//project extracted exterior vertices tightly onto the exact union boundary of the underlying solids
struct Enclosure {
    std::vector<const detail::SurfaceIndex *> parts;
    double clearance = 0.0;

    void tighten(Mesh &m, int iters) const {
        if (parts.empty() || m.vertices.empty()) return;
        for (int it = 0; it < iters; ++it) {
            for (auto &v : m.vertices) {
                double bestSd = 1e30;
                detail::ContactHit bestHit;
                for (const auto *bvh : parts) {
                    detail::ContactHit hit = bvh->queryContact(v);
                    double sd = hit.signedDist - clearance;
                    if (sd < bestSd) {
                        bestSd = sd;
                        bestHit = hit;
                    }
                }
                if (bestHit.face >= 0) v = bestHit.pt + clearance * bestHit.normal;
            }
            detail::relaxMesh(m, 1, 0.15);
        }
        detail::computeNormals(m);
    }
};

//compute outward normal lift needed at one skin vertex against all obstacle solids
double liftSample(const Vec3 &p, const Vec3 &n, const std::vector<detail::SurfaceIndex> &obsBvhs,
                  const std::vector<Box> &obsBoxes, double clearance) {
    double need = 0.0;
    for (size_t i = 0; i < obsBvhs.size(); ++i) {
        if (!obsBoxes[i].contains(p)) continue;
        const auto &bvh = obsBvhs[i];
        detail::ContactHit hit = bvh.queryContact(p);
        double pen = clearance - hit.signedDist;
        if (pen > 0.0) {
            double proj = (hit.pt + clearance * hit.normal - p).dot(n);
            need = std::max(need, std::max(pen, proj));
        }
    }
    return need;
}

//smoothly diffuse sharp local lifts to surrounding ring vertices without losing peak height
void spreadLift(const Mesh &m, std::vector<double> &lift, int passes) {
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
    std::vector<double> next(nv, 0.0);
    for (int p = 0; p < passes; ++p) {
        for (int i = 0; i < nv; ++i) {
            if (adj[i].empty()) {
                next[i] = lift[i];
                continue;
            }
            double avg = 0.0;
            for (int j : adj[i]) avg += lift[j];
            avg /= static_cast<double>(adj[i].size());
            next[i] = std::max(lift[i], 0.5 * lift[i] + 0.5 * avg);
        }
        lift.swap(next);
    }
}

//broad phase filter skipping obstacles whose padded bounding boxes do not even touch the base skin
struct LiftContacts {
    std::vector<Box> obsBoxes;
    std::vector<int> activeObs;

    void filter(const Mesh &skin, const std::vector<Mesh> &obstacles, double clearance) {
        Box skinBox = meshBounds(skin);
        skinBox.min().array() -= std::max(clearance, 0.0) + 1e-4;
        skinBox.max().array() += std::max(clearance, 0.0) + 1e-4;

        obsBoxes.resize(obstacles.size());
        activeObs.clear();
        for (size_t i = 0; i < obstacles.size(); ++i) {
            obsBoxes[i] = meshBounds(obstacles[i]);
            if (!obstacles[i].faces.empty() && obsBoxes[i].intersects(skinBox)) activeObs.push_back(static_cast<int>(i));
        }
    }
};

//reusable workspace across animated skin frames: refits obstacle bvhs and carries rigid base motion
//2d yz triangle binning for fast +X ray parity queries in Visual skin mode
//https://en.wikipedia.org/wiki/Grid_(spatial_index)
struct SkinRays {
    struct FaceRect {
        int y0 = 0;
        int y1 = -1;
        int z0 = 0;
        int z1 = -1;
    };

    Vec3 lo = Vec3::Zero();
    Vec3 hi = Vec3::Zero();
    int ny = 32;
    int nz = 32;
    double invX = 1.0;
    double invY = 1.0;
    double invZ = 1.0;
    std::vector<std::vector<int>> bins;
    //64 slice swept x occupancy bitmask per yz bin for instant ray pruning
    //https://en.wikipedia.org/wiki/Bit_field
    std::vector<std::uint64_t> binMask;
    std::vector<FaceRect> faceRects;
    const Mesh *mesh = nullptr;

    void clear() {
        bins.clear();
        binMask.clear();
        faceRects.clear();
        mesh = nullptr;
    }

    std::uint64_t xRangeMask(double minX, double maxX) const {
        int s0 = std::clamp(static_cast<int>(std::floor((minX - lo.x()) * invX)), 0, 63);
        int s1 = std::clamp(static_cast<int>(std::floor((maxX - lo.x()) * invX)), 0, 63);
        std::uint64_t hiBit = (s1 == 63) ? ~std::uint64_t(0) : ((std::uint64_t(1) << (s1 + 1)) - 1);
        std::uint64_t loBit = (s0 == 0) ? std::uint64_t(0) : ((std::uint64_t(1) << s0) - 1);
        return hiBit ^ loBit;
    }

    void markSwept(const Mesh &m, int fi, const FaceRect &r) {
        const Face &f = m.faces[fi];
        double minX = std::min({m.vertices[f[0]].x(), m.vertices[f[1]].x(), m.vertices[f[2]].x()});
        double maxX = std::max({m.vertices[f[0]].x(), m.vertices[f[1]].x(), m.vertices[f[2]].x()});
        std::uint64_t msk = xRangeMask(minX, maxX);
        for (int iz = r.z0; iz <= r.z1; ++iz) {
            for (int iy = r.y0; iy <= r.y1; ++iy) binMask[static_cast<size_t>(iz) * ny + iy] |= msk;
        }
    }

    FaceRect rectFor(const Mesh &m, int fi) const {
        const Face &f = m.faces[fi];
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b0 = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        FaceRect r;
        r.y0 = std::clamp(static_cast<int>(std::floor((std::min({a.y(), b0.y(), c.y()}) - lo.y()) * invY)), 0, ny - 1);
        r.y1 = std::clamp(static_cast<int>(std::floor((std::max({a.y(), b0.y(), c.y()}) - lo.y()) * invY)), 0, ny - 1);
        r.z0 = std::clamp(static_cast<int>(std::floor((std::min({a.z(), b0.z(), c.z()}) - lo.z()) * invZ)), 0, nz - 1);
        r.z1 = std::clamp(static_cast<int>(std::floor((std::max({a.z(), b0.z(), c.z()}) - lo.z()) * invZ)), 0, nz - 1);
        return r;
    }

    void build(const Mesh &m) {
        mesh = &m;
        Box b = meshBounds(m);
        Vec3 ext = b.sizes();
        double pad = std::max(ext.maxCoeff() * 0.05, 1e-3);
        lo = b.min();
        hi = b.max();
        lo.array() -= pad;
        hi.array() += pad;

        //quantise 2d bin counts to match yz aspect ratio instead of fixed 32x32
        double sy = std::max(hi.y() - lo.y(), 1e-6);
        double sz = std::max(hi.z() - lo.z(), 1e-6);
        double ratio = std::clamp(sy / sz, 0.125, 8.0);
        double target = std::clamp(static_cast<double>(m.faces.size()) * 0.5, 64.0, 2048.0);
        ny = std::clamp(static_cast<int>(std::round(std::sqrt(target * ratio))), 8, 128);
        nz = std::clamp(static_cast<int>(std::round(std::sqrt(target / ratio))), 8, 128);
        invX = 64.0 / std::max(hi.x() - lo.x(), 1e-6);
        invY = static_cast<double>(ny) / sy;
        invZ = static_cast<double>(nz) / sz;

        bins.assign(static_cast<size_t>(ny) * static_cast<size_t>(nz), {});
        binMask.assign(static_cast<size_t>(ny) * static_cast<size_t>(nz), 0);
        faceRects.resize(m.faces.size());
        for (int fi = 0; fi < static_cast<int>(m.faces.size()); ++fi) {
            FaceRect r = rectFor(m, fi);
            faceRects[fi] = r;
            for (int iz = r.z0; iz <= r.z1; ++iz) {
                for (int iy = r.y0; iy <= r.y1; ++iy) bins[static_cast<size_t>(iz) * ny + iy].push_back(fi);
            }
            markSwept(m, fi, r);
        }
    }

    //incremental local bin edit when moving skin stays within existing padded bounds
    void fill(const Mesh &m) {
        if (bins.empty() || faceRects.size() != m.faces.size()) {
            build(m);
            return;
        }
        Box b = meshBounds(m);
        if ((b.min().array() < lo.array()).any() || (b.max().array() > hi.array()).any()) {
            build(m);
            return;
        }
        mesh = &m;
        for (int fi = 0; fi < static_cast<int>(m.faces.size()); ++fi) {
            FaceRect oldR = faceRects[fi];
            FaceRect newR = rectFor(m, fi);
            if (oldR.y0 == newR.y0 && oldR.y1 == newR.y1 && oldR.z0 == newR.z0 && oldR.z1 == newR.z1) continue;
            for (int iz = oldR.z0; iz <= oldR.z1; ++iz) {
                for (int iy = oldR.y0; iy <= oldR.y1; ++iy) {
                    auto &cell = bins[static_cast<size_t>(iz) * ny + iy];
                    cell.erase(std::remove(cell.begin(), cell.end(), fi), cell.end());
                }
            }
            for (int iz = newR.z0; iz <= newR.z1; ++iz) {
                for (int iy = newR.y0; iy <= newR.y1; ++iy) bins[static_cast<size_t>(iz) * ny + iy].push_back(fi);
            }
            faceRects[fi] = newR;
            markSwept(m, fi, newR);
        }
    }

    bool inside(const Vec3 &p) const {
        if (!mesh || bins.empty()) return false;
        if (p.x() < lo.x() || p.x() > hi.x() || p.y() < lo.y() || p.y() > hi.y() || p.z() < lo.z() || p.z() > hi.z()) return false;
        int iy = std::clamp(static_cast<int>(std::floor((p.y() - lo.y()) * invY)), 0, ny - 1);
        int iz = std::clamp(static_cast<int>(std::floor((p.z() - lo.z()) * invZ)), 0, nz - 1);
        size_t bIdx = static_cast<size_t>(iz) * ny + iy;
        int sx = std::clamp(static_cast<int>(std::floor((p.x() - lo.x()) * invX)), 0, 63);
        if ((binMask[bIdx] >> sx) == 0) return false;
        const auto &cell = bins[bIdx];

        const Vec3 dir(1.0, 0.0, 0.0);
        int hits = 0;
        for (int fi : cell) {
            const Face &f = mesh->faces[fi];
            const Vec3 &a = mesh->vertices[f[0]];
            const Vec3 &b0 = mesh->vertices[f[1]];
            const Vec3 &c = mesh->vertices[f[2]];
            Vec3 e1 = b0 - a;
            Vec3 e2 = c - a;
            Vec3 h = dir.cross(e2);
            double det = e1.dot(h);
            if (std::abs(det) < 1e-12) continue;
            double inv = 1.0 / det;
            Vec3 s = p - a;
            double u = inv * s.dot(h);
            if (u < 0.0 || u > 1.0) continue;
            Vec3 q = s.cross(e1);
            double v = inv * dir.dot(q);
            if (v < 0.0 || u + v > 1.0) continue;
            if (inv * e2.dot(q) > 0.0) hits++;
        }
        return (hits & 1) != 0;
    }
};

//median partition obstacle vertices into small bounding sphere skip groups
//https://en.wikipedia.org/wiki/Bounding_sphere
struct ObstacleGroups {
    struct Block {
        Vec3 center = Vec3::Zero();
        double rad = 0.0;
        int start = 0;
        int end = 0;
    };

    std::vector<int> order;
    std::vector<Block> blocks;

    void partition(const std::vector<Vec3> &verts, int lo, int hi) {
        if (hi - lo <= 16) {
            Box b;
            for (int i = lo; i < hi; ++i) b.extend(verts[order[i]]);
            Vec3 c = b.center();
            double r2 = 0.0;
            for (int i = lo; i < hi; ++i) r2 = std::max(r2, (verts[order[i]] - c).squaredNorm());
            blocks.push_back({c, std::sqrt(r2), lo, hi});
            return;
        }
        Box b;
        for (int i = lo; i < hi; ++i) b.extend(verts[order[i]]);
        Vec3 ext = b.sizes();
        int ax = 0;
        if (ext.y() > ext.x()) ax = 1;
        if (ext.z() > ext[ax]) ax = 2;
        int mid = lo + (hi - lo) / 2;
        std::nth_element(order.begin() + lo, order.begin() + mid, order.begin() + hi, [&](int a, int b0) { return verts[a][ax] < verts[b0][ax]; });
        partition(verts, lo, mid);
        partition(verts, mid, hi);
    }

    void build(const Mesh &obs) {
        order.resize(obs.vertices.size());
        blocks.clear();
        for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
        if (!order.empty()) partition(obs.vertices, 0, static_cast<int>(order.size()));
    }

    bool covered(const Block &blk, const SkinRays &rays, const detail::SurfaceIndex &skinBvh, double clearance) const {
        if (!rays.inside(blk.center)) return false;
        return skinBvh.unsignedDistance(blk.center) > blk.rad + clearance;
    }

    std::vector<Vec3> exposed(const Mesh &obs, const SkinRays &rays, const detail::SurfaceIndex &skinBvh, double clearance) const {
        std::vector<Vec3> out;
        for (const auto &blk : blocks) {
            if (covered(blk, rays, skinBvh, clearance)) continue;
            for (int i = blk.start; i < blk.end; ++i) {
                const Vec3 &p = obs.vertices[order[i]];
                if (!rays.inside(p) || skinBvh.unsignedDistance(p) <= clearance) out.push_back(p);
            }
        }
        return out;
    }
};

//lift only obstacle samples that can be near or outside the current skin
void liftContactGrouped(Mesh &skin, const std::vector<Mesh> &obstacles, double clearance) {
    if (skin.faces.empty() || obstacles.empty()) return;
    detail::SurfaceIndex skinBvh;
    if (!detail::verifiedPose(skin, skinBvh)) skinBvh = detail::SurfaceIndex(skin);
    std::vector<std::vector<double>> byObstacle(obstacles.size(), std::vector<double>(skin.vertices.size(), 0.0));

    detail::parallelFor(static_cast<int>(obstacles.size()), [&](int oi) {
        const auto &obs = obstacles[oi];
        auto &extra = byObstacle[oi];
        ObstacleGroups groups;
        groups.build(obs);
        for (const auto &block : groups.blocks) {
            double centerDist = skinBvh.signedDistance(block.center);
            if (centerDist < -(block.rad + clearance)) continue;
            for (int i = block.start; i < block.end; ++i) {
                const Vec3 &ov = obs.vertices[groups.order[i]];
                detail::ContactHit hit = skinBvh.queryContact(ov);
                double protrude = hit.signedDist + clearance;
                if (protrude <= 0.0 || hit.face < 0) continue;

                const Face &f = skin.faces[hit.face];
                double wSum = std::max(hit.bary.squaredNorm(), 1e-6);
                for (int k = 0; k < 3; ++k) {
                    double w = std::clamp(hit.bary[k], 0.0, 1.0);
                    double need = protrude * (w / wSum);
                    extra[f[k]] = std::max(extra[f[k]], need);
                }
            }
        }
    });

    for (size_t i = 0; i < skin.vertices.size(); ++i) {
        double extra = 0.0;
        for (const auto &part : byObstacle) extra = std::max(extra, part[i]);
        if (extra > 0.0) skin.vertices[i] += extra * skin.normals[i];
    }
    detail::computeNormals(skin);
}

struct SkinWorkspace {
    LiftContacts broad;
    SkinRays rays;
    std::vector<detail::SurfaceIndex> obsBvhs;
    std::vector<Vec3> prevBase;
    std::vector<double> prevLift;
    std::vector<double> lift;
    std::uint64_t prevTopoHash = 0;

    static std::uint64_t hashTopo(const Mesh &m) {
        std::uint64_t h = 14695981039346656037ULL;
        auto mix = [&](std::uint64_t v) { h ^= v; h *= 1099511628211ULL; };
        mix(static_cast<std::uint64_t>(m.vertices.size()));
        mix(static_cast<std::uint64_t>(m.faces.size()));
        for (const auto &f : m.faces) {
            mix(static_cast<std::uint64_t>(f[0]));
            mix(static_cast<std::uint64_t>(f[1]));
            mix(static_cast<std::uint64_t>(f[2]));
        }
        return h;
    }

    //reset cached rays and history whenever base mesh topology changes
    void syncTopology(const Mesh &base) {
        std::uint64_t h = hashTopo(base);
        if (h != prevTopoHash) {
            rays.clear();
            prevBase.clear();
            prevLift.clear();
            prevTopoHash = h;
        }
    }

    void prepareObstacles(const std::vector<Mesh> &obstacles) {
        obsBvhs.resize(obstacles.size());
        for (int idx : broad.activeObs) {
            if (!obsBvhs[idx].refit(obstacles[idx])) obsBvhs[idx] = detail::SurfaceIndex(obstacles[idx]);
        }
    }

    //carry previous frame scalar lifts forward if base topology stayed identical and moved mostly rigidly
    void seedFromHistory(const Mesh &base) {
        lift.assign(base.vertices.size(), 0.0);
        if (prevBase.size() == base.vertices.size() && prevLift.size() == base.vertices.size()) {
            detail::RigidMotion rm = detail::fitRigidMotion(prevBase, base.vertices);
            double maxErr = 0.0;
            for (size_t i = 0; i < base.vertices.size(); ++i) maxErr = std::max(maxErr, (rm.apply(prevBase[i]) - base.vertices[i]).norm());
            if (maxErr < 0.05) {
                for (size_t i = 0; i < lift.size(); ++i) lift[i] = 0.5 * prevLift[i];
            }
        }
    }

    void remember(const Mesh &base) {
        prevBase = base.vertices;
        prevLift = lift;
    }
};

thread_local SkinWorkspace gSkinWs;

//fast visual skin prototype: lift a copy of the base flesh mesh over protruding muscles without voxel remeshing
Mesh liftSheet(const Mesh &baseFlesh, const std::vector<Mesh> &obstacles, double clearance) {
    Mesh skin = baseFlesh;
    if (skin.vertices.empty() || obstacles.empty()) return skin;
    if (skin.normals.size() != skin.vertices.size()) detail::computeNormals(skin);

    auto &ws = gSkinWs;
    ws.broad.filter(skin, obstacles, clearance);
    if (ws.broad.activeObs.empty()) return skin;

    ws.prepareObstacles(obstacles);
    ws.seedFromHistory(skin);

    std::vector<detail::SurfaceIndex> activeBvhs;
    std::vector<Mesh> activeMeshes;
    std::vector<Box> activeBoxes;
    activeBvhs.reserve(ws.broad.activeObs.size());
    activeMeshes.reserve(ws.broad.activeObs.size());
    activeBoxes.reserve(ws.broad.activeObs.size());
    for (int idx : ws.broad.activeObs) {
        activeBvhs.push_back(ws.obsBvhs[idx]);
        activeMeshes.push_back(obstacles[idx]);
        Box box = meshBounds(obstacles[idx]);
        box.min().array() -= std::max(clearance, 0.0);
        box.max().array() += std::max(clearance, 0.0);
        activeBoxes.push_back(box);
    }

    const int nv = static_cast<int>(skin.vertices.size());
    if (nv >= 256) {
        detail::parallelFor(nv, [&](int i) {
            double need = liftSample(skin.vertices[i], skin.normals[i], activeBvhs, activeBoxes, clearance);
            ws.lift[i] = std::max(ws.lift[i], need);
        });
    } else {
        for (int i = 0; i < nv; ++i) {
            double need = liftSample(skin.vertices[i], skin.normals[i], activeBvhs, activeBoxes, clearance);
            ws.lift[i] = std::max(ws.lift[i], need);
        }
    }
    spreadLift(skin, ws.lift, 3);

    for (size_t i = 0; i < skin.vertices.size(); ++i) skin.vertices[i] += ws.lift[i] * skin.normals[i];
    detail::computeNormals(skin);
    liftContactGrouped(skin, activeMeshes, clearance);
    ws.remember(baseFlesh);
    return skin;
}

//interactive Visual skin wrap: lift copies of flesh meshes over protruding bones and extra solids using SkinRays + ObstacleGroups
SkinResult visualSkin(const SkinRequest &req) {
    SkinResult out;
    std::vector<Mesh> obstacles;
    std::vector<Mesh> boneSolids(req.bones.size());
    detail::parallelFor(static_cast<int>(req.bones.size()), [&](int i) {
        boneSolids[i] = detail::solidSupport(req.bones[i]);
    });
    for (auto &sol : boneSolids) {
        if (!sol.faces.empty()) obstacles.push_back(std::move(sol));
    }
    for (const auto &ex : req.extraSolids) {
        if (!ex.mesh.faces.empty()) obstacles.push_back(ex.mesh);
    }

    if (req.flesh.empty()) {
        for (const auto &obs : obstacles) appendInto(out.skin, obs);
        return out;
    }

    for (const auto &rr : req.flesh) {
        if (rr.mesh.faces.empty()) continue;
        gSkinWs.syncTopology(rr.mesh);
        Mesh lifted = liftSheet(rr.mesh, obstacles, req.clearance);

        //fast second pass using SkinRays + ObstacleGroups to catch any remaining exposed obstacle points
        if (!obstacles.empty()) {
            gSkinWs.rays.fill(lifted);
            detail::SurfaceIndex skinBvh;
            if (!detail::verifiedPose(lifted, skinBvh)) skinBvh = detail::SurfaceIndex(lifted);
            std::vector<std::vector<double>> byObstacle(obstacles.size(), std::vector<double>(lifted.vertices.size(), 0.0));

            detail::parallelFor(static_cast<int>(obstacles.size()), [&](int oi) {
                const auto &obs = obstacles[oi];
                auto &extra = byObstacle[oi];
                ObstacleGroups og;
                og.build(obs);
                auto pts = og.exposed(obs, gSkinWs.rays, skinBvh, req.clearance);
                for (const auto &pt : pts) {
                    detail::ContactHit hit = skinBvh.queryContact(pt);
                    double protrude = hit.signedDist + req.clearance;
                    if (protrude <= 0.0 || hit.face < 0) continue;
                    const Face &f = lifted.faces[hit.face];
                    double wSum = std::max(hit.bary.squaredNorm(), 1e-6);
                    for (int k = 0; k < 3; ++k) {
                        double w = std::clamp(hit.bary[k], 0.0, 1.0);
                        extra[f[k]] = std::max(extra[f[k]], protrude * (w / wSum));
                    }
                }
            });
            bool moved = false;
            for (size_t i = 0; i < lifted.vertices.size(); ++i) {
                double extra = 0.0;
                for (const auto &part : byObstacle) extra = std::max(extra, part[i]);
                if (extra > 0.0) {
                    lifted.vertices[i] += extra * lifted.normals[i];
                    moved = true;
                }
            }
            if (moved) detail::computeNormals(lifted);
        }
        appendInto(out.skin, lifted);
    }
    return out;
}

}

ExteriorResult buildExteriorSolid(const std::vector<Mesh> &solids, const ExteriorOptions &opts) {
    ExteriorResult res;
    if (solids.empty()) return res;

    auto groups = solidComponents(solids, std::max(opts.clearance, 0.0) + opts.cellSize);
    res.components = static_cast<int>(groups.size());

    for (const auto &grp : groups) {
        if (grp.size() == 1 && opts.clearance <= 0.0) {
            appendInto(res.mesh, solids[grp[0]]);
            continue;
        }

        //shift connected group to local origin around zero so big world coordinates keep full precision
        Box grpBox;
        for (int idx : grp) grpBox.extend(meshBounds(solids[idx]));
        Vec3 shift = grpBox.center();

        std::vector<Mesh> localSolids;
        std::vector<detail::SurfaceIndex> localBvhs;
        std::vector<int> localIdx;
        localSolids.reserve(grp.size());
        localBvhs.reserve(grp.size());
        localIdx.reserve(grp.size());
        for (int idx : grp) {
            Mesh copy = solids[idx];
            for (auto &v : copy.vertices) v -= shift;
            localBvhs.emplace_back(copy);
            localIdx.push_back(static_cast<int>(localSolids.size()));
            localSolids.push_back(std::move(copy));
        }

        detail::Grid g = sampleGroup(localSolids, localIdx, localBvhs, opts.cellSize, opts.clearance);
        sealedAir(g);
        detail::disambiguateGrid(g, 0.0);
        Mesh m = detail::extractSurfaceNets(g, 0.0);
        detail::relaxMesh(m, 2, 0.25);

        Enclosure enc;
        enc.clearance = opts.clearance;
        for (const auto &bvh : localBvhs) enc.parts.push_back(&bvh);
        enc.tighten(m, 2);

        for (auto &v : m.vertices) v += shift;
        appendInto(res.mesh, m);
    }
    return res;
}

ExteriorResult buildSkinExterior(const std::vector<Mesh> &solids, const ExteriorOptions &opts) {
    return buildExteriorSolid(solids, opts);
}

bool SkinResult::ok() const {
    for (const auto &d : diagnostics) {
        if (d.error) return false;
    }
    return true;
}

//checked skin wrap: union flesh shells, closed bones, and extra muscle solids on exterior grid
SkinResult wrapSkin(const SkinRequest &req) {
    SkinResult out;
    if (!std::isfinite(req.clearance) || req.clearance < 0.0) {
        out.diagnostics.push_back({"exterior_clearance", "skin clearance must be finite and >= 0", 0, 0, true});
    }
    if (!std::isfinite(req.cellSize) || req.cellSize <= 0.0) {
        out.diagnostics.push_back({"bad_skin_cell", "skin cellSize must be finite and positive", 0, 0, true});
    }

    std::unordered_set<Id> regionIds;
    for (const auto &rr : req.flesh) regionIds.insert(rr.id);
    std::vector<unsigned char> invalidExtra(req.extraSolids.size(), 0);
    detail::parallelFor(static_cast<int>(req.extraSolids.size()), [&](int i) {
        const auto &ex = req.extraSolids[i];
        if (!ex.mesh.faces.empty()) invalidExtra[i] = !detail::checkMesh(ex.mesh).ok;
    });
    for (size_t i = 0; i < req.extraSolids.size(); ++i) {
        const auto &ex = req.extraSolids[i];
        if (ex.ownerRegion != 0 && !regionIds.count(ex.ownerRegion)) {
            out.diagnostics.push_back({"bad_solid_owner", "extra solid references unknown owner region id", ex.ownerRegion, ex.id, true});
        }
        if (invalidExtra[i]) {
            out.diagnostics.push_back({"invalid_extra_solid", "extra solid mesh is not a valid closed solid", ex.ownerRegion, ex.id, true});
        }
    }
    if (!out.ok()) return out;

    if (req.quality == SkinQuality::Visual) return visualSkin(req);

    std::vector<Mesh> solids;
    solids.reserve(req.flesh.size() + req.bones.size() + req.extraSolids.size());

    for (const auto &rr : req.flesh) {
        if (!rr.mesh.faces.empty()) solids.push_back(rr.mesh);
    }
    for (const auto &bn : req.bones) {
        Mesh sol = detail::solidSupport(bn);
        if (!sol.faces.empty()) solids.push_back(std::move(sol));
    }
    for (const auto &ex : req.extraSolids) {
        if (!ex.mesh.faces.empty()) solids.push_back(ex.mesh);
    }

    if (solids.empty()) {
        out.diagnostics.push_back({"empty_skin_input", "wrapSkin received no valid closed solids", 0, 0, true});
        return out;
    }

    ExteriorOptions opts;
    opts.cellSize = req.cellSize;
    opts.clearance = req.clearance;
    ExteriorResult ext = buildSkinExterior(solids, opts);
    out.skin = std::move(ext.mesh);
    out.diagnostics.insert(out.diagnostics.end(), ext.diagnostics.begin(), ext.diagnostics.end());
    return out;
}

}
