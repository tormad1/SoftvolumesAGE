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
#include <unordered_map>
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

    std::vector<Box> solidBoxes(bvhs.size());
    for (int idx : grp) solidBoxes[idx] = meshBounds(solids[idx]);
    const double cutoff = std::max(cs * 3.0, 1e-3);

    detail::parallelFor(g.size.z(), [&](int z) {
        for (int y = 0; y < g.size.y(); ++y) {
            for (int x = 0; x < g.size.x(); ++x) {
                Vec3 p = g.point(x, y, z);
                double d = cutoff;
                for (int idx : grp) {
                    const Box &sb = solidBoxes[idx];
                    double dx = std::max({sb.min().x() - p.x(), 0.0, p.x() - sb.max().x()});
                    double dy = std::max({sb.min().y() - p.y(), 0.0, p.y() - sb.max().y()});
                    double dz = std::max({sb.min().z() - p.z(), 0.0, p.z() - sb.max().z()});
                    //aabb exterior distance is an exact lower bound on signed distance
                    double lb = std::sqrt(dx * dx + dy * dy + dz * dz) - clearance;
                    if (lb >= d) continue;
                    d = std::min(d, bvhs[idx].signedDistance(p) - clearance);
                }
                g.values[g.index(x, y, z)] = d;
            }
        }
    });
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
            double alignW = (hit.signedDist < 0.0) ? 1.0 : std::clamp((n.dot(hit.normal) - 0.10) / 0.25, 0.0, 1.0);
            if (alignW > 0.0) {
                double proj = (hit.pt + clearance * hit.normal - p).dot(n);
                if (proj > 0.0) need = std::max(need, alignW * std::max(pen, proj));
            }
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

//partition obstacle points into local patches so visual skin needs fewer contacts
struct ObstacleGroups {
    struct Block {
        int start = 0;
        int end = 0;
    };

    std::vector<int> order;
    std::vector<Block> blocks;

    void partition(const std::vector<Vec3> &verts, int lo, int hi) {
        if (hi - lo <= 4) {
            blocks.push_back({lo, hi});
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

    std::vector<detail::ContactHit> contacts(const Mesh &obs, const detail::SurfaceIndex &skinBvh, const Box &skinBox, double clearance, double &weightOut) const {
        std::vector<detail::ContactHit> out;
        weightOut = 0.0;
        double minSd = 1e30;
        for (const auto &blk : blocks) {
            const int mid = (blk.start + blk.end - 1) / 2;
            const int probes[3] = {blk.start, mid, blk.end - 1};
            for (int k = 0; k < 3; ++k) {
                if (k > 0 && probes[k] == probes[k - 1]) continue;
                const Vec3 &p = obs.vertices[order[probes[k]]];
                //ignore obstacle patches belonging to another limb segment outside this region's skin box
                if (!skinBox.contains(p)) continue;
                detail::ContactHit hit = skinBvh.queryContact(p);
                if (hit.face >= 0) {
                    minSd = std::min(minSd, hit.signedDist);
                    if (hit.signedDist + clearance > 0.0) out.push_back(std::move(hit));
                }
            }
        }
        //only react when the obstacle penetrates inside or grazes within 0.5mm of this flesh shell
        weightOut = std::clamp((0.0005 - minSd) / 0.0020, 0.0, 1.0);
        if (weightOut <= 0.0) out.clear();
        return out;
    }
};

struct SkinWorkspace {
    struct ExtraCheck {
        std::vector<Face> faces;
        size_t vertexCount = 0;
        bool ready = false;
    };

    struct SkinBvh {
        Id region = 0;
        detail::SurfaceIndex bvh;
    };

    struct RegionHistory {
        std::uint64_t prevTopoHash = 0;
        std::vector<Vec3> prevBase;
        std::vector<double> prevLift;
        std::vector<double> prevExtra;
    };

    LiftContacts broad;
    std::vector<detail::SurfaceIndex> obsBvhs;
    std::unordered_map<Id, RegionHistory> historyByRegion;
    std::vector<double> lift;
    std::vector<SkinBvh> skinBvhs;
    std::vector<ObstacleGroups> obstacleGroups;
    std::vector<ExtraCheck> extraChecks;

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

    //reset per region history whenever that region's mesh topology changes
    RegionHistory &syncTopology(Id regionId, const Mesh &base) {
        RegionHistory &hist = historyByRegion[regionId];
        std::uint64_t h = hashTopo(base);
        if (h != hist.prevTopoHash) {
            hist.prevBase.clear();
            hist.prevLift.clear();
            hist.prevExtra.clear();
            hist.prevTopoHash = h;
        }
        return hist;
    }

    void prepareObstacles(const std::vector<Mesh> &obstacles) {
        obsBvhs.resize(obstacles.size());
        for (int idx : broad.activeObs) {
            if (!obsBvhs[idx].refit(obstacles[idx])) obsBvhs[idx] = detail::SurfaceIndex(obstacles[idx]);
        }
    }

    //carry previous frame scalar lifts forward per region when topology stayed identical
    void seedFromHistory(const RegionHistory &hist, const Mesh &base) {
        lift.assign(base.vertices.size(), 0.0);
        if (hist.prevBase.size() == base.vertices.size() && hist.prevLift.size() == base.vertices.size()) {
            detail::RigidMotion rm = detail::fitRigidMotion(hist.prevBase, base.vertices);
            double maxErr = 0.0;
            for (size_t i = 0; i < base.vertices.size(); ++i) maxErr = std::max(maxErr, (rm.apply(hist.prevBase[i]) - base.vertices[i]).norm());
            if (maxErr < 0.05) {
                for (size_t i = 0; i < lift.size(); ++i) lift[i] = 0.35 * hist.prevLift[i];
            }
        }
    }

    void remember(RegionHistory &hist, const Mesh &base) {
        hist.prevBase = base.vertices;
        hist.prevLift = lift;
    }
};

thread_local SkinWorkspace gSkinWs;

//fast visual skin prototype: lift a copy of the base flesh mesh over protruding muscles without voxel remeshing
Mesh liftSheet(Id regionId, const Mesh &baseFlesh, const std::vector<Mesh> &obstacles, double clearance) {
    Mesh skin = baseFlesh;
    if (skin.vertices.empty() || obstacles.empty()) return skin;
    if (skin.normals.size() != skin.vertices.size()) detail::computeNormals(skin);

    auto &ws = gSkinWs;
    auto &hist = ws.syncTopology(regionId, baseFlesh);
    ws.broad.filter(skin, obstacles, clearance);
    if (ws.broad.activeObs.empty()) return skin;

    ws.prepareObstacles(obstacles);
    ws.seedFromHistory(hist, skin);

    std::vector<detail::SurfaceIndex> activeBvhs;
    std::vector<Box> activeBoxes;
    activeBvhs.reserve(ws.broad.activeObs.size());
    activeBoxes.reserve(ws.broad.activeObs.size());
    for (int idx : ws.broad.activeObs) {
        activeBvhs.push_back(ws.obsBvhs[idx]);
        Box box = meshBounds(obstacles[idx]);
        box.min().array() -= std::max(clearance, 0.0);
        box.max().array() += std::max(clearance, 0.0);
        activeBoxes.push_back(box);
    }

    const int nv = static_cast<int>(skin.vertices.size());
    if (nv >= 256) {
        detail::parallelFor(nv, [&](int i) {
            double need = liftSample(skin.vertices[i], skin.normals[i], activeBvhs, activeBoxes, clearance);
            ws.lift[i] = ws.lift[i] > 0.0 ? (0.65 * need + 0.35 * ws.lift[i]) : need;
        });
    } else {
        for (int i = 0; i < nv; ++i) {
            double need = liftSample(skin.vertices[i], skin.normals[i], activeBvhs, activeBoxes, clearance);
            ws.lift[i] = ws.lift[i] > 0.0 ? (0.65 * need + 0.35 * ws.lift[i]) : need;
        }
    }
    spreadLift(skin, ws.lift, 4);

    for (size_t i = 0; i < skin.vertices.size(); ++i) skin.vertices[i] += ws.lift[i] * skin.normals[i];
    detail::relaxMesh(skin, 2, 0.2);
    detail::computeNormals(skin);
    ws.remember(hist, baseFlesh);
    return skin;
}

//interactive visual skin wrap with sampled obstacle contacts
Mesh visualBoneSurface(const Bone &bn) {
    if (bn.isDot() || bn.mesh.faces.empty()) return {};

    Mesh surface = bn.mesh;
    surface.normals.clear();
    double volume6 = 0.0;
    const int nv = static_cast<int>(surface.vertices.size());
    for (const auto &f : surface.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) return {};
        volume6 += surface.vertices[f[0]].dot(surface.vertices[f[1]].cross(surface.vertices[f[2]]));
    }
    if (!std::isfinite(volume6) || volume6 == 0.0) return {};
    if (volume6 < 0.0) {
        for (auto &f : surface.faces) std::swap(f[1], f[2]);
    }
    return surface;
}

SkinResult visualSkin(const SkinRequest &req) {
    SkinResult out;
    std::vector<Mesh> obstacles;
    std::vector<Mesh> boneSolids(req.bones.size());
    detail::parallelFor(static_cast<int>(req.bones.size()), [&](int i) {
        boneSolids[i] = visualBoneSurface(req.bones[i]);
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

    std::vector<Box> obsBoxes(obstacles.size());
    for (size_t i = 0; i < obstacles.size(); ++i) {
        obsBoxes[i] = meshBounds(obstacles[i]);
        obsBoxes[i].min().array() -= std::max(req.clearance, 0.0) + 1e-4;
        obsBoxes[i].max().array() += std::max(req.clearance, 0.0) + 1e-4;
    }

    for (const auto &rr : req.flesh) {
        if (rr.mesh.faces.empty()) continue;
        Mesh lifted = liftSheet(rr.id, rr.mesh, obstacles, req.clearance);
        auto &obstacleGroups = gSkinWs.obstacleGroups;
        obstacleGroups.resize(obstacles.size());
        auto &hist = gSkinWs.historyByRegion[rr.id];

        //visual mode samples each local obstacle patch; Accurate mode still uses the full volume union below
        if (!obstacles.empty()) {
            Box skinBox = meshBounds(lifted);
            skinBox.min().array() -= std::max(req.clearance, 0.0) + 1e-4;
            skinBox.max().array() += std::max(req.clearance, 0.0) + 1e-4;
            auto bvhIt = std::find_if(gSkinWs.skinBvhs.begin(), gSkinWs.skinBvhs.end(), [&](const auto &entry) { return entry.region == rr.id; });
            if (bvhIt == gSkinWs.skinBvhs.end()) {
                gSkinWs.skinBvhs.push_back({rr.id, detail::SurfaceIndex(lifted)});
                bvhIt = gSkinWs.skinBvhs.end() - 1;
            } else if (!bvhIt->bvh.refit(lifted)) {
                bvhIt->bvh = detail::SurfaceIndex(lifted);
            }
            detail::SurfaceIndex &skinBvh = bvhIt->bvh;
            std::vector<std::vector<double>> byObstacle(obstacles.size(), std::vector<double>(lifted.vertices.size(), 0.0));

            detail::parallelFor(static_cast<int>(obstacles.size()), [&](int oi) {
                if (!obsBoxes[oi].intersects(skinBox)) return;
                const auto &obs = obstacles[oi];
                auto &extra = byObstacle[oi];
                auto &og = obstacleGroups[oi];
                if (og.order.size() != obs.vertices.size()) og.build(obs);
                double contactScale = 1.0;
                auto hits = og.contacts(obs, skinBvh, skinBox, req.clearance, contactScale);
                for (const auto &hit : hits) {
                    double protrude = (hit.signedDist + req.clearance) * contactScale;
                    if (protrude <= 0.0 || hit.face < 0) continue;
                    const Face &f = lifted.faces[hit.face];
                    double wSum = std::max(hit.bary.squaredNorm(), 1e-6);
                    for (int k = 0; k < 3; ++k) {
                        double w = std::clamp(hit.bary[k], 0.0, 1.0);
                        extra[f[k]] = std::max(extra[f[k]], protrude * (w / wSum));
                    }
                }
            });
            std::vector<double> extra(lifted.vertices.size(), 0.0);
            bool moved = false;
            for (size_t i = 0; i < lifted.vertices.size(); ++i) {
                for (const auto &part : byObstacle) extra[i] = std::max(extra[i], part[i]);
                if (hist.prevExtra.size() == extra.size()) extra[i] = 0.65 * extra[i] + 0.35 * hist.prevExtra[i];
                if (extra[i] > 1e-6) moved = true;
            }
            hist.prevExtra = extra;
            if (moved) {
                //smooth local obstacle contact pokes across surrounding faces before displacing normals
                spreadLift(lifted, extra, 4);
                for (size_t i = 0; i < lifted.vertices.size(); ++i) lifted.vertices[i] += extra[i] * lifted.normals[i];
                detail::relaxMesh(lifted, 2, 0.2);
                detail::computeNormals(lifted);
            }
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
    auto &extraChecks = gSkinWs.extraChecks;
    extraChecks.resize(req.extraSolids.size());
    detail::parallelFor(static_cast<int>(req.extraSolids.size()), [&](int i) {
        const auto &ex = req.extraSolids[i];
        if (ex.mesh.faces.empty()) return;

        auto &cached = extraChecks[i];
        bool sameTopology = cached.ready && cached.vertexCount == ex.mesh.vertices.size() && cached.faces == ex.mesh.faces;
        if (!sameTopology) {
            bool valid = detail::checkMesh(ex.mesh).ok;
            if (valid) {
                cached.faces = ex.mesh.faces;
                cached.vertexCount = ex.mesh.vertices.size();
                cached.ready = true;
            } else {
                cached.ready = false;
            }
            invalidExtra[i] = !valid;
            return;
        }

        const Mesh &mesh = ex.mesh;
        bool valid = true;
        for (const auto &v : mesh.vertices) {
            if (!v.allFinite()) { valid = false; break; }
        }
        double volume6 = 0.0;
        if (valid) {
            for (const auto &f : mesh.faces) {
                const Vec3 &a = mesh.vertices[f[0]];
                const Vec3 &b = mesh.vertices[f[1]];
                const Vec3 &c = mesh.vertices[f[2]];
                if ((b - a).cross(c - a).squaredNorm() <= 1e-30) {
                    valid = false;
                    break;
                }
                volume6 += a.dot(b.cross(c));
            }
        }
        invalidExtra[i] = !valid || !(volume6 > 0.0);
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
