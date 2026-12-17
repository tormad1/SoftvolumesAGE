#include "internal.hpp"
#include "triangle_projection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace softvolume {

//signed tet volume sum around origin (3d version of shoelace formula, assumes closed outward mesh)
//https://en.wikipedia.org/wiki/Shoelace_formula
//https://en.wikipedia.org/wiki/Tetrahedron#Volume
double enclosedVolume(const Mesh &mesh) {
    if (mesh.vertices.empty() || mesh.faces.empty()) return 0.0;

    double sum = 0.0;
    const int n = static_cast<int>(mesh.vertices.size());
    for (const auto &f : mesh.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= n || f[1] >= n || f[2] >= n) {
            continue;
        }
        const Vec3 &a = mesh.vertices[f[0]];
        const Vec3 &b = mesh.vertices[f[1]];
        const Vec3 &c = mesh.vertices[f[2]];
        sum += a.dot(b.cross(c));
    }

    //clamp negative in case winding is flipped on a test mesh
    return std::max(0.0, sum / 6.0);
}

namespace detail {

//area weighted vertex normals from adjacent triangle cross products
//https://en.wikipedia.org/wiki/Vertex_normal
void computeNormals(Mesh &mesh) {
    mesh.normals.assign(mesh.vertices.size(), Vec3::Zero());
    const int n = static_cast<int>(mesh.vertices.size());

    //accumulate face normals weighted by 2x triangle area
    for (const auto &f : mesh.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= n || f[1] >= n || f[2] >= n) continue;
        const Vec3 &a = mesh.vertices[f[0]];
        const Vec3 &b = mesh.vertices[f[1]];
        const Vec3 &c = mesh.vertices[f[2]];
        const Vec3 fn = (b - a).cross(c - a);
        mesh.normals[f[0]] += fn;
        mesh.normals[f[1]] += fn;
        mesh.normals[f[2]] += fn;
    }

    for (auto &nr : mesh.normals) {
        const double len = nr.norm();
        if (len > 1e-12) {
            nr /= len;
        } else {
            //fallback if a vertex is isolated or zero length
            nr = Vec3(0.0, 1.0, 0.0);
        }
    }
}

//basic watertight manifold + winding check via directed half-edge counts
//https://en.wikipedia.org/wiki/Manifold
//https://en.wikipedia.org/wiki/Doubly_connected_edge_list
static MeshCheck checkTopology(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return {false, "empty mesh"};
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &v : m.vertices) {
        if (!v.allFinite()) return {false, "nan/inf vertex"};
    }

    struct EdgeCnt {
        int fwd = 0;
        int rev = 0;
    };
    std::unordered_map<std::uint64_t, EdgeCnt> edges;
    edges.reserve(m.faces.size() * 2);

    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) return {false, "face idx out of bounds"};
        if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) return {false, "degenerate face with duplicate verts"};
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        if ((b - a).cross(c - a).squaredNorm() <= 1e-30) return {false, "zero area triangle"};
        for (int k = 0; k < 3; ++k) {
            int u = f[k];
            int v = f[(k + 1) % 3];
            int lo = std::min(u, v);
            int hi = std::max(u, v);
            std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
            auto &cnt = edges[key];
            if (u < v) cnt.fwd++;
            else cnt.rev++;
        }
    }

    for (const auto &kv : edges) {
        int tot = kv.second.fwd + kv.second.rev;
        if (tot == 1) return {false, "open boundary edge (mesh not closed)"};
        if (tot > 2) return {false, "non-manifold edge shared by >2 tris"};
        if (kv.second.fwd != 1 || kv.second.rev != 1) return {false, "flipped winding on shared edge"};
    }

    //oops enclosedVolume clamps negatives to 0 so < 0.0 never caught inside-out meshes!
    if (enclosedVolume(m) <= 0.0) return {false, "mesh is inside out or zero vol"};
    return {true, ""};
}

namespace {

using Box = Eigen::AlignedBox3d;

//squared dist from point p to an axis aligned box (0 if inside)
//https://en.wikipedia.org/wiki/Minimum_bounding_box
double boxDist2(const Box &b, const Vec3 &p) {
    Vec3 clamped = p.cwiseMax(b.min()).cwiseMin(b.max());
    return (p - clamped).squaredNorm();
}

bool shareVert(const Face &a, const Face &b) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (a[i] == b[j]) return true;
        }
    }
    return false;
}

//separating axis theorem test for two 3d triangles (2 face normals + 6 edge-in-plane + 9 edge crosses)
//https://en.wikipedia.org/wiki/Hyperplane_separation_theorem
bool trisOverlap(const std::array<Vec3, 3> &t0, const std::array<Vec3, 3> &t1) {
    auto sep = [&](const Vec3 &ax) -> bool {
        //skip near-zero cross axes from parallel edges
        if (ax.squaredNorm() <= 1e-24) return false;
        double a0 = ax.dot(t0[0]), a1 = ax.dot(t0[1]), a2 = ax.dot(t0[2]);
        double b0 = ax.dot(t1[0]), b1 = ax.dot(t1[1]), b2 = ax.dot(t1[2]);
        double lo0 = std::min({a0, a1, a2}), hi0 = std::max({a0, a1, a2});
        double lo1 = std::min({b0, b1, b2}), hi1 = std::max({b0, b1, b2});
        return hi0 < lo1 || hi1 < lo0;
    };

    std::array<Vec3, 3> e0 = {t0[1] - t0[0], t0[2] - t0[1], t0[0] - t0[2]};
    std::array<Vec3, 3> e1 = {t1[1] - t1[0], t1[2] - t1[1], t1[0] - t1[2]};
    Vec3 n0 = e0[0].cross(t0[2] - t0[0]);
    Vec3 n1 = e1[0].cross(t1[2] - t1[0]);

    if (sep(n0) || sep(n1)) return false;
    for (int i = 0; i < 3; ++i) {
        if (sep(n0.cross(e0[i])) || sep(n1.cross(e1[i]))) return false;
        for (int j = 0; j < 3; ++j) {
            //fixed typo: was e1[i] instead of e1[j]
            if (sep(e0[i].cross(e1[j]))) return false;
        }
    }
    return true;
}

}

//median-split bounding volume hierarchy for fast triangle queries
//https://en.wikipedia.org/wiki/Bounding_volume_hierarchy
struct SurfaceIndex::Data {
    static constexpr int leafCap = 8;

    struct Node {
        Box box;
        int start = 0;
        int end = 0;
        int left = -1;
        int right = -1;
        bool isLeaf() const { return left < 0; }
    };

    const Mesh *src = nullptr;
    Mesh copy; //keep a copy so temp meshes dont dangle
    std::vector<int> order;
    std::vector<Box> triBoxes;
    std::vector<Vec3> triCenters;
    std::vector<Node> nodes;

    int buildNode(int lo, int hi) {
        int id = static_cast<int>(nodes.size());
        nodes.emplace_back();

        Box bounds;
        Box cenBox;
        for (int i = lo; i < hi; ++i) {
            int fIdx = order[i];
            bounds.extend(triBoxes[fIdx]);
            cenBox.extend(triCenters[fIdx]);
        }

        nodes[id].box = bounds;
        nodes[id].start = lo;
        nodes[id].end = hi;

        int cnt = hi - lo;
        if (cnt <= leafCap) return id;

        //split longest centroid axis at median (fixed typo where z was only compared to y)
        Vec3 ext = cenBox.sizes();
        int ax = 0;
        if (ext.y() > ext.x()) ax = 1;
        if (ext.z() > ext[ax]) ax = 2;
        if (ext[ax] <= 1e-14) return id;

        int mid = lo + cnt / 2;
        std::nth_element(order.begin() + lo, order.begin() + mid, order.begin() + hi, [&](int a, int b) { return triCenters[a][ax] < triCenters[b][ax]; });

        int l = buildNode(lo, mid);
        int r = buildNode(mid, hi);
        nodes[id].left = l;
        nodes[id].right = r;
        return id;
    }
};

SurfaceIndex::SurfaceIndex(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return;
    auto d = std::make_shared<Data>();
    d->copy = m;
    d->src = &d->copy;

    const int nf = static_cast<int>(m.faces.size());
    const int nv = static_cast<int>(m.vertices.size());
    d->triBoxes.resize(nf);
    d->triCenters.resize(nf, Vec3::Zero());
    d->order.reserve(nf);

    for (int i = 0; i < nf; ++i) {
        const Face &f = m.faces[i];
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        Box tb;
        tb.extend(m.vertices[f[0]]);
        tb.extend(m.vertices[f[1]]);
        tb.extend(m.vertices[f[2]]);
        d->triBoxes[i] = tb;
        d->triCenters[i] = (m.vertices[f[0]] + m.vertices[f[1]] + m.vertices[f[2]]) / 3.0;
        d->order.push_back(i);
    }

    if (!d->order.empty()) {
        d->nodes.reserve(d->order.size() * 2);
        d->buildNode(0, static_cast<int>(d->order.size()));
        impl = std::move(d);
    }
}

bool SurfaceIndex::empty() const { return !impl || impl->nodes.empty(); }

bool SurfaceIndex::sameTopology(const Mesh &m) const {
    if (empty()) return false;
    const Mesh &cur = *impl->src;
    if (cur.vertices.size() != m.vertices.size() || cur.faces.size() != m.faces.size()) return false;
    for (size_t i = 0; i < cur.faces.size(); ++i) {
        if (cur.faces[i] != m.faces[i]) return false;
    }
    return true;
}

//fast O(N) bvh bounding box refit reusing existing split partitions when face topology didnt change
//https://en.wikipedia.org/wiki/Bounding_volume_hierarchy
bool SurfaceIndex::refit(const Mesh &m) {
    if (!sameTopology(m)) return false;
    auto d = impl.use_count() == 1 ? impl : std::make_shared<Data>(*impl);
    d->copy.vertices = m.vertices;
    d->copy.normals = m.normals;
    d->src = &d->copy;

    const int nf = static_cast<int>(m.faces.size());
    for (int i = 0; i < nf; ++i) {
        const Face &f = m.faces[i];
        Box tb;
        tb.extend(m.vertices[f[0]]);
        tb.extend(m.vertices[f[1]]);
        tb.extend(m.vertices[f[2]]);
        d->triBoxes[i] = tb;
    }

    //fixed top down bug from last commit: must refit bottom up so parent boxes see fresh child boxes
    for (int ni = static_cast<int>(d->nodes.size()) - 1; ni >= 0; --ni) {
        auto &nd = d->nodes[ni];
        Box b;
        if (nd.isLeaf()) {
            for (int i = nd.start; i < nd.end; ++i) b.extend(d->triBoxes[d->order[i]]);
        } else {
            b.extend(d->nodes[nd.left].box);
            b.extend(d->nodes[nd.right].box);
        }
        nd.box = b;
    }
    impl = std::move(d);
    return true;
}

ClosestHit SurfaceIndex::query(const Vec3 &p) const { return queryWithHint(p, -1); }

ClosestHit SurfaceIndex::queryWithHint(const Vec3 &p, int hintFace) const {
    ClosestHit hit;
    if (empty()) {
        hit.dist = std::numeric_limits<double>::infinity();
        return hit;
    }

    const Mesh &m = *impl->src;
    double bestD2 = std::numeric_limits<double>::infinity();

    //check previous frame closest face first to tighten bestD2 before traversing the tree
    if (hintFace >= 0 && hintFace < static_cast<int>(m.faces.size())) {
        const Face &f = m.faces[hintFace];
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        Vec3 w = closestBarycentric(p, a, b, c);
        Vec3 q = w[0] * a + w[1] * b + w[2] * c;
        bestD2 = (p - q).squaredNorm();
        hit.face = hintFace;
        hit.bary = w;
        hit.pt = q;
    }

    std::vector<int> stk;
    stk.reserve(64);
    stk.push_back(0);

    while (!stk.empty()) {
        int ni = stk.back();
        stk.pop_back();
        const auto &nd = impl->nodes[ni];
        if (boxDist2(nd.box, p) >= bestD2) continue;

        if (nd.isLeaf()) {
            for (int i = nd.start; i < nd.end; ++i) {
                int fi = impl->order[i];
                const Face &f = m.faces[fi];
                const Vec3 &a = m.vertices[f[0]];
                const Vec3 &b = m.vertices[f[1]];
                const Vec3 &c = m.vertices[f[2]];
                Vec3 w = closestBarycentric(p, a, b, c);
                Vec3 q = w[0] * a + w[1] * b + w[2] * c;
                double d2 = (p - q).squaredNorm();
                if (d2 < bestD2) {
                    bestD2 = d2;
                    hit.face = fi;
                    hit.bary = w;
                    hit.pt = q;
                }
            }
        } else {
            //visit closer child first and skip children already farther than bestD2
            double lD2 = boxDist2(impl->nodes[nd.left].box, p);
            double rD2 = boxDist2(impl->nodes[nd.right].box, p);
            if (lD2 < rD2) {
                if (rD2 < bestD2) stk.push_back(nd.right);
                if (lD2 < bestD2) stk.push_back(nd.left);
            } else {
                if (lD2 < bestD2) stk.push_back(nd.left);
                if (rD2 < bestD2) stk.push_back(nd.right);
            }
        }
    }

    hit.dist = std::sqrt(bestD2);
    return hit;
}

double SurfaceIndex::unsignedDistance(const Vec3 &p) const { return query(p).dist; }

//solid angle winding number for 3d containment (van oosterom + strackee formula)
//slow O(N) so only meant as fallback when raycast acts weird
//https://en.wikipedia.org/wiki/Winding_number
//https://en.wikipedia.org/wiki/Solid_angle#Tetrahedron
bool SurfaceIndex::insideByWinding(const Vec3 &p) const {
    if (empty()) return false;
    const Mesh &m = *impl->src;
    double wn = 0.0;
    for (int fi : impl->order) {
        const Face &f = m.faces[fi];
        Vec3 a = m.vertices[f[0]] - p;
        Vec3 b = m.vertices[f[1]] - p;
        Vec3 c = m.vertices[f[2]] - p;
        double la = a.norm();
        double lb = b.norm();
        double lc = c.norm();
        if (la <= 1e-14 || lb <= 1e-14 || lc <= 1e-14) return true;
        double num = a.dot(b.cross(c));
        double den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        //oops forgot the 2* in van oosterom formula so wn was half what it should be
        wn += 2.0 * std::atan2(num, den);
    }
    return wn > 2.0 * std::numbers::pi;
}

//+X ray parity test accelerated by bvh using moller-trumbore
//https://en.wikipedia.org/wiki/Point_in_polygon#Ray_casting_algorithm
//https://en.wikipedia.org/wiki/M%C3%B6ller%E2%80%93Trumbore_intersection_algorithm
bool SurfaceIndex::inside(const Vec3 &p) const {
    if (empty()) return false;
    if (!impl->nodes[0].box.contains(p)) return false;

    const Mesh &m = *impl->src;
    const Vec3 dir(1.0, 0.0, 0.0);
    constexpr double eps = 1e-8;
    int hits = 0;

    std::vector<int> stk;
    stk.reserve(64);
    stk.push_back(0);

    while (!stk.empty()) {
        int ni = stk.back();
        stk.pop_back();
        const auto &nd = impl->nodes[ni];
        if (p.x() > nd.box.max().x() + eps) continue;
        if (p.y() < nd.box.min().y() - eps || p.y() > nd.box.max().y() + eps) continue;
        if (p.z() < nd.box.min().z() - eps || p.z() > nd.box.max().z() + eps) continue;

        if (nd.isLeaf()) {
            for (int i = nd.start; i < nd.end; ++i) {
                const Face &f = m.faces[impl->order[i]];
                const Vec3 &a = m.vertices[f[0]];
                const Vec3 &b = m.vertices[f[1]];
                const Vec3 &c = m.vertices[f[2]];
                Vec3 e1 = b - a;
                Vec3 e2 = c - a;
                Vec3 h = dir.cross(e2);
                double det = e1.dot(h);
                //coplanar hit, bail to winding so we dont mess up parity
                if (std::abs(det) < 1e-12) return insideByWinding(p);

                double inv = 1.0 / det;
                Vec3 s = p - a;
                double u = inv * s.dot(h);
                if (u < -eps || u > 1.0 + eps) continue;

                Vec3 q = s.cross(e1);
                double v = inv * dir.dot(q);
                if (v < -eps || u + v > 1.0 + eps) continue;

                double t = inv * e2.dot(q);
                if (t < -eps) continue;
                //ray grazed an edge, vertex, or sits on surface -> fall back to winding
                if (t <= eps || u <= eps || v <= eps || u + v >= 1.0 - eps) return insideByWinding(p);
                hits++;
            }
        } else {
            stk.push_back(nd.left);
            stk.push_back(nd.right);
        }
    }

    return (hits & 1) != 0;
}

ContactHit SurfaceIndex::queryContact(const Vec3 &p) const {
    ContactHit out;
    ClosestHit hit = query(p);
    out.face = hit.face;
    out.bary = hit.bary;
    out.pt = hit.pt;
    if (hit.face < 0) {
        out.signedDist = hit.dist;
        return out;
    }

    out.inside = inside(p);
    out.signedDist = out.inside ? -hit.dist : hit.dist;

    Vec3 diff = p - hit.pt;
    double len = diff.norm();
    if (len > 1e-12) {
        out.normal = (out.inside ? -1.0 : 1.0) * (diff / len);
    } else {
        const Mesh &m = *impl->src;
        const Face &f = m.faces[hit.face];
        Vec3 fn = (m.vertices[f[1]] - m.vertices[f[0]]).cross(m.vertices[f[2]] - m.vertices[f[0]]);
        double fnLen = fn.norm();
        out.normal = fnLen > 1e-12 ? Vec3(fn / fnLen) : Vec3(0.0, 1.0, 0.0);
    }
    return out;
}

//fixed backwards face-normal sign from last commit by using actual containment now
double SurfaceIndex::signedDistance(const Vec3 &p) const {
    ClosestHit hit = query(p);
    if (hit.face < 0) return hit.dist;
    return inside(p) ? -hit.dist : hit.dist;
}

//check if any two non-adjacent triangles in this mesh cross each other using the bvh
bool SurfaceIndex::intersectsSelf() const {
    if (empty()) return false;
    const Mesh &m = *impl->src;
    std::vector<int> stk;
    stk.reserve(64);

    for (int fi : impl->order) {
        const Box &fb = impl->triBoxes[fi];
        const Face &f0 = m.faces[fi];
        std::array<Vec3, 3> t0 = {m.vertices[f0[0]], m.vertices[f0[1]], m.vertices[f0[2]]};

        stk.clear();
        stk.push_back(0);
        while (!stk.empty()) {
            int ni = stk.back();
            stk.pop_back();
            const auto &nd = impl->nodes[ni];
            if (!nd.box.intersects(fb)) continue;

            if (nd.isLeaf()) {
                for (int k = nd.start; k < nd.end; ++k) {
                    int fj = impl->order[k];
                    if (fj <= fi) continue; //only test each pair once
                    const Face &f1 = m.faces[fj];
                    if (shareVert(f0, f1)) continue;
                    if (!impl->triBoxes[fj].intersects(fb)) continue;

                    std::array<Vec3, 3> t1 = {m.vertices[f1[0]], m.vertices[f1[1]], m.vertices[f1[2]]};
                    if (trisOverlap(t0, t1)) return true;
                }
            } else {
                stk.push_back(nd.left);
                stk.push_back(nd.right);
            }
        }
    }
    return false;
}

//returns true if all 3 corners sit flush within tol on the exact same shell face
bool SurfaceIndex::withinFace(const Vec3 &a, const Vec3 &b, const Vec3 &c, double tol) const {
    if (empty()) return false;
    ClosestHit ha = query(a);
    if (ha.face < 0 || ha.dist > tol) return false;
    ClosestHit hb = query(b);
    if (hb.face != ha.face || hb.dist > tol) return false;
    ClosestHit hc = query(c);
    return hc.face == ha.face && hc.dist <= tol;
}

MeshCheck checkAndIndex(const Mesh &m, SurfaceIndex &out) {
    MeshCheck chk = checkTopology(m);
    if (!chk.ok) return chk;
    out = SurfaceIndex(m);
    if (out.intersectsSelf()) return {false, "non-adjacent triangles intersect"};
    return {true, ""};
}

MeshCheck checkMesh(const Mesh &m) {
    SurfaceIndex bvh;
    return checkAndIndex(m, bvh);
}

//local self intersection check testing only faces incident to modified vertices against the bvh
bool incidentIntersects(const Mesh &m, const std::vector<int> &verts) {
    if (verts.empty() || m.faces.empty()) return false;
    std::vector<unsigned char> mark(m.vertices.size(), 0);
    for (int v : verts) {
        if (v >= 0 && v < static_cast<int>(mark.size())) mark[v] = 1;
    }

    SurfaceIndex bvh(m);
    if (bvh.empty()) return false;
    for (int fi = 0; fi < static_cast<int>(m.faces.size()); ++fi) {
        const Face &f0 = m.faces[fi];
        if (!mark[f0[0]] && !mark[f0[1]] && !mark[f0[2]]) continue;
        Box fb;
        fb.extend(m.vertices[f0[0]]);
        fb.extend(m.vertices[f0[1]]);
        fb.extend(m.vertices[f0[2]]);
        std::array<Vec3, 3> t0 = {m.vertices[f0[0]], m.vertices[f0[1]], m.vertices[f0[2]]};

        for (int fj = 0; fj < static_cast<int>(m.faces.size()); ++fj) {
            if (fj == fi) continue;
            const Face &f1 = m.faces[fj];
            if (shareVert(f0, f1)) continue;
            Box fb1;
            fb1.extend(m.vertices[f1[0]]);
            fb1.extend(m.vertices[f1[1]]);
            fb1.extend(m.vertices[f1[2]]);
            if (!fb.intersects(fb1)) continue;
            std::array<Vec3, 3> t1 = {m.vertices[f1[0]], m.vertices[f1[1]], m.vertices[f1[2]]};
            if (trisOverlap(t0, t1)) return true;
        }
    }
    return false;
}

namespace {

std::uint64_t hashMeshQuick(const Mesh &m) {
    std::uint64_t h = 14695981039346656037ULL;
    auto mix = [&](std::uint64_t v) { h ^= v; h *= 1099511628211ULL; };
    mix(static_cast<std::uint64_t>(m.vertices.size()));
    mix(static_cast<std::uint64_t>(m.faces.size()));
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

struct VerifiedEntry {
    std::uint64_t hash = 0;
    size_t nv = 0;
    size_t nf = 0;
    SurfaceIndex bvh;
};

thread_local std::array<VerifiedEntry, 8> gVerifiedCache;
thread_local size_t gVerifiedSlot = 0;

}

void rememberPose(const Mesh &m, const SurfaceIndex &bvh) {
    if (bvh.empty()) return;
    gVerifiedCache[gVerifiedSlot % gVerifiedCache.size()] = {hashMeshQuick(m), m.vertices.size(), m.faces.size(), bvh};
    gVerifiedSlot++;
}

bool verifiedPose(const Mesh &m, SurfaceIndex &out) {
    std::uint64_t h = hashMeshQuick(m);
    for (const auto &e : gVerifiedCache) {
        if (e.hash == h && e.nv == m.vertices.size() && e.nf == m.faces.size() && !e.bvh.empty()) {
            out = e.bvh;
            return true;
        }
    }
    return false;
}

}
}
