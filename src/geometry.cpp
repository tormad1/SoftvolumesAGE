#include "internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace softvolume {

//basic sanity checks on a request before trying to build anything
std::vector<Diagnostic> validate(const ReconstructionRequest &request) {
    std::vector<Diagnostic> out;

    if (!std::isfinite(request.settings.cellSize) || request.settings.cellSize <= 0.0) {
        out.push_back({"bad_cell_size", "cellSize must be finite and positive", 0, 0, true});
    }
    if (request.settings.maxIterations <= 0) {
        out.push_back({"bad_iterations", "maxIterations must be > 0", 0, 0, true});
    }
    if (request.regions.empty()) {
        out.push_back({"empty_request", "request has no regions", 0, 0, true});
        return out;
    }

    std::unordered_set<Id> seenRegions;
    for (const auto &region : request.regions) {
        if (!seenRegions.insert(region.id).second) {
            out.push_back({"dup_region", "duplicate region id", region.id, 0, true});
        }
        if (region.bones.empty()) {
            out.push_back({"no_bones", "region needs at least one bone", region.id, 0, true});
        }
        if (!std::isfinite(region.targetVolume) || region.targetVolume < 0.0) {
            out.push_back({"neg_volume", "targetVolume must be finite and >= 0", region.id, 0, true});
        }

        std::unordered_set<Id> seenBones;
        for (const auto &bone : region.bones) {
            if (!seenBones.insert(bone.id).second) {
                out.push_back({"dup_bone", "duplicate bone id in region", region.id, bone.id, true});
            }
            if (bone.mesh.vertices.empty()) {
                out.push_back({"empty_bone", "bone mesh has no vertices", region.id, bone.id, true});
                continue;
            }
            for (const auto &v : bone.mesh.vertices) {
                if (!v.allFinite()) {
                    out.push_back({"non_finite_bone", "bone has nan or inf vertex", region.id, bone.id, true});
                    break;
                }
            }
            if (!bone.isDot()) {
                if (bone.mesh.faces.empty()) {
                    out.push_back({"bad_bone_mesh", "multi-vertex bone must have faces", region.id, bone.id, true});
                }
                const int nv = static_cast<int>(bone.mesh.vertices.size());
                for (const auto &f : bone.mesh.faces) {
                    if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) {
                        out.push_back({"bad_face_idx", "bone face index out of range", region.id, bone.id, true});
                        break;
                    }
                }
            }
        }

        std::unordered_set<Id> seenPoints;
        for (const auto &pt : region.points) {
            if (!seenPoints.insert(pt.id).second) {
                out.push_back({"dup_point", "duplicate control point id", region.id, pt.id, true});
            }
            if (!pt.position.allFinite()) {
                out.push_back({"non_finite_point", "control point position has nan or inf", region.id, pt.id, true});
            }
            if (!std::isfinite(pt.tightness) || pt.tightness < 0.0 || pt.tightness > 1.0) {
                out.push_back({"bad_tightness", "tightness must be finite and in [0, 1]", region.id, pt.id, true});
            }
        }

        for (const auto &g : region.guides) {
            if (!seenPoints.count(g.first) || !seenPoints.count(g.second)) {
                out.push_back({"bad_guide", "guide references missing point id", region.id, g.first, true});
            }
        }
    }

    return out;
}

namespace detail {

//extract triangle mesh at scalar value == iso using marching tetrahedra (6 tets per cube)
//https://en.wikipedia.org/wiki/Marching_tetrahedra
//https://en.wikipedia.org/wiki/Linear_interpolation
Mesh extract(const Grid &grid, double iso) {
    Mesh mesh;
    if (grid.size.minCoeff() < 2 || grid.values.size() < static_cast<size_t>(grid.size.prod())) {
        return mesh;
    }

    //cache vertices on shared grid edges so adjacent tets stay stitched
    std::unordered_map<std::uint64_t, int> edgeVerts;
    auto edgeVertex = [&](int i0, int i1, const Vec3 &p0, const Vec3 &p1, double v0, double v1) -> int {
        const std::uint64_t a = static_cast<std::uint64_t>(std::min(i0, i1));
        const std::uint64_t b = static_cast<std::uint64_t>(std::max(i0, i1));
        const std::uint64_t key = (a << 32) | b;
        auto it = edgeVerts.find(key);
        if (it != edgeVerts.end()) return it->second;

        const double denom = v1 - v0;
        const double t = std::abs(denom) > 1e-14 ? std::clamp((iso - v0) / denom, 0.0, 1.0) : 0.5;
        const int idx = static_cast<int>(mesh.vertices.size());
        mesh.vertices.push_back(p0 + t * (p1 - p0));
        edgeVerts.emplace(key, idx);
        return idx;
    };

    auto emitTri = [&](int a, int b, int c, const Vec3 &outHint) {
        if (a == b || b == c || c == a) return;
        const Vec3 n = (mesh.vertices[b] - mesh.vertices[a]).cross(mesh.vertices[c] - mesh.vertices[a]);
        if (n.dot(outHint) < 0.0) std::swap(b, c);
        mesh.faces.emplace_back(a, b, c);
    };

    //6 kuhn tetrahedra sharing the (0,0,0)-(1,1,1) cube diagonal
    static constexpr int tets[6][4] = {
        {0, 1, 3, 7},
        {0, 1, 5, 7},
        {0, 2, 3, 7},
        {0, 2, 6, 7},
        {0, 4, 5, 7},
        {0, 4, 6, 7},
    };

    for (int z = 0; z + 1 < grid.size.z(); ++z) {
        for (int y = 0; y + 1 < grid.size.y(); ++y) {
            for (int x = 0; x + 1 < grid.size.x(); ++x) {
                std::array<int, 8> ci;
                std::array<Vec3, 8> cp;
                std::array<double, 8> cv;
                for (int c = 0; c < 8; ++c) {
                    const int dx = c & 1;
                    const int dy = (c >> 1) & 1;
                    const int dz = (c >> 2) & 1;
                    ci[c] = grid.index(x + dx, y + dy, z + dz);
                    cp[c] = grid.point(x + dx, y + dy, z + dz);
                    cv[c] = grid.values[ci[c]];
                }

                for (const auto &tet : tets) {
                    int inIdx[4], outIdx[4];
                    int nIn = 0, nOut = 0;
                    for (int k = 0; k < 4; ++k) {
                        const int c = tet[k];
                        if (cv[c] < iso) inIdx[nIn++] = c;
                        else outIdx[nOut++] = c;
                    }
                    if (nIn == 0 || nIn == 4) continue;

                    auto makeV = [&](int cIn, int cOut) {
                        return edgeVertex(ci[cIn], ci[cOut], cp[cIn], cp[cOut], cv[cIn], cv[cOut]);
                    };

                    if (nIn == 1) {
                        const int i0 = inIdx[0];
                        const int v0 = makeV(i0, outIdx[0]);
                        const int v1 = makeV(i0, outIdx[1]);
                        const int v2 = makeV(i0, outIdx[2]);
                        const Vec3 outHint = (cp[outIdx[0]] + cp[outIdx[1]] + cp[outIdx[2]]) / 3.0 - cp[i0];
                        emitTri(v0, v1, v2, outHint);
                    } else if (nIn == 3) {
                        const int o0 = outIdx[0];
                        const int v0 = makeV(inIdx[0], o0);
                        const int v1 = makeV(inIdx[1], o0);
                        const int v2 = makeV(inIdx[2], o0);
                        const Vec3 outHint = cp[o0] - (cp[inIdx[0]] + cp[inIdx[1]] + cp[inIdx[2]]) / 3.0;
                        emitTri(v0, v1, v2, outHint);
                    } else {
                        //2 inside, 2 outside -> split quad into 2 tris
                        const int v00 = makeV(inIdx[0], outIdx[0]);
                        const int v01 = makeV(inIdx[0], outIdx[1]);
                        const int v11 = makeV(inIdx[1], outIdx[1]);
                        const int v10 = makeV(inIdx[1], outIdx[0]);
                        const Vec3 outHint = (cp[outIdx[0]] + cp[outIdx[1]]) - (cp[inIdx[0]] + cp[inIdx[1]]);
                        emitTri(v00, v01, v11, outHint);
                        emitTri(v00, v11, v10, outHint);
                    }
                }
            }
        }
    }

    computeNormals(mesh);
    return mesh;
}

GuideSurface::GuideSurface(const Region &reg) {
    for (const auto &bn : reg.bones) {
        if (bn.isDot() && !bn.mesh.vertices.empty()) dots.push_back(bn.mesh.vertices.front());
        else if (!bn.mesh.faces.empty()) meshes.emplace_back(bn.mesh);
    }

    auto findPt = [&](Id id, Vec3 &out) -> bool {
        for (const auto &pt : reg.points) {
            if (pt.id == id) {
                out = pt.position;
                return true;
            }
        }
        return false;
    };
    for (const auto &g : reg.guides) {
        Vec3 a, b;
        if (findPt(g.first, a) && findPt(g.second, b)) {
            guideIds.emplace_back(g.first, g.second);
            links.emplace_back(a, b - a);
        }
    }
}

bool GuideSurface::sync(const Region &reg) {
    size_t dotIdx = 0, meshIdx = 0;
    for (const auto &bn : reg.bones) {
        if (bn.isDot() && !bn.mesh.vertices.empty()) {
            if (dotIdx >= dots.size()) return false;
            dots[dotIdx++] = bn.mesh.vertices.front();
        } else if (!bn.mesh.faces.empty()) {
            if (meshIdx >= meshes.size() || !meshes[meshIdx].refit(bn.mesh)) return false;
            ++meshIdx;
        }
    }
    if (dotIdx != dots.size() || meshIdx != meshes.size()) return false;

    auto findPt = [&](Id id) -> const ControlPoint * {
        for (const auto &pt : reg.points) {
            if (pt.id == id) return &pt;
        }
        return nullptr;
    };
    size_t linkIdx = 0;
    for (const auto &g : reg.guides) {
        const auto *a = findPt(g.first);
        const auto *b = findPt(g.second);
        if (!a || !b) continue;
        if (linkIdx >= guideIds.size() || guideIds[linkIdx] != g) return false;
        links[linkIdx] = {a->position, b->position - a->position};
        ++linkIdx;
    }
    return linkIdx == guideIds.size();
}

//closest point across all dot bones, mesh bones, and guide segments
//https://en.wikipedia.org/wiki/Distance_from_a_point_to_a_line
Vec3 GuideSurface::closest(const Vec3 &p) const {
    double bestD2 = std::numeric_limits<double>::infinity();
    Vec3 best = Vec3::Zero();
    auto check = [&](const Vec3 &cand) {
        double d2 = (cand - p).squaredNorm();
        if (d2 < bestD2) {
            bestD2 = d2;
            best = cand;
        }
    };
    for (const auto &d : dots) check(d);
    for (const auto &m : meshes) check(m.query(p).pt);
    for (const auto &seg : links) {
        double len2 = seg.second.squaredNorm();
        double t = len2 > 1e-18 ? std::clamp((p - seg.first).dot(seg.second) / len2, 0.0, 1.0) : 0.0;
        check(seg.first + t * seg.second);
    }
    return best;
}

//lightweight validation for a pose matching an already validated binding layout
std::vector<Diagnostic> validateBoundPose(const ReconstructionRequest &req, const ReconstructionRequest &prev) {
    std::vector<Diagnostic> out;
    if (req.regions.size() != prev.regions.size()) return validate(req);
    for (size_t ri = 0; ri < req.regions.size(); ++ri) {
        const auto &cur = req.regions[ri];
        const auto &old = prev.regions[ri];
        if (!std::isfinite(cur.targetVolume) || cur.targetVolume < 0.0) {
            out.push_back({"neg_volume", "targetVolume must be finite and >= 0", cur.id, 0, true});
        }
        for (size_t bi = 0; bi < cur.bones.size(); ++bi) {
            //skip unchanged bone vertex buffers completely
            if (bi < old.bones.size() && cur.bones[bi].mesh.vertices == old.bones[bi].mesh.vertices) continue;
            for (const auto &v : cur.bones[bi].mesh.vertices) {
                if (!v.allFinite()) {
                    out.push_back({"non_finite_bone", "bone has nan or inf vertex", cur.id, cur.bones[bi].id, true});
                    break;
                }
            }
        }
        for (const auto &pt : cur.points) {
            if (!pt.position.allFinite()) out.push_back({"non_finite_point", "control point position has nan or inf", cur.id, pt.id, true});
            if (!std::isfinite(pt.tightness) || pt.tightness < 0.0 || pt.tightness > 1.0) out.push_back({"bad_tightness", "tightness must be finite and in [0, 1]", cur.id, pt.id, true});
        }
    }
    return out;
}

}
}
