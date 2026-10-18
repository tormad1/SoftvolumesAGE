#include "internal.hpp"

#include <cmath>
#include <unordered_set>

namespace age {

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

}
