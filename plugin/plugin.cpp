#include <softvolume/plugin.h>
#include <softvolume/softvolume.hpp>
#include <softvolume/animation.hpp>

#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

struct SurfaceBuffer {
    std::vector<SoftVolumeVec3> verts;
    std::vector<SoftVolumeVec3> norms;
    std::vector<SoftVolumeFace> faces;

    void clear() {
        verts.clear();
        norms.clear();
        faces.clear();
    }

    SoftVolumeSurface write(const softvolume::Mesh &m) {
        verts.clear();
        norms.clear();
        faces.clear();
        verts.reserve(m.vertices.size());
        norms.reserve(m.normals.size());
        faces.reserve(m.faces.size());
        for (const auto &v : m.vertices) verts.push_back({v.x(), v.y(), v.z()});
        for (const auto &n : m.normals) norms.push_back({n.x(), n.y(), n.z()});
        for (const auto &f : m.faces) faces.push_back({f[0], f[1], f[2]});

        SoftVolumeSurface surf{};
        surf.mesh.vertices = verts.empty() ? nullptr : verts.data();
        surf.mesh.faces = faces.empty() ? nullptr : faces.data();
        surf.mesh.vertex_count = static_cast<uint32_t>(verts.size());
        surf.mesh.face_count = static_cast<uint32_t>(faces.size());
        surf.normals = norms.empty() ? nullptr : norms.data();
        return surf;
    }
};

struct SoftVolumeSolver {
    std::unique_ptr<softvolume::PoseSolver> solver;
    SurfaceBuffer fleshBuf;
    SurfaceBuffer skinBuf;
    std::string fallbackReason;
    std::string lastError;
};

namespace {

softvolume::Mesh readMesh(const SoftVolumeMesh &in) {
    softvolume::Mesh m;
    m.vertices.reserve(in.vertex_count);
    m.faces.reserve(in.face_count);
    for (uint32_t i = 0; i < in.vertex_count; ++i) m.vertices.emplace_back(in.vertices[i].x, in.vertices[i].y, in.vertices[i].z);
    for (uint32_t i = 0; i < in.face_count; ++i) m.faces.emplace_back(in.faces[i].a, in.faces[i].b, in.faces[i].c);
    return m;
}

std::string firstErrorText(const std::vector<softvolume::Diagnostic> &diags, const char *fallback) {
    for (const auto &d : diags) {
        if (d.error) return d.code + ": " + d.message;
    }
    return fallback;
}

SoftVolumeSettings SOFTVOLUME_CALL apiDefaults(void) {
    SoftVolumeSettings s{};
    s.cell = 0.05;
    s.skin_cell = 0.04;
    s.tolerance = 1e-3;
    s.bending = 0.25;
    s.tension = 1.0;
    s.locality = 0.0;
    s.live_stress_tolerance = 0.05;
    s.iterations = 32;
    s.settle_iterations = 0;
    s.control_seed = 1;
    s.facing_points = 0;
    return s;
}

SoftVolumeSolver *SOFTVOLUME_CALL apiCreate(const int32_t *independent_ids, uint32_t count) {
    try {
        std::vector<softvolume::Id> ids;
        ids.reserve(count);
        for (uint32_t i = 0; i < count; ++i) ids.push_back(independent_ids[i]);
        auto *s = new SoftVolumeSolver();
        s->solver = std::make_unique<softvolume::PoseSolver>(std::move(ids));
        return s;
    } catch (...) {
        return nullptr;
    }
}

void SOFTVOLUME_CALL apiDestroy(SoftVolumeSolver *solver) { delete solver; }

void SOFTVOLUME_CALL apiReset(SoftVolumeSolver *solver) {
    if (!solver) return;
    if (solver->solver) solver->solver->reset();
    solver->fleshBuf.clear();
    solver->skinBuf.clear();
    solver->lastError.clear();
    solver->fallbackReason.clear();
}

const char *SOFTVOLUME_CALL apiError(const SoftVolumeSolver *solver) {
    if (!solver) return "null solver";
    return solver->lastError.c_str();
}

int32_t SOFTVOLUME_CALL apiSolve(SoftVolumeSolver *solver, const SoftVolumePose *pose, const SoftVolumeSettings *settings, uint32_t flesh_quality, uint32_t skin_quality, SoftVolumeFrame *output) {
    if (!solver || !pose || !output) return SOFTVOLUME_INVALID;
    std::memset(output, 0, sizeof(SoftVolumeFrame));
    solver->lastError.clear();
    solver->fallbackReason.clear();

    try {
        SoftVolumeSettings cfg = settings ? *settings : apiDefaults();
        softvolume::ReconstructionRequest req;
        req.settings.cellSize = cfg.cell > 0.0 ? cfg.cell : 0.05;
        req.settings.maxIterations = cfg.iterations > 0 ? cfg.iterations : 32;
        req.settings.settleIterations = cfg.settle_iterations;
        req.settings.useControlSpread = (cfg.control_seed != 0);
        req.settings.volume.transport = cfg.locality;
        req.settings.volume.implicitFlow = (cfg.locality > 0.0);
        solver->solver->setLiveStressTolerance(cfg.live_stress_tolerance);

        double totalTarget = 0.0;
        for (uint32_t ri = 0; ri < pose->region_count; ++ri) {
            const auto &inR = pose->regions[ri];
            softvolume::Region reg;
            reg.id = inR.id;
            reg.modular = (inR.modular != 0);
            reg.targetVolume = inR.volume;
            totalTarget += inR.volume;
            for (uint32_t bi = 0; bi < inR.bone_count; ++bi) {
                softvolume::Bone bn;
                bn.id = inR.bones[bi].id;
                bn.mesh = readMesh(inR.bones[bi].mesh);
                reg.bones.push_back(std::move(bn));
            }
            for (uint32_t pi = 0; pi < inR.point_count; ++pi) {
                softvolume::ControlPoint pt;
                pt.id = inR.points[pi].id;
                pt.position = softvolume::Vec3(inR.points[pi].position.x, inR.points[pi].position.y, inR.points[pi].position.z);
                pt.tightness = inR.points[pi].tightness;
                reg.points.push_back(pt);
            }
            req.regions.push_back(std::move(reg));
        }
        for (uint32_t ci = 0; ci < pose->coupling_count; ++ci) {
            req.couplings.push_back({pose->couplings[ci].first, pose->couplings[ci].second});
        }

        softvolume::PoseQuality fq = softvolume::PoseQuality::Full;
        if (flesh_quality == SOFTVOLUME_PREVIEW) fq = softvolume::PoseQuality::Preview;
        else if (flesh_quality == SOFTVOLUME_ADAPTIVE) fq = softvolume::PoseQuality::Adaptive;
        else if (flesh_quality == SOFTVOLUME_LIVE) fq = softvolume::PoseQuality::Live;
        else if (flesh_quality != SOFTVOLUME_FULL) {
            solver->lastError = "unknown flesh_quality enum value";
            return SOFTVOLUME_INVALID;
        }
        if (skin_quality != SOFTVOLUME_CHECKED && skin_quality != SOFTVOLUME_VISUAL && skin_quality != SOFTVOLUME_NO_SKIN) {
            solver->lastError = "unknown skin_quality enum value";
            return SOFTVOLUME_INVALID;
        }

        softvolume::PoseResult pr = solver->solver->solveRegion(req, fq);
        if (!pr.reconstruction.ok() || pr.reconstruction.regions.empty()) {
            solver->lastError = firstErrorText(pr.reconstruction.diagnostics, "flesh solve failed");
            return SOFTVOLUME_SOLVE_FAILED;
        }

        softvolume::Mesh combinedFlesh;
        double totalVol = 0.0;
        for (const auto &rr : pr.reconstruction.regions) {
            int base = static_cast<int>(combinedFlesh.vertices.size());
            combinedFlesh.vertices.insert(combinedFlesh.vertices.end(), rr.mesh.vertices.begin(), rr.mesh.vertices.end());
            combinedFlesh.normals.insert(combinedFlesh.normals.end(), rr.mesh.normals.begin(), rr.mesh.normals.end());
            for (const auto &f : rr.mesh.faces) combinedFlesh.faces.emplace_back(f[0] + base, f[1] + base, f[2] + base);
            totalVol += rr.volume;
        }

        output->flesh = solver->fleshBuf.write(combinedFlesh);
        output->volume = totalVol;
        output->target_volume = totalTarget;
        output->pass = static_cast<uint32_t>(pr.pass);
        output->display_only = pr.displayOnly ? 1u : 0u;
        solver->fallbackReason = pr.fallbackReason;
        output->fallback_reason = solver->fallbackReason.c_str();

        if (skin_quality != SOFTVOLUME_NO_SKIN) {
            softvolume::SkinRequest sr;
            sr.flesh = pr.reconstruction.regions;
            for (const auto &reg : req.regions) {
                for (const auto &bn : reg.bones) sr.bones.push_back(bn);
            }
            for (uint32_t ei = 0; ei < pose->extra_count; ++ei) {
                softvolume::ExtraSolid ex;
                ex.id = static_cast<softvolume::Id>(ei + 1);
                ex.mesh = readMesh(pose->extra_solids[ei]);
                sr.extraSolids.push_back(std::move(ex));
            }
            sr.quality = (skin_quality == SOFTVOLUME_VISUAL) ? softvolume::SkinQuality::Visual : softvolume::SkinQuality::Checked;
            sr.cellSize = cfg.skin_cell > 0.0 ? cfg.skin_cell : req.settings.cellSize;

            softvolume::SkinResult sk = softvolume::wrapSkin(sr);
            if (!sk.ok()) {
                std::memset(output, 0, sizeof(SoftVolumeFrame));
                solver->lastError = firstErrorText(sk.diagnostics, "skin wrap failed");
                return SOFTVOLUME_SKIN_FAILED;
            }
            output->skin = solver->skinBuf.write(sk.skin);
            if (skin_quality == SOFTVOLUME_VISUAL) output->display_only = 1u;
        }
        return SOFTVOLUME_OK;
    } catch (const std::exception &e) {
        std::memset(output, 0, sizeof(SoftVolumeFrame));
        solver->lastError = e.what();
        return SOFTVOLUME_INTERNAL;
    } catch (...) {
        std::memset(output, 0, sizeof(SoftVolumeFrame));
        solver->lastError = "unknown internal error";
        return SOFTVOLUME_INTERNAL;
    }
}

static const SoftVolumeApi gApi = { SOFTVOLUME_ABI_VERSION, static_cast<uint32_t>(sizeof(SoftVolumeApi)), "0.1.0", &apiDefaults, &apiCreate, &apiDestroy, &apiReset, &apiSolve, &apiError };

}

extern "C" {

const SoftVolumeApi *SOFTVOLUME_CALL softvolume_get_api(uint32_t abi_version) {
    if (abi_version != SOFTVOLUME_ABI_VERSION) return nullptr;
    return &gApi;
}

}
