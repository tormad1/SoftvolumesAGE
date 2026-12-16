#include <softvolume/plugin.h>
#include <softvolume/softvolume.hpp>
#include <softvolume/animation.hpp>

#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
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

//guard null pointers cleanly: (nullptr, 0) is valid empty span, (nullptr, >0) throws invalid_argument
template<class T> std::span<const T> items(const T *ptr, uint32_t count, const char *name) {
    if (count == 0) return {};
    if (!ptr) throw std::invalid_argument(std::string("null pointer for non empty ") + name);
    if (count > static_cast<uint32_t>(std::numeric_limits<int>::max()) || count > std::numeric_limits<std::ptrdiff_t>::max() / sizeof(T)) {
        throw std::invalid_argument(std::string("too many entries in ") + name);
    }
    return {ptr, count};
}

softvolume::Mesh readMesh(const SoftVolumeMesh &in) {
    auto vs = items(in.vertices, in.vertex_count, "mesh.vertices");
    auto fs = items(in.faces, in.face_count, "mesh.faces");
    softvolume::Mesh m;
    m.vertices.reserve(vs.size());
    m.faces.reserve(fs.size());
    for (const auto &v : vs) m.vertices.emplace_back(v.x, v.y, v.z);
    for (const auto &f : fs) {
        if (static_cast<uint32_t>(f.a) >= in.vertex_count || static_cast<uint32_t>(f.b) >= in.vertex_count || static_cast<uint32_t>(f.c) >= in.vertex_count) {
            throw std::invalid_argument("face index out of range");
        }
        m.faces.emplace_back(f.a, f.b, f.c);
    }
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
        auto idSpan = items(independent_ids, count, "independent_ids");
        std::vector<softvolume::Id> ids(idSpan.begin(), idSpan.end());
        auto s = std::make_unique<SoftVolumeSolver>();
        s->solver = std::make_unique<softvolume::PoseSolver>(std::move(ids));
        return s.release();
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
    if (output) *output = {};
    if (!solver) return SOFTVOLUME_INVALID;
    if (!pose || !output) {
        solver->lastError = "missing pose or output";
        return SOFTVOLUME_INVALID;
    }
    solver->lastError.clear();
    solver->fallbackReason.clear();

    try {
        SoftVolumeSettings cfg = settings ? *settings : apiDefaults();
        if (!std::isfinite(cfg.cell) || (skin_quality != SOFTVOLUME_NO_SKIN && !std::isfinite(cfg.skin_cell))) {
            throw std::invalid_argument("cell sizes must be finite");
        }
        softvolume::ReconstructionRequest req;
        req.settings.cellSize = cfg.cell > 0.0 ? cfg.cell : 0.05;
        req.settings.maxIterations = cfg.iterations > 0 ? cfg.iterations : 32;
        req.settings.settleIterations = cfg.settle_iterations;
        req.settings.useControlSpread = (cfg.control_seed != 0);
        req.settings.volume.transport = cfg.locality;
        req.settings.volume.implicitFlow = (cfg.locality > 0.0);
        solver->solver->setLiveStressTolerance(cfg.live_stress_tolerance);

        double totalTarget = 0.0;
        for (const auto &inR : items(pose->regions, pose->region_count, "pose.regions")) {
            softvolume::Region reg;
            reg.id = inR.id;
            reg.modular = (inR.modular != 0);
            reg.targetVolume = inR.volume;
            totalTarget += inR.volume;
            for (const auto &inB : items(inR.bones, inR.bone_count, "region.bones")) {
                softvolume::Bone bn;
                bn.id = inB.id;
                bn.mesh = readMesh(inB.mesh);
                reg.bones.push_back(std::move(bn));
            }
            for (const auto &inP : items(inR.points, inR.point_count, "region.points")) {
                softvolume::ControlPoint pt;
                pt.id = inP.id;
                pt.position = softvolume::Vec3(inP.position.x, inP.position.y, inP.position.z);
                pt.tightness = inP.tightness;
                reg.points.push_back(pt);
            }
            req.regions.push_back(std::move(reg));
        }
        for (const auto &inC : items(pose->couplings, pose->coupling_count, "pose.couplings")) {
            req.couplings.push_back({inC.first, inC.second});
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
            uint32_t ei = 0;
            for (const auto &inEx : items(pose->extra_solids, pose->extra_count, "pose.extra_solids")) {
                softvolume::ExtraSolid ex;
                ex.id = static_cast<softvolume::Id>(++ei);
                ex.mesh = readMesh(inEx);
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
    } catch (const std::invalid_argument &e) {
        std::memset(output, 0, sizeof(SoftVolumeFrame));
        solver->lastError = e.what();
        return SOFTVOLUME_INVALID;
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
