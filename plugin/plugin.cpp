#include <softvolume/plugin.h>
#include <softvolume/softvolume.hpp>
#include <softvolume/animation.hpp>

#include <vector>

struct SoftVolumeSolver {
    softvolume::PoseSolver solver;
    std::vector<SoftVolumeVec3> outVerts;
    std::vector<SoftVolumeFace> outFaces;
};

extern "C" {

SoftVolumeSolver *SOFTVOLUME_CALL softvolume_create(void) {
    return new SoftVolumeSolver();
}

void SOFTVOLUME_CALL softvolume_destroy(SoftVolumeSolver *solver) {
    delete solver;
}

//rough first dll test exporting a single bone mesh solve directly
int32_t SOFTVOLUME_CALL softvolume_solve_mesh(SoftVolumeSolver *solver, const SoftVolumeMesh *bone, double target_vol, double cell, SoftVolumeMesh *out_mesh) {
    if (!solver || !bone || !out_mesh) return 1;

    softvolume::ReconstructionRequest req;
    req.settings.cellSize = cell > 0.0 ? cell : 0.05;
    softvolume::Region reg;
    reg.id = 1;
    reg.targetVolume = target_vol;
    softvolume::Bone bn;
    bn.id = 1;
    for (uint32_t i = 0; i < bone->vertex_count; ++i) bn.mesh.vertices.emplace_back(bone->vertices[i].x, bone->vertices[i].y, bone->vertices[i].z);
    for (uint32_t i = 0; i < bone->face_count; ++i) bn.mesh.faces.emplace_back(bone->faces[i].a, bone->faces[i].b, bone->faces[i].c);
    reg.bones.push_back(std::move(bn));
    req.regions.push_back(std::move(reg));

    softvolume::PoseResult pr = solver->solver.solve(req, softvolume::PoseQuality::Full);
    if (!pr.reconstruction.ok() || pr.reconstruction.regions.empty()) return 2;

    const auto &m = pr.reconstruction.regions[0].mesh;
    solver->outVerts.clear();
    solver->outFaces.clear();
    for (const auto &v : m.vertices) solver->outVerts.push_back({v.x(), v.y(), v.z()});
    for (const auto &f : m.faces) solver->outFaces.push_back({f[0], f[1], f[2]});

    out_mesh->vertices = solver->outVerts.empty() ? nullptr : solver->outVerts.data();
    out_mesh->faces = solver->outFaces.empty() ? nullptr : solver->outFaces.data();
    out_mesh->vertex_count = static_cast<uint32_t>(solver->outVerts.size());
    out_mesh->face_count = static_cast<uint32_t>(solver->outFaces.size());
    return 0;
}

}
