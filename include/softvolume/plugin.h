#ifndef SOFTVOLUME_PLUGIN_H
#define SOFTVOLUME_PLUGIN_H

#include <stdint.h>

#if defined(_WIN32)
#if defined(SOFTVOLUME_BUILDING_PLUGIN)
#define SOFTVOLUME_EXPORT __declspec(dllexport)
#else
#define SOFTVOLUME_EXPORT __declspec(dllimport)
#endif
#define SOFTVOLUME_CALL __cdecl
#else
#define SOFTVOLUME_EXPORT __attribute__((visibility("default")))
#define SOFTVOLUME_CALL
#endif

#ifdef __cplusplus
extern "C" {
#endif

//first rough flat C export test (brittle across versions, will switch to a versioned api table soon, issue 22)
typedef struct SoftVolumeSolver SoftVolumeSolver;

typedef struct SoftVolumeVec3 {
    double x, y, z;
} SoftVolumeVec3;

typedef struct SoftVolumeFace {
    int32_t a, b, c;
} SoftVolumeFace;

typedef struct SoftVolumeMesh {
    const SoftVolumeVec3 *vertices;
    const SoftVolumeFace *faces;
    uint32_t vertex_count, face_count;
} SoftVolumeMesh;

SOFTVOLUME_EXPORT SoftVolumeSolver *SOFTVOLUME_CALL softvolume_create(void);
SOFTVOLUME_EXPORT void SOFTVOLUME_CALL softvolume_destroy(SoftVolumeSolver *solver);
SOFTVOLUME_EXPORT int32_t SOFTVOLUME_CALL softvolume_solve_mesh(SoftVolumeSolver *solver, const SoftVolumeMesh *bone, double target_vol, double cell, SoftVolumeMesh *out_mesh);

#ifdef __cplusplus
}
#endif
#endif
