#ifndef SOFTVOLUME_PLUGIN_H
#define SOFTVOLUME_PLUGIN_H

//versioned C ABI 1 plugin contract for SoftVolume 0.1.0
//https://en.wikipedia.org/wiki/Application_binary_interface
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

#define SOFTVOLUME_ABI_VERSION 1u
typedef struct SoftVolumeSolver SoftVolumeSolver;

enum { SOFTVOLUME_OK = 0, SOFTVOLUME_INVALID = 1, SOFTVOLUME_SOLVE_FAILED = 2, SOFTVOLUME_SKIN_FAILED = 3, SOFTVOLUME_INTERNAL = 4 };
enum { SOFTVOLUME_FULL = 0, SOFTVOLUME_PREVIEW = 1, SOFTVOLUME_ADAPTIVE = 2, SOFTVOLUME_LIVE = 3 };
enum { SOFTVOLUME_CHECKED = 0, SOFTVOLUME_VISUAL = 1, SOFTVOLUME_NO_SKIN = 2 };
enum { SOFTVOLUME_PASS_INITIAL = 0, SOFTVOLUME_PASS_FULL, SOFTVOLUME_PASS_PREVIEW, SOFTVOLUME_PASS_FALLBACK, SOFTVOLUME_PASS_RIGID, SOFTVOLUME_PASS_ADAPTIVE, SOFTVOLUME_PASS_LIVE };

typedef struct SoftVolumeVec3 {
    double x, y, z;
} SoftVolumeVec3;

typedef struct SoftVolumeFace {
    int32_t a, b, c;
} SoftVolumeFace;

//closed triangle mesh with zero based indices and outward winding
typedef struct SoftVolumeMesh {
    const SoftVolumeVec3 *vertices;
    const SoftVolumeFace *faces;
    uint32_t vertex_count, face_count;
} SoftVolumeMesh;

typedef struct SoftVolumeBone {
    int32_t id;
    SoftVolumeMesh mesh;
} SoftVolumeBone;

typedef struct SoftVolumePoint {
    int32_t id, bone_id;
    SoftVolumeVec3 position;
    double tightness;
    int32_t anchor_face;
    SoftVolumeVec3 barycentric;
} SoftVolumePoint;

typedef struct SoftVolumeRegion {
    int32_t id;
    uint32_t modular;
    double volume, transport;
    const SoftVolumeBone *bones;
    uint32_t bone_count;
    const SoftVolumePoint *points;
    uint32_t point_count;
} SoftVolumeRegion;

typedef struct SoftVolumeCoupling {
    int32_t first, second;
} SoftVolumeCoupling;

typedef struct SoftVolumePose {
    const SoftVolumeRegion *regions;
    uint32_t region_count;
    const SoftVolumeCoupling *couplings;
    uint32_t coupling_count;
    const SoftVolumeMesh *extra_solids;
    uint32_t extra_count;
} SoftVolumePose;

typedef struct SoftVolumeSettings {
    double cell, skin_cell, tolerance, bending, tension, locality, live_stress_tolerance;
    int32_t iterations, settle_iterations;
    uint32_t control_seed, facing_points;
} SoftVolumeSettings;

typedef struct SoftVolumeSurface {
    SoftVolumeMesh mesh;
    const SoftVolumeVec3 *normals;
} SoftVolumeSurface;

typedef struct SoftVolumeFrame {
    SoftVolumeSurface flesh, skin;
    double volume, target_volume;
    uint32_t pass, display_only;
    const char *fallback_reason;
} SoftVolumeFrame;

//versioned function table returned by softvolume_get_api(SOFTVOLUME_ABI_VERSION)
typedef struct SoftVolumeApi {
    uint32_t abi_version, struct_size;
    const char *version;
    SoftVolumeSettings(SOFTVOLUME_CALL *defaults)(void);
    SoftVolumeSolver *(SOFTVOLUME_CALL *create)(const int32_t *independent_ids, uint32_t count);
    void(SOFTVOLUME_CALL *destroy)(SoftVolumeSolver *solver);
    void(SOFTVOLUME_CALL *reset)(SoftVolumeSolver *solver);
    int32_t(SOFTVOLUME_CALL *solve)(SoftVolumeSolver *solver, const SoftVolumePose *pose, const SoftVolumeSettings *settings, uint32_t flesh_quality, uint32_t skin_quality, SoftVolumeFrame *output);
    const char *(SOFTVOLUME_CALL *error)(const SoftVolumeSolver *solver);
} SoftVolumeApi;

typedef const SoftVolumeApi *(SOFTVOLUME_CALL *SoftVolumeGetApi)(uint32_t abi_version);
SOFTVOLUME_EXPORT const SoftVolumeApi *SOFTVOLUME_CALL softvolume_get_api(uint32_t abi_version);

#ifdef __cplusplus
}
#endif
#endif
