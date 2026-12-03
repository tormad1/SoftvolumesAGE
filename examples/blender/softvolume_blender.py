bl_info = {"name": "SoftVolume Flesh & Skin", "author": "SoftVolume", "version": (0, 1, 0), "blender": (3, 6, 0), "location": "View3D > Sidebar > SoftVolume", "description": "Simple Blender bridge to softvolume.dll C ABI 1", "category": "Mesh"}

import ctypes
import os

#ctypes bindings mirroring include/softvolume/plugin.h ABI 1
#https://en.wikipedia.org/wiki/Foreign_function_interface
SOFTVOLUME_ABI_VERSION = 1
SOFTVOLUME_OK = 0
SOFTVOLUME_FULL = 0
SOFTVOLUME_PREVIEW = 1
SOFTVOLUME_ADAPTIVE = 2
SOFTVOLUME_LIVE = 3
SOFTVOLUME_CHECKED = 0
SOFTVOLUME_VISUAL = 1
SOFTVOLUME_NO_SKIN = 2


class SoftVolumeVec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class SoftVolumeFace(ctypes.Structure):
    _fields_ = [("a", ctypes.c_int32), ("b", ctypes.c_int32), ("c", ctypes.c_int32)]


class SoftVolumeMesh(ctypes.Structure):
    _fields_ = [("vertices", ctypes.POINTER(SoftVolumeVec3)), ("faces", ctypes.POINTER(SoftVolumeFace)), ("vertex_count", ctypes.c_uint32), ("face_count", ctypes.c_uint32)]


class SoftVolumeBone(ctypes.Structure):
    _fields_ = [("id", ctypes.c_int32), ("mesh", SoftVolumeMesh)]


class SoftVolumePoint(ctypes.Structure):
    _fields_ = [("id", ctypes.c_int32), ("bone_id", ctypes.c_int32), ("position", SoftVolumeVec3), ("tightness", ctypes.c_double), ("anchor_face", ctypes.c_int32), ("barycentric", SoftVolumeVec3)]


class SoftVolumeRegion(ctypes.Structure):
    _fields_ = [("id", ctypes.c_int32), ("modular", ctypes.c_uint32), ("volume", ctypes.c_double), ("transport", ctypes.c_double), ("bones", ctypes.POINTER(SoftVolumeBone)), ("bone_count", ctypes.c_uint32), ("points", ctypes.POINTER(SoftVolumePoint)), ("point_count", ctypes.c_uint32)]


class SoftVolumeCoupling(ctypes.Structure):
    _fields_ = [("first", ctypes.c_int32), ("second", ctypes.c_int32)]


class SoftVolumePose(ctypes.Structure):
    _fields_ = [("regions", ctypes.POINTER(SoftVolumeRegion)), ("region_count", ctypes.c_uint32), ("couplings", ctypes.POINTER(SoftVolumeCoupling)), ("coupling_count", ctypes.c_uint32), ("extra_solids", ctypes.POINTER(SoftVolumeMesh)), ("extra_count", ctypes.c_uint32)]


class SoftVolumeSettings(ctypes.Structure):
    _fields_ = [("cell", ctypes.c_double), ("skin_cell", ctypes.c_double), ("tolerance", ctypes.c_double), ("bending", ctypes.c_double), ("tension", ctypes.c_double), ("locality", ctypes.c_double), ("live_stress_tolerance", ctypes.c_double), ("iterations", ctypes.c_int32), ("settle_iterations", ctypes.c_int32), ("control_seed", ctypes.c_uint32), ("facing_points", ctypes.c_uint32)]


class SoftVolumeSurface(ctypes.Structure):
    _fields_ = [("mesh", SoftVolumeMesh), ("normals", ctypes.POINTER(SoftVolumeVec3))]


class SoftVolumeFrame(ctypes.Structure):
    _fields_ = [("flesh", SoftVolumeSurface), ("skin", SoftVolumeSurface), ("volume", ctypes.c_double), ("target_volume", ctypes.c_double), ("pass_kind", ctypes.c_uint32), ("display_only", ctypes.c_uint32), ("fallback_reason", ctypes.c_char_p)]


DEFAULTS_FN = ctypes.CFUNCTYPE(SoftVolumeSettings)
CREATE_FN = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.POINTER(ctypes.c_int32), ctypes.c_uint32)
DESTROY_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
RESET_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
SOLVE_FN = ctypes.CFUNCTYPE(ctypes.c_int32, ctypes.c_void_p, ctypes.POINTER(SoftVolumePose), ctypes.POINTER(SoftVolumeSettings), ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(SoftVolumeFrame))
ERROR_FN = ctypes.CFUNCTYPE(ctypes.c_char_p, ctypes.c_void_p)


class SoftVolumeApi(ctypes.Structure):
    _fields_ = [("abi_version", ctypes.c_uint32), ("struct_size", ctypes.c_uint32), ("version", ctypes.c_char_p), ("defaults", DEFAULTS_FN), ("create", CREATE_FN), ("destroy", DESTROY_FN), ("reset", RESET_FN), ("solve", SOLVE_FN), ("error", ERROR_FN)]


_dll = None
_api = None
_solver = None


def default_dll_path():
    local = os.environ.get("LOCALAPPDATA", "")
    p1 = os.path.join(local, "SoftVolume", "RepoBuild", "softvolume.dll")
    if os.path.exists(p1):
        return p1
    return os.path.join(local, "SoftVolume", "Standalone", "x64-Release", "softvolume.dll")


def load_api(path):
    global _dll, _api
    if _api is not None:
        return _api
    _dll = ctypes.CDLL(path)
    ptr = _dll.softvolume_get_api(SOFTVOLUME_ABI_VERSION)
    if not ptr:
        raise RuntimeError("softvolume_get_api returned null")
    _api = ptr.contents
    return _api
