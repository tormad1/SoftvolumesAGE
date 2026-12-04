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
    #fixed 64 bit pointer truncation: ctypes defaults restype to c_int unless specified
    _dll.softvolume_get_api.argtypes = [ctypes.c_uint32]
    _dll.softvolume_get_api.restype = ctypes.POINTER(SoftVolumeApi)
    ptr = _dll.softvolume_get_api(SOFTVOLUME_ABI_VERSION)
    if not ptr:
        raise RuntimeError("softvolume_get_api returned null for ABI 1")
    api = ptr.contents
    if api.abi_version != SOFTVOLUME_ABI_VERSION or api.struct_size != ctypes.sizeof(SoftVolumeApi):
        raise RuntimeError("softvolume.dll ABI struct size mismatch")
    _api = api
    return _api


def ensure_solver(path):
    global _solver
    api = load_api(path)
    if not _solver:
        _solver = api.create(None, 0)
        if not _solver:
            raise RuntimeError("softvolume create() returned null")
    return api, _solver


def destroy_solver():
    global _solver
    if _api is not None and _solver:
        _api.destroy(_solver)
    _solver = None


#convert an evaluated blender mesh object into ctypes SoftVolumeVec3 and SoftVolumeFace arrays
def read_blender_mesh(obj, depsgraph):
    ev = obj.evaluated_get(depsgraph)
    me = ev.to_mesh()
    try:
        me.calc_loop_triangles()
        nv = len(me.vertices)
        nf = len(me.loop_triangles)
        v_arr = (SoftVolumeVec3 * nv)()
        f_arr = (SoftVolumeFace * nf)()
        for i, v in enumerate(me.vertices):
            v_arr[i] = SoftVolumeVec3(v.co.x, v.co.y, v.co.z)
        for i, tri in enumerate(me.loop_triangles):
            f_arr[i] = SoftVolumeFace(tri.vertices[0], tri.vertices[1], tri.vertices[2])
        return v_arr, f_arr, SoftVolumeMesh(v_arr, f_arr, nv, nf)
    finally:
        ev.to_mesh_clear()


#create or update a blender mesh object from an SoftVolumeSurface output buffer
def write_blender_mesh(name, surf, collection):
    import bpy
    nv = surf.mesh.vertex_count
    nf = surf.mesh.face_count
    if nv == 0 or nf == 0:
        return None

    obj = bpy.data.objects.get(name)
    if obj is None or obj.type != "MESH":
        me = bpy.data.meshes.new(name)
        obj = bpy.data.objects.new(name, me)
        collection.objects.link(obj)
    else:
        me = obj.data

    #fast in place vertex update when live topology did not change
    if len(me.vertices) == nv and len(me.polygons) == nf:
        flat = [0.0] * (nv * 3)
        for i in range(nv):
            p = surf.mesh.vertices[i]
            j = i * 3
            flat[j] = p.x
            flat[j + 1] = p.y
            flat[j + 2] = p.z
        me.vertices.foreach_set("co", flat)
        me.update()
        return obj

    verts = [(surf.mesh.vertices[i].x, surf.mesh.vertices[i].y, surf.mesh.vertices[i].z) for i in range(nv)]
    faces = [(surf.mesh.faces[i].a, surf.mesh.faces[i].b, surf.mesh.faces[i].c) for i in range(nf)]
    me.clear_geometry()
    me.from_pydata(verts, [], faces)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    return obj
