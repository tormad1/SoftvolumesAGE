bl_info = {"name": "SoftVolume Flesh & Skin", "author": "SoftVolume", "version": (0, 2, 0), "blender": (3, 6, 0), "location": "View3D > Sidebar > SoftVolume", "description": "Blender bridge to softvolume.dll C ABI 1", "category": "Mesh"}

import ctypes, math, os, time

#c abi 1 bindings matching include/softvolume/plugin.h so blender talks to the dll
#https://en.wikipedia.org/wiki/Foreign_function_interface
SOFTVOLUME_ABI_VERSION = 1; SOFTVOLUME_OK = 0
SOFTVOLUME_FULL = 0; SOFTVOLUME_PREVIEW = 1; SOFTVOLUME_ADAPTIVE = 2; SOFTVOLUME_LIVE = 3
SOFTVOLUME_CHECKED = 0; SOFTVOLUME_VISUAL = 1; SOFTVOLUME_NO_SKIN = 2

class SoftVolumeVec3(ctypes.Structure): _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]
class SoftVolumeFace(ctypes.Structure): _fields_ = [("a", ctypes.c_int32), ("b", ctypes.c_int32), ("c", ctypes.c_int32)]
class SoftVolumeMesh(ctypes.Structure): _fields_ = [("vertices", ctypes.POINTER(SoftVolumeVec3)), ("faces", ctypes.POINTER(SoftVolumeFace)), ("vertex_count", ctypes.c_uint32), ("face_count", ctypes.c_uint32)]
class SoftVolumeBone(ctypes.Structure): _fields_ = [("id", ctypes.c_int32), ("mesh", SoftVolumeMesh)]
class SoftVolumePoint(ctypes.Structure): _fields_ = [("id", ctypes.c_int32), ("bone_id", ctypes.c_int32), ("position", SoftVolumeVec3), ("tightness", ctypes.c_double), ("anchor_face", ctypes.c_int32), ("barycentric", SoftVolumeVec3)]
class SoftVolumeRegion(ctypes.Structure): _fields_ = [("id", ctypes.c_int32), ("modular", ctypes.c_uint32), ("volume", ctypes.c_double), ("transport", ctypes.c_double), ("bones", ctypes.POINTER(SoftVolumeBone)), ("bone_count", ctypes.c_uint32), ("points", ctypes.POINTER(SoftVolumePoint)), ("point_count", ctypes.c_uint32)]
class SoftVolumeCoupling(ctypes.Structure): _fields_ = [("first", ctypes.c_int32), ("second", ctypes.c_int32)]
class SoftVolumePose(ctypes.Structure): _fields_ = [("regions", ctypes.POINTER(SoftVolumeRegion)), ("region_count", ctypes.c_uint32), ("couplings", ctypes.POINTER(SoftVolumeCoupling)), ("coupling_count", ctypes.c_uint32), ("extra_solids", ctypes.POINTER(SoftVolumeMesh)), ("extra_count", ctypes.c_uint32)]
class SoftVolumeSettings(ctypes.Structure): _fields_ = [("cell", ctypes.c_double), ("skin_cell", ctypes.c_double), ("tolerance", ctypes.c_double), ("bending", ctypes.c_double), ("tension", ctypes.c_double), ("locality", ctypes.c_double), ("live_stress_tolerance", ctypes.c_double), ("iterations", ctypes.c_int32), ("settle_iterations", ctypes.c_int32), ("control_seed", ctypes.c_uint32), ("facing_points", ctypes.c_uint32)]
class SoftVolumeSurface(ctypes.Structure): _fields_ = [("mesh", SoftVolumeMesh), ("normals", ctypes.POINTER(SoftVolumeVec3))]
class SoftVolumeFrame(ctypes.Structure): _fields_ = [("flesh", SoftVolumeSurface), ("skin", SoftVolumeSurface), ("volume", ctypes.c_double), ("target_volume", ctypes.c_double), ("pass_kind", ctypes.c_uint32), ("display_only", ctypes.c_uint32), ("fallback_reason", ctypes.c_char_p)]

_C = ctypes
DEFAULTS_FN = _C.CFUNCTYPE(SoftVolumeSettings)
CREATE_FN = _C.CFUNCTYPE(_C.c_void_p, _C.POINTER(_C.c_int32), _C.c_uint32)
DESTROY_FN = _C.CFUNCTYPE(None, _C.c_void_p)
RESET_FN = _C.CFUNCTYPE(None, _C.c_void_p)
SOLVE_FN = _C.CFUNCTYPE(_C.c_int32, _C.c_void_p, _C.POINTER(SoftVolumePose), _C.POINTER(SoftVolumeSettings), _C.c_uint32, _C.c_uint32, _C.POINTER(SoftVolumeFrame))
ERROR_FN = _C.CFUNCTYPE(_C.c_char_p, _C.c_void_p)
class SoftVolumeApi(_C.Structure): _fields_ = [("abi_version", _C.c_uint32), ("struct_size", _C.c_uint32), ("version", _C.c_char_p), ("defaults", DEFAULTS_FN), ("create", CREATE_FN), ("destroy", DESTROY_FN), ("reset", RESET_FN), ("solve", SOLVE_FN), ("error", ERROR_FN)]

_dll = None; _api = None; _solver = None; _loaded_path = ""
_muscle_solvers = {}; _muscle_meta = {}
_anim_hist = {"frame": None, "bones": None, "meshes": {}}
_BONE_RGBA = (0.92, 0.89, 0.80, 1.0); _MUSCLE_RGBA = (0.78, 0.18, 0.18, 0.88)
_FLESH_RGBA = (0.94, 0.50, 0.36, 0.50); _SKIN_RGBA = (0.90, 0.80, 0.72, 0.26)
_PT_ROLES = ("point", "muscle_anchor", "muscle_point"); _MUS_ROLES = ("muscle", "muscle_solved")

def clear_anim_history(): _anim_hist["frame"] = None; _anim_hist["bones"] = None; _anim_hist["meshes"].clear()
def _reset_main():
    if _api is not None and _solver: _api.reset(_solver)
#drop one muscle solver when its inputs change so the rest keep their live state
def _reset_muscle(m_name):
    msol = _muscle_solvers.get(m_name)
    if msol and _api is not None: _api.reset(msol)
    _muscle_meta.pop(m_name, None)

#find the dll next to the addon or fall back to the release build folder
def default_dll_path():
    env_p = os.environ.get("SOFTVOLUME_DLL_PATH", "")
    if env_p and os.path.exists(env_p): return env_p
    here = os.path.dirname(os.path.abspath(__file__))
    local_p = os.path.join(here, "softvolume.dll")
    return local_p if os.path.exists(local_p) else os.path.normpath(os.path.join(here, "..", "..", "build", "x64-release", "softvolume.dll"))

def resolve_dll_path(path):
    p = path.strip() if path else default_dll_path()
    try:
        import bpy; p = bpy.path.abspath(p)
    except ImportError: pass
    p = os.path.abspath(p)
    if os.path.exists(p): return p
    fb = os.path.abspath(default_dll_path())
    if os.path.exists(fb): return fb
    raise RuntimeError(f"softvolume.dll not found at: {p}")

#have to set restype here or ctypes chops 64 bit pointers down to int
def load_api(path):
    global _dll, _api, _loaded_path
    full_p = resolve_dll_path(path)
    if _api is not None and _loaded_path == full_p: return _api
    destroy_solver()
    _dll = _C.CDLL(full_p)
    _dll.softvolume_get_api.argtypes = [_C.c_uint32]; _dll.softvolume_get_api.restype = _C.POINTER(SoftVolumeApi)
    ptr = _dll.softvolume_get_api(SOFTVOLUME_ABI_VERSION)
    if not ptr: raise RuntimeError("softvolume_get_api returned null for ABI 1")
    api = ptr.contents
    if api.abi_version != SOFTVOLUME_ABI_VERSION or api.struct_size != _C.sizeof(SoftVolumeApi): raise RuntimeError("softvolume.dll ABI struct size mismatch")
    _api = api; _loaded_path = full_p
    return _api

def ensure_solver(path):
    global _solver
    api = load_api(path)
    if not _solver:
        _solver = api.create(None, 0)
        if not _solver: raise RuntimeError("softvolume create() returned null")
    return api, _solver

def ensure_muscle_solver(path, name):
    api = load_api(path)
    msol = _muscle_solvers.get(name)
    if not msol:
        msol = api.create(None, 0)
        if not msol: raise RuntimeError(f"softvolume create() returned null for muscle {name}")
        _muscle_solvers[name] = msol
    return api, msol

def destroy_solver():
    global _solver
    if _api is not None:
        if _solver: _api.destroy(_solver)
        for msol in _muscle_solvers.values():
            if msol: _api.destroy(msol)
    _solver = None; _muscle_solvers.clear(); _muscle_meta.clear(); clear_anim_history()

#grab evaluated world space mesh verts and faces for the dll
def read_blender_mesh(obj, depsgraph):
    va, fa, am, _, _ = _read_blender_mesh_bounds(obj, depsgraph); return va, fa, am

def _read_blender_mesh_bounds(obj, depsgraph):
    import mathutils
    ev = obj.evaluated_get(depsgraph); me = ev.to_mesh(); mw = ev.matrix_world
    try:
        me.calc_loop_triangles()
        nv, nf = len(me.vertices), len(me.loop_triangles)
        v_arr, f_arr = (SoftVolumeVec3 * nv)(), (SoftVolumeFace * nf)()
        sx = sy = sz = 0.0; lo = [1e30, 1e30, 1e30]; hi = [-1e30, -1e30, -1e30]
        for i, v in enumerate(me.vertices):
            w = mw @ v.co; v_arr[i] = SoftVolumeVec3(w.x, w.y, w.z)
            sx += w.x; sy += w.y; sz += w.z
            if w.x < lo[0]: lo[0] = w.x
            if w.y < lo[1]: lo[1] = w.y
            if w.z < lo[2]: lo[2] = w.z
            if w.x > hi[0]: hi[0] = w.x
            if w.y > hi[1]: hi[1] = w.y
            if w.z > hi[2]: hi[2] = w.z
        for i, tri in enumerate(me.loop_triangles): f_arr[i] = SoftVolumeFace(tri.vertices[0], tri.vertices[1], tri.vertices[2])
        ctr = mathutils.Vector((sx / nv, sy / nv, sz / nv)) if nv > 0 else mw.translation.copy()
        vol = max((hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]), 1e-5) if nv > 0 else 1e-5
        return v_arr, f_arr, SoftVolumeMesh(v_arr, f_arr, nv, nf), ctr, vol
    finally: ev.to_mesh_clear()

#kabsch rigid fit so frame smoothing moves prev verts with the bone instead of lagging behind
#https://en.wikipedia.org/wiki/Kabsch_algorithm
def _kabsch_rigid(prev_pts, cur_pts):
    import numpy as np
    if len(prev_pts) < 3 or len(prev_pts) != len(cur_pts):
        return (prev_pts.mean(axis=0) if len(prev_pts) else np.zeros(3)), np.eye(3), (cur_pts.mean(axis=0) if len(cur_pts) else np.zeros(3))
    pc, qc = prev_pts.mean(axis=0), cur_pts.mean(axis=0)
    u, _, vt = np.linalg.svd((prev_pts - pc).T @ (cur_pts - qc))
    r = vt.T @ u.T
    if np.linalg.det(r) < 0.0: vt[-1, :] *= -1.0; r = vt.T @ u.T
    return pc, r, qc

def _sample_bone_clouds(bone_world_verts):
    import numpy as np
    return [np.ctypeslib.as_array(va, shape=(n,)).view(np.float64).reshape(n, 3)[::max(1, n // 48)].copy() if n > 0 else np.zeros((0, 3), dtype=np.float64) for va, n in bone_world_verts]

def _assign_vertex_bones(verts, bone_clouds):
    import numpy as np
    nv = len(verts); pts_list = [c for c in bone_clouds if len(c)]
    if nv == 0 or not pts_list: return np.zeros(nv, dtype=np.int32)
    bpts = np.vstack(pts_list)
    bidx = np.concatenate([np.full(len(c), bi, dtype=np.int32) for bi, c in enumerate(bone_clouds) if len(c)])
    owner = np.zeros(nv, dtype=np.int32)
    for s in range(0, nv, 1024):
        diff = verts[s:s + 1024, None, :] - bpts[None, :, :]
        owner[s:s + 1024] = bidx[np.argmin(np.einsum("nki,nki->nk", diff, diff), axis=1)]
    return owner

#blend current live frame with previous bone moved frame to cut jitter
def _smooth_frame_mesh(name, surf, bone_clouds, scene, alpha, apply_smooth):
    import numpy as np
    nv, nf = surf.mesh.vertex_count, surf.mesh.face_count
    if nv == 0 or nf == 0: return None
    cur_v = np.ctypeslib.as_array(surf.mesh.vertices, shape=(nv,)).view(np.float64).reshape(nv, 3).copy()
    prev_bones, prev_frame = _anim_hist["bones"], _anim_hist["frame"]
    entry = _anim_hist["meshes"].get(name)
    if not apply_smooth or (prev_frame is not None and abs(int(scene.frame_current) - prev_frame) > 4) or prev_bones is None or len(prev_bones) != len(bone_clouds) or entry is None or len(entry["verts"]) != nv:
        _anim_hist["meshes"][name] = {"verts": cur_v, "owner": _assign_vertex_bones(cur_v, bone_clouds)}; return cur_v
    nb = len(bone_clouds); pc_all, qc_all = np.zeros((nb, 3)), np.zeros((nb, 3)); r_all = np.repeat(np.eye(3)[None, :, :], nb, axis=0)
    for bi in range(nb): pc_all[bi], r_all[bi], qc_all[bi] = _kabsch_rigid(prev_bones[bi], bone_clouds[bi])
    owner = entry["owner"]
    out_v = (1.0 - alpha) * cur_v + alpha * (np.einsum("nij,nj->ni", r_all[owner], entry["verts"] - pc_all[owner]) + qc_all[owner])
    entry["verts"] = out_v; return out_v

#write solved output mesh back into blender, fast in place update if vert count stayed the same
def write_blender_mesh(name, surf, collection, override_verts=None):
    import bpy, numpy as np
    nv, nf = surf.mesh.vertex_count, surf.mesh.face_count
    if nv == 0 or nf == 0: return None
    obj = bpy.data.objects.get(name)
    if obj is None or obj.type != "MESH":
        me = bpy.data.meshes.new(name); obj = bpy.data.objects.new(name, me); collection.objects.link(obj)
    else: me = obj.data
    arr = override_verts if override_verts is not None else np.ctypeslib.as_array(surf.mesh.vertices, shape=(nv,)).view(np.float64).reshape(nv, 3)
    if len(me.vertices) == nv and len(me.polygons) == nf:
        me.vertices.foreach_set("co", arr.ravel().tolist()); me.update(); return obj
    faces = np.ctypeslib.as_array(surf.mesh.faces, shape=(nf,)).view(np.int32).reshape(nf, 3).tolist()
    me.clear_geometry(); me.from_pydata(arr.tolist(), [], faces); me.polygons.foreach_set("use_smooth", [True] * len(me.polygons)); me.update()
    return obj

def apply_layer_material(obj, mat_name, rgba, wire=False):
    import bpy
    if obj is None or obj.type != "MESH": return
    obj.color = rgba; obj.show_wire = bool(wire)
    mat = bpy.data.materials.get(mat_name) or bpy.data.materials.new(name=mat_name)
    mat.diffuse_color = rgba
    if rgba[3] < 0.999:
        if hasattr(mat, "surface_render_method"): mat.surface_render_method = "BLENDED"
        elif hasattr(mat, "blend_method"): mat.blend_method = "BLEND"
    if mat.node_tree is None: mat.use_nodes = True
    if mat.node_tree is not None:
        bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is not None:
            bsdf.inputs["Base Color"].default_value = (rgba[0], rgba[1], rgba[2], 1.0); bsdf.inputs["Roughness"].default_value = 0.42
            if "Alpha" in bsdf.inputs: bsdf.inputs["Alpha"].default_value = rgba[3]
    if obj.data.materials: obj.data.materials[0] = mat
    else: obj.data.materials.append(mat)

#simple helpers for collections empties and bone parenting
def _get_collection(scene, name):
    import bpy
    col = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if col.name not in scene.collection.children: scene.collection.children.link(col)
    return col
def get_points_collection(scene): return _get_collection(scene, "SoftVolume_Points")
def get_muscles_collection(scene): return _get_collection(scene, "SoftVolume_Muscles")

def _spawn_empty(name, col, pos, display, size, role, **props):
    import bpy
    emp = bpy.data.objects.new(name, None); emp.empty_display_type = display; emp.empty_display_size = size; emp.location = pos
    col.objects.link(emp); emp["softvolume_role"] = role
    for k, v in props.items(): emp[k] = v
    return emp

def _select_only(context, obj):
    for o in context.selected_objects: o.select_set(False)
    obj.select_set(True); context.view_layer.objects.active = obj

def _layer_objects(scene, layer):
    import bpy
    if layer == "bone": return [o for o in scene.objects if o.get("softvolume_role") == "bone"]
    if layer == "muscle": return [o for o in scene.objects if o.get("softvolume_role") in _MUS_ROLES]
    if layer == "point": return [o for o in scene.objects if o.get("softvolume_role") in _PT_ROLES]
    obj = bpy.data.objects.get("SoftVolume_Flesh" if layer == "flesh" else "SoftVolume_Skin")
    return [obj] if obj is not None else []

def eval_world_pos(obj, depsgraph): return obj.evaluated_get(depsgraph).matrix_world.translation.copy()

#blender bone parenting puts the origin at the tail so shift by pb.length
def _bone_parent_matrix(parent_obj, parent_bone, deps=None):
    import mathutils
    mw_p = (parent_obj.evaluated_get(deps) if deps is not None else parent_obj).matrix_world
    if parent_bone and parent_obj.type == "ARMATURE":
        pb = parent_obj.pose.bones.get(parent_bone)
        if pb is not None: return mw_p @ pb.matrix @ mathutils.Matrix.Translation((0.0, pb.length, 0.0))
    return mw_p

def parent_keep_world(child_obj, parent_obj):
    import bpy, mathutils
    if parent_obj is None: return
    bpy.context.view_layer.update(); deps = bpy.context.evaluated_depsgraph_get()
    mw = child_obj.evaluated_get(deps).matrix_world.copy(); mw_p = parent_obj.evaluated_get(deps).matrix_world.copy()
    child_obj.parent_type = "OBJECT"; child_obj.parent = parent_obj
    child_obj.matrix_parent_inverse = mathutils.Matrix.Identity(4); child_obj.matrix_basis = mw_p.inverted_safe() @ mw
    bpy.context.view_layer.update()

def attach_object_to_target(child_obj, target_obj, bone_name=""):
    import bpy
    if target_obj is None: return
    bpy.context.view_layer.update(); mw = child_obj.matrix_world.copy()
    if target_obj.type == "ARMATURE" and bone_name:
        child_obj.parent = target_obj; child_obj.parent_type = "BONE"; child_obj.parent_bone = bone_name
        child_obj.matrix_parent_inverse = _bone_parent_matrix(target_obj, bone_name).inverted_safe(); child_obj.matrix_world = mw
        bpy.context.view_layer.update(); return
    parent_keep_world(child_obj, target_obj)

def world_bound_center(obj):
    import mathutils
    if hasattr(obj, "bound_box") and len(obj.bound_box) == 8: return sum((obj.matrix_world @ mathutils.Vector(pt) for pt in obj.bound_box), mathutils.Vector()) * 0.125
    return obj.matrix_world.translation.copy()

def nearest_bone_object(scene, world_pos):
    bones = [o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
    return min(bones, key=lambda b: (world_bound_center(b) - world_pos).length_squared) if bones else None

def _muscle_anchor_default_pos(bone_obj, other_pos, depsgraph):
    aim = world_bound_center(bone_obj) * 0.60 + other_pos * 0.40
    if bone_obj.type == "MESH" and len(bone_obj.data.vertices) > 0:
        mw = bone_obj.evaluated_get(depsgraph).matrix_world
        ok, loc, _n, _fi = bone_obj.closest_point_on_mesh(mw.inverted_safe() @ aim)
        if ok: return mw @ loc
    return aim

def _find_muscle_group(scene, m_name):
    origin = insertion = frame = mesh = None; pts = []
    for o in scene.objects:
        if o.get("softvolume_muscle") != m_name: continue
        r = o.get("softvolume_role", "")
        if r == "muscle_anchor":
            if o.get("softvolume_end") == "origin": origin = o
            else: insertion = o
        elif r == "muscle_frame": frame = o
        elif r == "muscle_point": pts.append(o)
        elif r == "muscle_solved": mesh = o
    pts.sort(key=lambda o: o.name); return origin, insertion, frame, pts, mesh

def _all_muscle_names(scene): return sorted({o.get("softvolume_muscle") for o in scene.objects if o.get("softvolume_role") == "muscle_anchor" and o.get("softvolume_muscle")})

#midpoint frame between muscle origin and insertion so shaping points ride along naturally
def _ensure_muscle_frame(scene, m_name, origin, insertion):
    import bpy, mathutils
    _o, _i, frame, _pts, _m = _find_muscle_group(scene, m_name)
    if frame is None:
        frame = _spawn_empty(f"SV_MFrame_{m_name}", get_muscles_collection(scene), (0.0, 0.0, 0.0), "PLAIN_AXES", 0.0001, "muscle_frame", softvolume_muscle=m_name)
        frame.hide_viewport = False; frame.hide_render = True; frame.hide_select = True
    p0 = origin.matrix_world.translation.copy(); d = insertion.matrix_world.translation - p0
    if d.length > 1e-6:
        if origin.parent is not None: origin.matrix_parent_inverse = _bone_parent_matrix(origin.parent, origin.parent_bone if origin.parent_type == "BONE" else "").inverted_safe()
        origin.matrix_world = mathutils.Matrix.Translation(p0) @ d.to_track_quat("Z", "Y").to_matrix().to_4x4()
    for c in list(frame.constraints): frame.constraints.remove(c)
    for ctype, tgt, infl in (("COPY_LOCATION", origin, 1.0), ("COPY_LOCATION", insertion, 0.5), ("COPY_ROTATION", origin, 1.0), ("DAMPED_TRACK", insertion, 1.0)):
        c = frame.constraints.new(ctype); c.target = tgt; c.influence = infl
        if ctype == "DAMPED_TRACK": c.track_axis = "TRACK_Z"
    bpy.context.view_layer.update(); return frame

#solve every attachment muscle first so skin wraps around them in the main pass
def _solve_attachment_muscles(scene, api, props, live_override, deps):
    names = _all_muscle_names(scene)
    for k in [k for k in _muscle_solvers if k not in names]:
        if _muscle_solvers[k]: api.destroy(_muscle_solvers[k])
        del _muscle_solvers[k]; _muscle_meta.pop(k, None)
    if not names: return {}
    mcol = get_muscles_collection(scene); solved_meshes = {}
    for m_name in names:
        origin, insertion, _frame, m_pts, m_mesh = _find_muscle_group(scene, m_name)
        if origin is None or insertion is None: continue
        p0, p1 = eval_world_pos(origin, deps), eval_world_pos(insertion, deps)
        span_len = max(1e-4, (p1 - p0).length)
        vol = float(m_mesh.get("softvolume_muscle_volume", 0.0)) if m_mesh is not None else 0.0
        if vol <= 0.0: vol = float(origin.get("softvolume_muscle_volume", 0.0))
        if vol <= 0.0: r_def = max(0.004, 0.095 * span_len); vol = 0.65 * math.pi * r_def * r_def * span_len
        sig = (round(vol, 8), tuple(round(float(po.get("softvolume_tightness", 0.0)), 5) for po in m_pts))
        _api_m, msol = ensure_muscle_solver(props.dll_path, m_name)
        need_full = (not live_override) or (_muscle_meta.get(m_name) != sig)
        if need_full: api.reset(msol); _muscle_meta[m_name] = sig
        v0 = (SoftVolumeVec3 * 1)(SoftVolumeVec3(p0.x, p0.y, p0.z)); v1 = (SoftVolumeVec3 * 1)(SoftVolumeVec3(p1.x, p1.y, p1.z))
        f0, f1 = SoftVolumeFace(), SoftVolumeFace()
        b_arr = (SoftVolumeBone * 2)(SoftVolumeBone(1, SoftVolumeMesh(v0, _C.pointer(f0), 1, 0)), SoftVolumeBone(2, SoftVolumeMesh(v1, _C.pointer(f1), 1, 0)))
        all_pts = [(p0, 0.88), (p1, 0.88)] + [(eval_world_pos(po, deps), max(0.0, min(1.0, float(po.get("softvolume_tightness", 0.0))))) for po in m_pts]
        p_arr = (SoftVolumePoint * len(all_pts))(*[SoftVolumePoint(200 + i, 1, SoftVolumeVec3(wp.x, wp.y, wp.z), tg, 0, SoftVolumeVec3(1.0, 0.0, 0.0)) for i, (wp, tg) in enumerate(all_pts)])
        reg = SoftVolumeRegion(1, 0, vol, 0.1, b_arr, 2, p_arr, len(all_pts)); pose = SoftVolumePose(_C.pointer(reg), 1, None, 0, None, 0)
        cfg = api.defaults(); cfg.cell = max(0.0014, min(props.cell_size, 0.45 * math.sqrt(max(1e-9, vol / (math.pi * span_len))))); cfg.iterations = props.iterations; cfg.locality = 0.1
        fr = SoftVolumeFrame()
        rc = api.solve(msol, _C.byref(pose), _C.byref(cfg), SOFTVOLUME_LIVE if (not need_full and live_override) else int(props.flesh_quality), SOFTVOLUME_NO_SKIN, _C.byref(fr))
        if rc != SOFTVOLUME_OK: msg = api.error(msol); raise RuntimeError(f"muscle '{m_name}' solve failed ({rc}): {msg.decode('utf-8', 'ignore') if msg else 'unknown'}")
        obj = write_blender_mesh(f"SV_Muscle_{m_name}", fr.flesh, mcol)
        if obj is not None:
            obj["softvolume_role"] = "muscle_solved"; obj["softvolume_muscle"] = m_name; obj["softvolume_muscle_volume"] = float(vol)
            if props.auto_materials and not live_override: apply_layer_material(obj, "SoftVolume_Mat_Muscle", _MUSCLE_RGBA)
            nv_m, nf_m = fr.flesh.mesh.vertex_count, fr.flesh.mesh.face_count
            va_m, fa_m = (SoftVolumeVec3 * nv_m)(), (SoftVolumeFace * nf_m)()
            _C.memmove(va_m, fr.flesh.mesh.vertices, _C.sizeof(SoftVolumeVec3) * nv_m); _C.memmove(fa_m, fr.flesh.mesh.faces, _C.sizeof(SoftVolumeFace) * nf_m)
            solved_meshes[obj.name] = (va_m, fa_m, SoftVolumeMesh(va_m, fa_m, nv_m, nf_m))
    return solved_meshes

#spread points evenly over any bone mesh using farthest first traversal
#https://en.wikipedia.org/wiki/Farthest-first_traversal
def sample_bone_surface_points(bone_obj, depsgraph, count, offset):
    ev = bone_obj.evaluated_get(depsgraph); me = ev.to_mesh(); mw = ev.matrix_world; nmat = mw.to_3x3().inverted_safe().transposed()
    try:
        me.calc_loop_triangles()
        cands = [(mw @ v.co, (nmat @ v.normal).normalized()) for v in me.vertices]
        for tri in me.loop_triangles:
            v0, v1, v2 = (mw @ me.vertices[idx].co for idx in tri.vertices)
            fn = (v1 - v0).cross(v2 - v0)
            if fn.length <= 1e-12: continue
            fn.normalize()
            for w0, w1, w2 in ((0.3333, 0.3333, 0.3334), (0.6, 0.2, 0.2), (0.2, 0.6, 0.2), (0.2, 0.2, 0.6), (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5)): cands.append((w0 * v0 + w1 * v1 + w2 * v2, fn))
        if not cands or count <= 0: return []
        chosen = [cands[0]]; min_d2 = [(c[0] - chosen[0][0]).length_squared for c in cands]
        while len(chosen) < min(count, len(cands)):
            pick = cands[max(range(len(cands)), key=lambda idx: min_d2[idx])]; chosen.append(pick)
            for idx, cand in enumerate(cands):
                d2 = (cand[0] - pick[0]).length_squared
                if d2 < min_d2[idx]: min_d2[idx] = d2
        return [wp + offset * wn for wp, wn in chosen]
    finally: ev.to_mesh_clear()

#main solve entry: gather tagged bones points muscles and push to softvolume.dll
def solve_scene(scene, live_override=False, depsgraph=None):
    import bpy
    t0 = time.perf_counter(); props = scene.softvolume_props
    api, sol = ensure_solver(props.dll_path)
    deps = depsgraph if depsgraph is not None else bpy.context.evaluated_depsgraph_get()
    solved_mus = _solve_attachment_muscles(scene, api, props, live_override, deps)
    bone_objs = sorted([o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"], key=lambda o: o.name)
    pt_objs = sorted([o for o in scene.objects if o.get("softvolume_role") == "point"], key=lambda o: o.name)
    mus_objs = sorted([o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") in _MUS_ROLES], key=lambda o: o.name)
    if not bone_objs: raise RuntimeError("no mesh objects tagged as Bone (select a closed mesh and click Set Bone)")
    if props.auto_materials and not live_override:
        for b in bone_objs: apply_layer_material(b, "SoftVolume_Mat_Bone", _BONE_RGBA)
        for m in mus_objs: apply_layer_material(m, "SoftVolume_Mat_Muscle", _MUSCLE_RGBA)

    keep = []; bone_idx = {o.name: i for i, o in enumerate(bone_objs)}; bone_by_arm = {}
    for i, obj in enumerate(bone_objs):
        if obj.parent is not None and obj.parent.type == "ARMATURE" and obj.parent_type == "BONE" and obj.parent_bone: bone_by_arm[(obj.parent.name, obj.parent_bone)] = i
        for mod in getattr(obj, "modifiers", []):
            if mod.type == "ARMATURE" and mod.object is not None and len(obj.vertex_groups) == 1: bone_by_arm.setdefault((mod.object.name, obj.vertex_groups[0].name), i)
    bone_meshes, bone_ctrs, bone_bboxes, bone_wverts = [], [], [], []
    for obj in bone_objs:
        va, fa, am, ctr, bvol = _read_blender_mesh_bounds(obj, deps); keep.extend([va, fa])
        bone_meshes.append(am); bone_ctrs.append(ctr); bone_bboxes.append(bvol); bone_wverts.append((va, am.vertex_count))

    #match each flesh point to its parent bone or nearest bone vert
    pt_id = {o.name: 100 + i for i, o in enumerate(pt_objs)}; pt_slot = []
    for obj in pt_objs:
        par = obj.parent
        if par is not None and par.name in bone_idx: pt_slot.append(bone_idx[par.name])
        elif par is not None and par.type == "ARMATURE" and obj.parent_type == "BONE" and (par.name, obj.parent_bone) in bone_by_arm: pt_slot.append(bone_by_arm[(par.name, obj.parent_bone)])
        else:
            w = obj.matrix_world.translation; best_b, best_d2 = 0, 1e30
            for bi, (va, nverts) in enumerate(bone_wverts):
                if nverts == 0:
                    d2 = (bone_ctrs[bi] - w).length_squared
                    if d2 < best_d2: best_d2, best_b = d2, bi
                else:
                    for vi in range(0, nverts, max(1, nverts // 64)):
                        v = va[vi]; d2 = (v.x - w.x) ** 2 + (v.y - w.y) ** 2 + (v.z - w.z) ** 2
                        if d2 < best_d2: best_d2, best_b = d2, bi
            pt_slot.append(best_b)

    couplings = sorted({(min(pt_id[o.name], pt_id[pr]), max(pt_id[o.name], pt_id[pr])) for o in pt_objs for pr in (o.get("softvolume_coupled_to", ""),) if pr and pr in pt_id and pr != o.name})
    if len(bone_objs) > 1:
        weights = [float(b.get("softvolume_weight", 0.0)) for b in bone_objs]; use_w = all(w > 0.0 for w in weights)
        total_w = sum(weights) if use_w else sum(bone_bboxes); regs_arr = (SoftVolumeRegion * len(bone_objs))()
        for bi, b_obj in enumerate(bone_objs):
            b_one = (SoftVolumeBone * 1)(SoftVolumeBone(bi + 1, bone_meshes[bi]))
            owned = [pi for pi, slot in enumerate(pt_slot) if slot == bi]
            p_arr = (SoftVolumePoint * len(owned))(*[SoftVolumePoint(100 + pi, bi + 1, SoftVolumeVec3(*pt_objs[pi].matrix_world.translation), max(0.0, min(1.0, float(pt_objs[pi].get("softvolume_tightness", 0.0)))), 0, SoftVolumeVec3(1.0, 0.0, 0.0)) for pi in owned]) if owned else None
            cv = float(b_obj.get("softvolume_volume", 0.0))
            regs_arr[bi] = SoftVolumeRegion(bi + 1, 1, cv if cv > 0.0 else props.target_volume * ((weights[bi] if use_w else bone_bboxes[bi]) / total_w), props.locality, b_one, 1, p_arr, len(owned))
            keep.extend([b_one, p_arr])
        coup_arr = (SoftVolumeCoupling * len(couplings))(*[SoftVolumeCoupling(a, b) for a, b in couplings]) if couplings else None
        keep.extend([coup_arr, regs_arr]); reg_ptr, reg_cnt, coup_cnt = regs_arr, len(bone_objs), len(couplings)
    else:
        bones_arr = (SoftVolumeBone * 1)(SoftVolumeBone(1, bone_meshes[0]))
        pts_arr = (SoftVolumePoint * len(pt_objs))(*[SoftVolumePoint(100 + i, 1, SoftVolumeVec3(*o.matrix_world.translation), max(0.0, min(1.0, float(o.get("softvolume_tightness", 0.0)))), 0, SoftVolumeVec3(1.0, 0.0, 0.0)) for i, o in enumerate(pt_objs)]) if pt_objs else None
        single_reg = SoftVolumeRegion(1, 0, props.target_volume, props.locality, bones_arr, 1, pts_arr, len(pt_objs))
        keep.extend([bones_arr, pts_arr, single_reg]); reg_ptr, reg_cnt, coup_arr, coup_cnt = _C.pointer(single_reg), 1, None, 0

    ex_arr = (SoftVolumeMesh * len(mus_objs))() if mus_objs else None
    for i, obj in enumerate(mus_objs):
        va, fa, am = solved_mus[obj.name] if obj.name in solved_mus else read_blender_mesh(obj, deps)
        keep.extend([va, fa]); ex_arr[i] = am
    pose = SoftVolumePose(reg_ptr, reg_cnt, coup_arr, coup_cnt, ex_arr, len(mus_objs))
    cfg = api.defaults(); cfg.cell = props.cell_size; cfg.skin_cell = props.skin_cell_size; cfg.iterations = props.iterations; cfg.locality = props.locality
    fq = SOFTVOLUME_LIVE if live_override else int(props.flesh_quality)
    sq = SOFTVOLUME_VISUAL if (live_override and int(props.skin_quality) != SOFTVOLUME_NO_SKIN) else int(props.skin_quality)
    fr = SoftVolumeFrame()
    rc = api.solve(sol, _C.byref(pose), _C.byref(cfg), fq, sq, _C.byref(fr))
    if rc != SOFTVOLUME_OK: msg = api.error(sol); raise RuntimeError(f"softvolume solve failed ({rc}): {msg.decode('utf-8', 'ignore') if msg else 'unknown'}")

    alpha = max(0.0, min(0.92, float(getattr(props, "temporal_smooth", 0.0)))); do_sm = bool(live_override) and alpha > 1e-4
    bone_clouds = _sample_bone_clouds(bone_wverts)
    if not live_override: clear_anim_history()
    flesh_v = _smooth_frame_mesh("SoftVolume_Flesh", fr.flesh, bone_clouds, scene, alpha, do_sm)
    skin_v = _smooth_frame_mesh("SoftVolume_Skin", fr.skin, bone_clouds, scene, alpha, do_sm) if sq != SOFTVOLUME_NO_SKIN else None
    _anim_hist["bones"] = bone_clouds; _anim_hist["frame"] = int(scene.frame_current)
    flesh_obj = write_blender_mesh("SoftVolume_Flesh", fr.flesh, scene.collection, flesh_v)
    skin_obj = write_blender_mesh("SoftVolume_Skin", fr.skin, scene.collection, skin_v) if sq != SOFTVOLUME_NO_SKIN else None
    if props.auto_materials:
        apply_layer_material(flesh_obj, "SoftVolume_Mat_Flesh", _FLESH_RGBA)
        if skin_obj is not None: apply_layer_material(skin_obj, "SoftVolume_Mat_Skin", _SKIN_RGBA, wire=props.skin_wireframe)
    elif skin_obj is not None: skin_obj.show_wire = props.skin_wireframe
    props.last_status = f"vol={fr.volume:.4f}/{fr.target_volume:.4f} | {(time.perf_counter() - t0) * 1000.0:.1f}ms | fv={fr.flesh.mesh.vertex_count} sv={fr.skin.mesh.vertex_count}"
    return fr

#blender ui operators and live update hooks
try:
    import bpy
    from bpy.app.handlers import persistent
    from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty

    def _try_solve(scn, live=False):
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            try: solve_scene(scn, live_override=live)
            except Exception as exc: scn.softvolume_props.last_status = str(exc)

    def _on_tight_chg(self, context):
        val = max(0.0, min(1.0, float(self.softvolume_tightness)))
        if abs(float(self.get("softvolume_tightness", -1.0)) - val) > 1e-7: self["softvolume_tightness"] = val
        scn = context.scene if context is not None else None
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            clear_anim_history(); mn = self.get("softvolume_muscle", ""); _reset_muscle(mn) if mn else _reset_main(); _try_solve(scn, live=False)

    def _on_mvol_chg(self, context):
        val = max(1e-7, float(self.softvolume_muscle_volume))
        if abs(float(self.get("softvolume_muscle_volume", -1.0)) - val) > 1e-9: self["softvolume_muscle_volume"] = val
        mn = self.get("softvolume_muscle", ""); scn = context.scene if context is not None else None
        if scn is not None and mn:
            for o in scn.objects:
                if o.get("softvolume_muscle") == mn and o.get("softvolume_role") in ("muscle_anchor", "muscle_solved"): o["softvolume_muscle_volume"] = val
            _reset_muscle(mn)
        clear_anim_history(); _try_solve(scn, live=True)

    def _on_wire_chg(self, _ctx):
        obj = bpy.data.objects.get("SoftVolume_Skin")
        if obj is not None: obj.show_wire = bool(self.skin_wireframe)

    def _on_live_param(self, ctx): _try_solve(ctx.scene if ctx else None, live=(_solver is not None))
    def _on_live_tog(self, ctx):
        scn = ctx.scene if ctx else None
        if scn is not None and self.live_update and _solver is None and _layer_objects(scn, "bone"): _try_solve(scn, live=False)

    class SOFTVOLUME_Props(bpy.types.PropertyGroup):
        dll_path: StringProperty(name="softvolume.dll", subtype="FILE_PATH", default=default_dll_path())
        target_volume: FloatProperty(name="Target Volume", default=0.0027, min=0.0001, soft_max=5.0, precision=4, step=0.05, update=_on_live_param)
        cell_size: FloatProperty(name="Cell Size", default=0.02, min=0.005, soft_max=0.5, precision=3, step=0.2)
        skin_cell_size: FloatProperty(name="Skin Cell", default=0.05, min=0.005, soft_max=0.5, precision=3, step=0.2)
        locality: FloatProperty(name="Locality", default=0.0, min=0.0, soft_max=1.0)
        iterations: IntProperty(name="Iterations", default=24, min=1, max=128)
        flesh_quality: EnumProperty(name="Flesh", items=[("0", "Full", ""), ("2", "Adaptive", ""), ("1", "Preview", ""), ("3", "Live", "")], default="0")
        skin_quality: EnumProperty(name="Skin", items=[("0", "Checked", ""), ("1", "Visual", ""), ("2", "None", "")], default="0")
        new_point_tightness: FloatProperty(name="New Tightness", default=0.7, min=0.0, max=1.0)
        surround_count: IntProperty(name="Count", default=24, min=4, max=256)
        surround_offset: FloatProperty(name="Surface Offset", default=0.012, min=0.0, soft_max=0.25)
        auto_materials: BoolProperty(name="Translucent Layer Materials", default=True)
        skin_wireframe: BoolProperty(name="Skin Wireframe Overlay", default=True, update=_on_wire_chg)
        temporal_smooth: FloatProperty(name="Frame Smooth", default=0.50, min=0.0, max=0.92, precision=2)
        live_update: BoolProperty(name="Live Update", default=False, update=_on_live_tog)
        last_status: StringProperty(name="Status", default="idle")

    class SOFTVOLUME_OT_tag_role(bpy.types.Operator):
        bl_idname = "softvolume.tag_role"; bl_label = "Set SoftVolume Role"; bl_options = {"REGISTER", "UNDO"}; role: StringProperty(default="bone")
        def execute(self, context):
            objs = list(context.selected_objects) or ([context.active_object] if context.active_object else [])
            if not objs: self.report({"WARNING"}, "Select at least one object first"); return {"CANCELLED"}
            n = 0
            for o in objs:
                if self.role == "none":
                    for k in ("softvolume_role", "softvolume_tightness", "softvolume_coupled_to", "softvolume_auto", "softvolume_muscle", "softvolume_muscle_volume", "softvolume_end"): o.pop(k, None)
                    n += 1
                elif self.role in ("bone", "muscle") and o.type == "MESH":
                    o["softvolume_role"] = self.role
                    if context.scene.softvolume_props.auto_materials: apply_layer_material(o, "SoftVolume_Mat_Bone" if self.role == "bone" else "SoftVolume_Mat_Muscle", _BONE_RGBA if self.role == "bone" else _MUSCLE_RGBA)
                    n += 1
            _reset_main(); context.scene.softvolume_props.last_status = f"tagged {n} object(s) as {self.role}"; return {"FINISHED"}

    class SOFTVOLUME_OT_add_point(bpy.types.Operator):
        bl_idname = "softvolume.add_point"; bl_label = "Add Point at Cursor"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; p = scn.softvolume_props; act = context.active_object
            if act is not None and act.get("softvolume_muscle"): return bpy.ops.softvolume.add_muscle_point()
            cur = scn.cursor.location.copy(); owner = act if (act is not None and act.get("softvolume_role") == "bone") else nearest_bone_object(scn, cur)
            idx = sum(1 for o in scn.objects if o.get("softvolume_role") == "point") + 1
            emp = _spawn_empty(f"SV_Point_{idx:02d}", get_points_collection(scn), cur, "SPHERE", 0.022, "point", softvolume_tightness=float(p.new_point_tightness))
            if owner is not None: parent_keep_world(emp, owner)
            _select_only(context, emp); _reset_main(); p.last_status = f"added {emp.name} (tightness={p.new_point_tightness:.2f})"; return {"FINISHED"}

    class SOFTVOLUME_OT_add_muscle(bpy.types.Operator):
        bl_idname = "softvolume.add_muscle"; bl_label = "Create Muscle (2 Bones/Pts)"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; p = scn.softvolume_props; deps = context.evaluated_depsgraph_get()
            pbones = list(getattr(context, "selected_pose_bones", None) or []); sel = list(context.selected_objects); act = context.active_object
            if context.mode == "POSE" and len(pbones) >= 2 and act is not None and act.type == "ARMATURE":
                ends = [(act, pbones[0].name, act.matrix_world @ (pbones[0].head * 0.55 + pbones[0].tail * 0.45)), (act, pbones[1].name, act.matrix_world @ (pbones[1].head * 0.45 + pbones[1].tail * 0.55))]
            else:
                pts_sel = [o for o in sel if o.type == "EMPTY" or o.get("softvolume_role") in ("point", "muscle_anchor")]
                mesh_sel = [o for o in sel if o.type == "MESH"]
                if len(pts_sel) >= 2: ends = [(po.parent or nearest_bone_object(scn, po.matrix_world.translation), po.parent_bone if (po.parent is not None and po.parent_type == "BONE") else "", po.matrix_world.translation.copy()) for po in pts_sel[:2]]
                elif len(mesh_sel) >= 2:
                    b0, b1 = mesh_sel[0], mesh_sel[1]
                    for bo in (b0, b1):
                        if not bo.get("softvolume_role"):
                            bo["softvolume_role"] = "bone"
                            if p.auto_materials: apply_layer_material(bo, "SoftVolume_Mat_Bone", _BONE_RGBA)
                    c0, c1 = world_bound_center(b0), world_bound_center(b1)
                    ends = [(b0, "", _muscle_anchor_default_pos(b0, c1, deps)), (b1, "", _muscle_anchor_default_pos(b1, c0, deps))]
                else: self.report({"WARNING"}, "Select 2 Bone meshes, 2 PoseBones, or 2 Points to connect with a Muscle"); return {"CANCELLED"}
            existing = set(_all_muscle_names(scn)); idx = 1
            while f"M{idx:02d}" in existing: idx += 1
            m_name = f"M{idx:02d}"; mcol = get_muscles_collection(scn); (t0, bn0, p0), (t1, bn1, p1) = ends
            span = max(1e-4, (p1 - p0).length); r_def = max(0.004, 0.095 * span); vol = 0.65 * math.pi * r_def * r_def * span
            anc0 = _spawn_empty(f"SV_MAnc_{m_name}_Origin", mcol, p0, "CONE", 0.012, "muscle_anchor", softvolume_muscle=m_name, softvolume_end="origin", softvolume_muscle_volume=float(vol))
            anc1 = _spawn_empty(f"SV_MAnc_{m_name}_Insertion", mcol, p1, "CONE", 0.012, "muscle_anchor", softvolume_muscle=m_name, softvolume_end="insertion", softvolume_muscle_volume=float(vol))
            if (p1 - p0).length > 1e-6: anc0.rotation_euler = (p1 - p0).to_track_quat("Z", "Y").to_euler()
            attach_object_to_target(anc0, t0, bn0); attach_object_to_target(anc1, t1, bn1); _ensure_muscle_frame(scn, m_name, anc0, anc1); _try_solve(scn, live=False)
            if context.mode == "POSE": bpy.ops.object.mode_set(mode="OBJECT")
            _select_only(context, anc0); p.last_status = f"created muscle {m_name} ({vol*1e6:.1f} cm3)"; return {"FINISHED"}

    class SOFTVOLUME_OT_add_muscle_point(bpy.types.Operator):
        bl_idname = "softvolume.add_muscle_point"; bl_label = "Add Muscle Shaping Point"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; p = scn.softvolume_props; act = context.active_object; m_name = act.get("softvolume_muscle", "") if act else ""
            if not m_name: self.report({"WARNING"}, "Select a Muscle mesh, anchor, or point first"); return {"CANCELLED"}
            origin, insertion, frame, pts, _m = _find_muscle_group(scn, m_name)
            if origin is None or insertion is None: return {"CANCELLED"}
            frame = frame or _ensure_muscle_frame(scn, m_name, origin, insertion)
            emp = _spawn_empty(f"SV_MPt_{m_name}_{len(pts)+1:02d}", get_muscles_collection(scn), scn.cursor.location.copy(), "SPHERE", 0.015, "muscle_point", softvolume_muscle=m_name, softvolume_tightness=float(p.new_point_tightness))
            parent_keep_world(emp, frame); _reset_muscle(m_name); _select_only(context, emp); _try_solve(scn, live=False); p.last_status = f"added {emp.name} on muscle {m_name}"; return {"FINISHED"}

    class SOFTVOLUME_OT_surround_muscle(bpy.types.Operator):
        bl_idname = "softvolume.surround_muscle"; bl_label = "Surround Muscle Belly (4 Pts)"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            import mathutils
            scn = context.scene; p = scn.softvolume_props; act = context.active_object; m_name = act.get("softvolume_muscle", "") if act else ""
            if not m_name: self.report({"WARNING"}, "Select a Muscle object first"); return {"CANCELLED"}
            origin, insertion, frame, pts, m_mesh = _find_muscle_group(scn, m_name)
            if origin is None or insertion is None: return {"CANCELLED"}
            frame = frame or _ensure_muscle_frame(scn, m_name, origin, insertion); deps = context.evaluated_depsgraph_get()
            L = max(1e-4, (eval_world_pos(insertion, deps) - eval_world_pos(origin, deps)).length)
            vol = float((m_mesh or origin).get("softvolume_muscle_volume", 0.0))
            rad = max(0.004, 1.15 * (math.sqrt(max(1e-9, vol / (math.pi * L))) if vol > 0.0 else 0.08 * L))
            mw_f = frame.evaluated_get(deps).matrix_world; mcol = get_muscles_collection(scn)
            for k in range(4):
                ang = 0.5 * math.pi * k
                emp = _spawn_empty(f"SV_MPt_{m_name}_{len(pts)+k+1:02d}", mcol, mw_f @ mathutils.Vector((rad * math.cos(ang), rad * math.sin(ang), 0.0)), "SPHERE", 0.014, "muscle_point", softvolume_muscle=m_name, softvolume_tightness=0.0)
                parent_keep_world(emp, frame)
            _reset_muscle(m_name); _try_solve(scn, live=False); p.last_status = f"added 4 belly shaping points on {m_name}"; return {"FINISHED"}

    class SOFTVOLUME_OT_snap_anchor(bpy.types.Operator):
        bl_idname = "softvolume.snap_anchor"; bl_label = "Snap Anchor/Point to Cursor"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; act = context.active_object
            if act is None or act.get("softvolume_role") not in _PT_ROLES: self.report({"WARNING"}, "Select a Muscle Anchor, Muscle Point, or Flesh Point first"); return {"CANCELLED"}
            bpy.context.view_layer.update(); deps = bpy.context.evaluated_depsgraph_get()
            mw = act.evaluated_get(deps).matrix_world.copy(); mw.translation = scn.cursor.location.copy()
            if act.parent is not None: act.matrix_basis = (_bone_parent_matrix(act.parent, act.parent_bone if act.parent_type == "BONE" else "", deps) @ act.matrix_parent_inverse).inverted_safe() @ mw
            else: act.matrix_world = mw
            bpy.context.view_layer.update(); mn = act.get("softvolume_muscle", "")
            if mn: _reset_muscle(mn)
            _try_solve(scn, live=False); return {"FINISHED"}

    class SOFTVOLUME_OT_delete_muscle(bpy.types.Operator):
        bl_idname = "softvolume.delete_muscle"; bl_label = "Delete Selected Muscle"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; act = context.active_object; m_name = act.get("softvolume_muscle", "") if act else ""
            if not m_name: return {"CANCELLED"}
            msol = _muscle_solvers.pop(m_name, None)
            if msol and _api is not None: _api.destroy(msol)
            _muscle_meta.pop(m_name, None)
            for o in [o for o in scn.objects if o.get("softvolume_muscle") == m_name]: bpy.data.objects.remove(o, do_unlink=True)
            _reset_main(); scn.softvolume_props.last_status = f"deleted muscle {m_name}"; return {"FINISHED"}

    class SOFTVOLUME_OT_auto_surround(bpy.types.Operator):
        bl_idname = "softvolume.auto_surround"; bl_label = "Auto Surround Bone (0 Tightness)"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; p = scn.softvolume_props
            bones = [o for o in context.selected_objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
            if not bones and context.active_object is not None and context.active_object.type == "MESH": context.active_object["softvolume_role"] = "bone"; bones = [context.active_object]
            bones = bones or _layer_objects(scn, "bone")
            if not bones: self.report({"ERROR"}, "Select a Bone mesh first"); return {"CANCELLED"}
            deps = context.evaluated_depsgraph_get(); col = get_points_collection(scn); per_b = max(4, p.surround_count // len(bones))
            base = sum(1 for o in scn.objects if o.get("softvolume_role") == "point") + 1; added = 0
            for b_obj in bones:
                for wp in sample_bone_surface_points(b_obj, deps, per_b, p.surround_offset):
                    emp = _spawn_empty(f"SV_AutoPt_{base + added:02d}", col, wp, "SPHERE", 0.016, "point", softvolume_tightness=0.0, softvolume_auto=1)
                    parent_keep_world(emp, b_obj); added += 1
            _reset_main(); p.last_status = f"spawned {added} zero tightness points around {len(bones)} bone(s)"; return {"FINISHED"}

    class SOFTVOLUME_OT_clear_zero(bpy.types.Operator):
        bl_idname = "softvolume.clear_zero_points"; bl_label = "Clear Unused 0 Tightness Points"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene; kill = [o for o in scn.objects if o.get("softvolume_role") == "point" and float(o.get("softvolume_tightness", 0.0)) <= 1e-6 and not o.get("softvolume_coupled_to", "")]
            for o in kill: bpy.data.objects.remove(o, do_unlink=True)
            _reset_main(); scn.softvolume_props.last_status = f"removed {len(kill)} zero tightness point(s)"; return {"FINISHED"}

    class SOFTVOLUME_OT_couple_points(bpy.types.Operator):
        bl_idname = "softvolume.couple_points"; bl_label = "Couple 2 Selected Points"; bl_options = {"REGISTER", "UNDO"}; clear: BoolProperty(default=False)
        def execute(self, context):
            pts = [o for o in context.selected_objects if o.get("softvolume_role") == "point"]
            if self.clear:
                for o in pts:
                    pr = o.get("softvolume_coupled_to", "")
                    if pr and pr in bpy.data.objects: bpy.data.objects[pr].pop("softvolume_coupled_to", None)
                    o.pop("softvolume_coupled_to", None)
                _reset_main(); context.scene.softvolume_props.last_status = "uncoupled selected point(s)"; return {"FINISHED"}
            if len(pts) != 2: self.report({"WARNING"}, "Select exactly 2 Flesh Points (one on each bone) to couple"); return {"CANCELLED"}
            pts[0]["softvolume_coupled_to"] = pts[1].name; pts[1]["softvolume_coupled_to"] = pts[0].name
            _reset_main(); context.scene.softvolume_props.last_status = f"coupled {pts[0].name} <-> {pts[1].name}"; return {"FINISHED"}

    class SOFTVOLUME_OT_set_tightness(bpy.types.Operator):
        bl_idname = "softvolume.set_tightness"; bl_label = "Set Selected Tightness"; bl_options = {"REGISTER", "UNDO"}; value: FloatProperty(default=0.0, min=0.0, max=1.0)
        def execute(self, context):
            pts = [o for o in context.selected_objects if o.get("softvolume_role") in ("point", "muscle_point")]
            if not pts and context.active_object is not None and context.active_object.get("softvolume_role") in ("point", "muscle_point"): pts = [context.active_object]
            if not pts: self.report({"WARNING"}, "Select one or more Points first"); return {"CANCELLED"}
            for o in pts: o["softvolume_tightness"] = float(self.value); o.softvolume_tightness = float(self.value)
            context.scene.softvolume_props.last_status = f"set tightness={self.value:.2f} on {len(pts)} point(s)"; return {"FINISHED"}

    class SOFTVOLUME_OT_attach_to_bone(bpy.types.Operator):
        bl_idname = "softvolume.attach_to_bone"; bl_label = "Attach Point/End to Active Bone"; bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            act = context.active_object
            if act is None or act.get("softvolume_role") != "bone": self.report({"WARNING"}, "Make the target Bone the active object (Shift select last)"); return {"CANCELLED"}
            pts = [o for o in context.selected_objects if o.get("softvolume_role") in _PT_ROLES]
            if not pts: self.report({"WARNING"}, "Select one or more Points or Muscle Ends to reattach"); return {"CANCELLED"}
            for p_obj in pts: attach_object_to_target(p_obj, act)
            _reset_main(); context.scene.softvolume_props.last_status = f"attached {len(pts)} point(s) to {act.name}"; return {"FINISHED"}

    class SOFTVOLUME_OT_toggle_layer(bpy.types.Operator):
        bl_idname = "softvolume.toggle_layer"; bl_label = "Toggle SoftVolume Layer"; layer: StringProperty(default="skin")
        def execute(self, context):
            objs = _layer_objects(context.scene, self.layer)
            if not objs: return {"CANCELLED"}
            show = any(o.hide_get() for o in objs)
            for o in objs: o.hide_set(not show); o.hide_render = not show
            return {"FINISHED"}

    class SOFTVOLUME_OT_solve(bpy.types.Operator):
        bl_idname = "softvolume.solve_once"; bl_label = "Solve Flesh & Skin"
        def execute(self, context):
            try: solve_scene(context.scene, live_override=False); return {"FINISHED"}
            except Exception as exc: self.report({"ERROR"}, str(exc)); return {"CANCELLED"}

    class SOFTVOLUME_OT_reset(bpy.types.Operator):
        bl_idname = "softvolume.reset_solver"; bl_label = "Reset Solver"
        def execute(self, context):
            clear_anim_history(); _reset_main()
            if _api is not None:
                for msol in _muscle_solvers.values():
                    if msol: _api.reset(msol)
            _muscle_meta.clear(); context.scene.softvolume_props.last_status = "reset"; return {"FINISHED"}

    class SOFTVOLUME_PT_panel(bpy.types.Panel):
        bl_label = "SoftVolume Flesh & Skin"; bl_idname = "SOFTVOLUME_PT_panel"; bl_space_type = "VIEW_3D"; bl_region_type = "UI"; bl_category = "SoftVolume"
        def draw(self, context):
            scn = context.scene; p = scn.softvolume_props; layout = self.layout; act = context.active_object
            role = act.get("softvolume_role", "none") if act is not None else "none"
            box = layout.box(); box.label(text=f"Selected: {act.name if act else 'None'} ({role})", icon="OBJECT_DATA")
            row = box.row(align=True)
            for r_id, lbl, ico in (("bone", "Set Bone", "BONE_DATA"), ("muscle", "Set Muscle", "META_ELLIPSOID"), ("none", "Clear", "X")): row.operator("softvolume.tag_role", text=lbl, icon=ico).role = r_id
            if act is not None and role in ("point", "muscle_point"):
                box.prop(act, "softvolume_tightness", text="Point Tightness", slider=True); trow = box.row(align=True)
                for tv in (0.0, 0.35, 0.7, 1.0): trow.operator("softvolume.set_tightness", text=f"{tv:g}").value = tv
                if act.parent is not None: box.label(text=f"Attached Bone: {act.parent.name + ' [' + act.parent_bone + ']' if act.parent_type == 'BONE' else act.parent.name}", icon="CONSTRAINT_BONE")
                if act.get("softvolume_coupled_to", ""): box.label(text=f"Coupled To: {act['softvolume_coupled_to']}", icon="LINKED")

            mbox = layout.box(); mbox.label(text="Deformable Muscles", icon="META_ELLIPSOID"); mbox.operator("softvolume.add_muscle", icon="ADD")
            act_m = act.get("softvolume_muscle", "") if act is not None else ""
            if act_m:
                _mo, _mi, _mf, m_pts, mm = _find_muscle_group(scn, act_m); vh = mm if mm is not None else (_mo if _mo is not None else act)
                mbox.label(text=f"Active Muscle: {act_m} ({len(m_pts)} pts)")
                if vh is not None and "softvolume_muscle_volume" in vh: mbox.prop(vh, "softvolume_muscle_volume", text="Volume (m3)")
                mrow = mbox.row(align=True); mrow.operator("softvolume.add_muscle_point", text="Add Shape Pt", icon="ADD"); mrow.operator("softvolume.surround_muscle", text="Surround (4)", icon="SHADING_WIRE")
                arow = mbox.row(align=True); arow.operator("softvolume.snap_anchor", text="Snap to Cursor", icon="PIVOT_CURSOR"); arow.operator("softvolume.delete_muscle", text="Delete", icon="TRASH")
            all_mus = _all_muscle_names(scn)
            if all_mus:
                lbox = mbox.box(); lbox.label(text=f"All Muscles ({len(all_mus)})"); lcol = lbox.column(align=True)
                for mn in all_mus:
                    _mo, _mi, _mf, _mpts, mm = _find_muscle_group(scn, mn); vh = mm if mm is not None else _mo
                    if vh is not None and "softvolume_muscle_volume" in vh: lcol.prop(vh, "softvolume_muscle_volume", text=mn)

            pbox = layout.box(); pbox.label(text="Flesh Points", icon="EMPTY_SINGLE_ARROW")
            row = pbox.row(align=True); row.operator("softvolume.add_point", text="Add Point at Cursor", icon="ADD"); row.prop(p, "new_point_tightness", text="Tight", slider=True)
            srow = pbox.row(align=True); srow.prop(p, "surround_count"); srow.prop(p, "surround_offset", text="Offset")
            pbox.operator("softvolume.auto_surround", icon="SHADING_WIRE")
            crow = pbox.row(align=True); crow.operator("softvolume.couple_points", text="Couple 2 Points", icon="LINKED").clear = False; crow.operator("softvolume.couple_points", text="Uncouple", icon="UNLINKED").clear = True
            pbox.operator("softvolume.attach_to_bone", icon="CONSTRAINT_BONE"); pbox.operator("softvolume.clear_zero_points", icon="TRASH")

            sbox = layout.box(); sbox.label(text="Solver & Layers", icon="MOD_PHYSICS"); col = sbox.column(align=True); col.prop(p, "dll_path"); col.separator()
            for pn in ("target_volume", "cell_size", "skin_cell_size", "locality", "iterations", "flesh_quality", "skin_quality", "auto_materials", "skin_wireframe"): col.prop(p, pn)
            col.prop(p, "temporal_smooth", slider=True); col.prop(p, "live_update"); lrow = sbox.row(align=True)
            for lid, lbl in (("bone", "Bone"), ("muscle", "Muscle"), ("flesh", "Flesh"), ("skin", "Skin"), ("point", "Pts")):
                lrow.operator("softvolume.toggle_layer", text=lbl, icon="HIDE_OFF" if any(not o.hide_get() for o in _layer_objects(scn, lid)) else "HIDE_ON").layer = lid
            col.separator(); col.operator("softvolume.solve_once", icon="PLAY"); col.operator("softvolume.reset_solver", icon="FILE_REFRESH"); sbox.label(text=p.last_status)

    _CLASSES = [SOFTVOLUME_Props, SOFTVOLUME_OT_tag_role, SOFTVOLUME_OT_add_point, SOFTVOLUME_OT_add_muscle, SOFTVOLUME_OT_add_muscle_point, SOFTVOLUME_OT_surround_muscle, SOFTVOLUME_OT_snap_anchor, SOFTVOLUME_OT_delete_muscle, SOFTVOLUME_OT_auto_surround, SOFTVOLUME_OT_clear_zero, SOFTVOLUME_OT_couple_points, SOFTVOLUME_OT_attach_to_bone, SOFTVOLUME_OT_set_tightness, SOFTVOLUME_OT_toggle_layer, SOFTVOLUME_OT_solve, SOFTVOLUME_OT_reset, SOFTVOLUME_PT_panel]
    _busy = False

    def _run_live(scene, depsgraph):
        global _busy
        _busy = True
        try: solve_scene(scene, live_override=(_solver is not None), depsgraph=depsgraph)
        except Exception as exc: scene.softvolume_props.last_status = str(exc)
        finally: _busy = False

    @persistent
    def on_frame_change(scene, depsgraph=None):
        if not _busy and hasattr(scene, "softvolume_props") and scene.softvolume_props.live_update: _run_live(scene, depsgraph)

    @persistent
    def on_live_tick(scene, depsgraph=None):
        if _busy or not hasattr(scene, "softvolume_props") or not scene.softvolume_props.live_update: return
        #skip updates from our own mesh writes so we dont loop forever
        if depsgraph is not None and not any((isinstance(u.id, bpy.types.Object) and (u.id.get("softvolume_role") in ("bone", "point", "muscle", "muscle_anchor", "muscle_point") or u.id.type == "ARMATURE")) or isinstance(u.id, bpy.types.Armature) for u in depsgraph.updates): return
        _run_live(scene, depsgraph)

    def _warmup_on_open():
        scn = bpy.context.scene
        if scn is not None and _layer_objects(scn, "bone"): _try_solve(scn, live=False)
        return None

    @persistent
    def on_load_post(_dummy):
        destroy_solver(); scn = bpy.context.scene
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update: bpy.app.timers.register(_warmup_on_open, first_interval=0.05)

    def register():
        for cls in _CLASSES: bpy.utils.register_class(cls)
        bpy.types.Scene.softvolume_props = bpy.props.PointerProperty(type=SOFTVOLUME_Props)
        bpy.types.Object.softvolume_tightness = FloatProperty(name="Point Tightness", default=0.0, min=0.0, max=1.0, update=_on_tight_chg)
        bpy.types.Object.softvolume_muscle_volume = FloatProperty(name="Muscle Volume", default=0.0001, min=1e-7, soft_max=0.05, precision=5, step=0.01, update=_on_mvol_chg)
        bpy.app.handlers.frame_change_post.append(on_frame_change); bpy.app.handlers.depsgraph_update_post.append(on_live_tick); bpy.app.handlers.load_post.append(on_load_post)

    def unregister():
        for hl, fn in ((bpy.app.handlers.load_post, on_load_post), (bpy.app.handlers.frame_change_post, on_frame_change), (bpy.app.handlers.depsgraph_update_post, on_live_tick)):
            if fn in hl: hl.remove(fn)
        destroy_solver()
        for prop in ("softvolume_muscle_volume", "softvolume_tightness"):
            if hasattr(bpy.types.Object, prop): delattr(bpy.types.Object, prop)
        del bpy.types.Scene.softvolume_props
        for cls in reversed(_CLASSES): bpy.utils.unregister_class(cls)
except ImportError: pass
