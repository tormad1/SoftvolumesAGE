bl_info = {"name": "SoftVolume Flesh & Skin", "author": "SoftVolume", "version": (0, 1, 0), "blender": (3, 6, 0), "location": "View3D > Sidebar > SoftVolume", "description": "Simple Blender bridge to softvolume.dll C ABI 1", "category": "Mesh"}

import ctypes
import os
import time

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
_loaded_path = ""
_anim_hist = {"frame": None, "bones": None, "meshes": {}}


def clear_anim_history():
    _anim_hist["frame"] = None
    _anim_hist["bones"] = None
    _anim_hist["meshes"].clear()


def default_dll_path():
    env_p = os.environ.get("SOFTVOLUME_DLL_PATH", "")
    if env_p and os.path.exists(env_p):
        return env_p
    here = os.path.dirname(os.path.abspath(__file__))
    local_p = os.path.join(here, "softvolume.dll")
    if os.path.exists(local_p):
        return local_p
    repo_p = os.path.normpath(os.path.join(here, "..", "..", "build", "x64-release", "softvolume.dll"))
    return repo_p


def resolve_dll_path(path):
    p = path.strip() if path else ""
    if not p:
        p = default_dll_path()
    try:
        import bpy
        p = bpy.path.abspath(p)
    except ImportError:
        pass
    p = os.path.abspath(p)
    if not os.path.exists(p):
        fb = os.path.abspath(default_dll_path())
        if os.path.exists(fb):
            return fb
        raise RuntimeError(f"softvolume.dll not found at: {p}")
    return p


def load_api(path):
    global _dll, _api, _loaded_path
    full_p = resolve_dll_path(path)
    if _api is not None and _loaded_path == full_p:
        return _api
    destroy_solver()
    _dll = ctypes.CDLL(full_p)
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
    _loaded_path = full_p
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
    clear_anim_history()


#convert an evaluated blender mesh object in world space into ctypes SoftVolumeVec3 and SoftVolumeFace arrays
def read_blender_mesh(obj, depsgraph):
    va, fa, am, _, _ = _read_blender_mesh_bounds(obj, depsgraph)
    return va, fa, am


def _read_blender_mesh_bounds(obj, depsgraph):
    ev = obj.evaluated_get(depsgraph)
    me = ev.to_mesh()
    mw = ev.matrix_world
    try:
        me.calc_loop_triangles()
        nv = len(me.vertices)
        nf = len(me.loop_triangles)
        v_arr = (SoftVolumeVec3 * nv)()
        f_arr = (SoftVolumeFace * nf)()
        sx = sy = sz = 0.0
        lo = [1e30, 1e30, 1e30]
        hi = [-1e30, -1e30, -1e30]
        #fixed missing matrix_world transform so moving bones in blender updates SoftVolume
        for i, v in enumerate(me.vertices):
            w = mw @ v.co
            v_arr[i] = SoftVolumeVec3(w.x, w.y, w.z)
            sx += w.x; sy += w.y; sz += w.z
            if w.x < lo[0]: lo[0] = w.x
            if w.y < lo[1]: lo[1] = w.y
            if w.z < lo[2]: lo[2] = w.z
            if w.x > hi[0]: hi[0] = w.x
            if w.y > hi[1]: hi[1] = w.y
            if w.z > hi[2]: hi[2] = w.z
        for i, tri in enumerate(me.loop_triangles):
            f_arr[i] = SoftVolumeFace(tri.vertices[0], tri.vertices[1], tri.vertices[2])
        if nv > 0:
            import mathutils
            ctr = mathutils.Vector((sx / nv, sy / nv, sz / nv))
            vol = max((hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]), 1e-5)
        else:
            import mathutils
            ctr = mw.translation.copy()
            vol = 1e-5
        return v_arr, f_arr, SoftVolumeMesh(v_arr, f_arr, nv, nf), ctr, vol
    finally:
        ev.to_mesh_clear()


def _kabsch_rigid(prev_pts, cur_pts):
    import numpy as np
    if len(prev_pts) < 3 or len(prev_pts) != len(cur_pts):
        pc = prev_pts.mean(axis=0) if len(prev_pts) else np.zeros(3)
        qc = cur_pts.mean(axis=0) if len(cur_pts) else np.zeros(3)
        return pc, np.eye(3), qc
    pc = prev_pts.mean(axis=0)
    qc = cur_pts.mean(axis=0)
    p = prev_pts - pc
    q = cur_pts - qc
    u, _, vt = np.linalg.svd(p.T @ q)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0.0:
        vt[-1, :] *= -1.0
        r = vt.T @ u.T
    return pc, r, qc


def _sample_bone_clouds(bone_world_verts):
    import numpy as np
    clouds = []
    for va, nverts in bone_world_verts:
        if nverts <= 0:
            clouds.append(np.zeros((0, 3), dtype=np.float64))
            continue
        arr = np.ctypeslib.as_array(va, shape=(nverts,)).view(np.float64).reshape(nverts, 3)
        step = max(1, nverts // 48)
        clouds.append(arr[::step].copy())
    return clouds


def _assign_vertex_bones(verts, bone_clouds):
    import numpy as np
    nv = len(verts)
    if nv == 0 or not bone_clouds:
        return np.zeros(nv, dtype=np.int32)
    sample_pts = []
    sample_bi = []
    for bi, pts in enumerate(bone_clouds):
        if len(pts) == 0:
            continue
        sample_pts.append(pts)
        sample_bi.append(np.full(len(pts), bi, dtype=np.int32))
    if not sample_pts:
        return np.zeros(nv, dtype=np.int32)
    bpts = np.vstack(sample_pts)
    bidx = np.concatenate(sample_bi)
    owner = np.zeros(nv, dtype=np.int32)
    #chunked distance query keeps temporary memory tiny even on fine meshes
    for s in range(0, nv, 1024):
        e = min(nv, s + 1024)
        diff = verts[s:e, None, :] - bpts[None, :, :]
        d2 = np.einsum("nki,nki->nk", diff, diff)
        owner[s:e] = bidx[np.argmin(d2, axis=1)]
    return owner


def _smooth_frame_mesh(name, surf, bone_clouds, scene, alpha, apply_smooth):
    import numpy as np
    nv = surf.mesh.vertex_count
    nf = surf.mesh.face_count
    if nv == 0 or nf == 0:
        return None
    cur_v = np.ctypeslib.as_array(surf.mesh.vertices, shape=(nv,)).view(np.float64).reshape(nv, 3).copy()
    cur_frame = int(scene.frame_current)
    prev_bones = _anim_hist["bones"]
    prev_frame = _anim_hist["frame"]
    frame_ok = (prev_frame is None) or (abs(cur_frame - prev_frame) <= 4)
    if not apply_smooth or not frame_ok or prev_bones is None or len(prev_bones) != len(bone_clouds):
        _anim_hist["meshes"][name] = {"verts": cur_v, "owner": _assign_vertex_bones(cur_v, bone_clouds)}
        return cur_v

    entry = _anim_hist["meshes"].get(name)
    if entry is None or len(entry["verts"]) != nv:
        _anim_hist["meshes"][name] = {"verts": cur_v, "owner": _assign_vertex_bones(cur_v, bone_clouds)}
        return cur_v

    #predict each previous vertex forward using its nearest bone's exact rigid Kabsch delta (zero limb lag)
    nb = len(bone_clouds)
    pc_all = np.zeros((nb, 3), dtype=np.float64)
    qc_all = np.zeros((nb, 3), dtype=np.float64)
    r_all = np.repeat(np.eye(3, dtype=np.float64)[None, :, :], nb, axis=0)
    for bi in range(nb):
        pc, r, qc = _kabsch_rigid(prev_bones[bi], bone_clouds[bi])
        pc_all[bi] = pc
        r_all[bi] = r
        qc_all[bi] = qc

    owner = entry["owner"]
    pred_v = np.einsum("nij,nj->ni", r_all[owner], entry["verts"] - pc_all[owner]) + qc_all[owner]
    out_v = (1.0 - alpha) * cur_v + alpha * pred_v
    entry["verts"] = out_v
    return out_v


#create or update a blender mesh object from a SoftVolumeSurface output buffer
def write_blender_mesh(name, surf, collection, override_verts=None):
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
        if override_verts is not None:
            me.vertices.foreach_set("co", override_verts.ravel().tolist())
        else:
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

    if override_verts is not None:
        verts = override_verts.tolist()
    else:
        verts = [(surf.mesh.vertices[i].x, surf.mesh.vertices[i].y, surf.mesh.vertices[i].z) for i in range(nv)]
    faces = [(surf.mesh.faces[i].a, surf.mesh.faces[i].b, surf.mesh.faces[i].c) for i in range(nf)]
    me.clear_geometry()
    me.from_pydata(verts, [], faces)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    return obj


#ensure a clean viewport and EEVEE translucent material exists and is assigned to obj
def apply_layer_material(obj, mat_name, rgba, wire=False):
    import bpy
    if obj is None or obj.type != "MESH":
        return
    obj.color = rgba
    obj.show_wire = bool(wire)
    mat = bpy.data.materials.get(mat_name)
    if mat is None:
        mat = bpy.data.materials.new(name=mat_name)
        mat.use_nodes = True
    mat.diffuse_color = rgba
    if rgba[3] < 0.999:
        if hasattr(mat, "surface_render_method"):
            mat.surface_render_method = "BLENDED"
        elif hasattr(mat, "blend_method"):
            mat.blend_method = "BLEND"
    if mat.use_nodes and mat.node_tree is not None:
        bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is not None:
            if "Base Color" in bsdf.inputs:
                bsdf.inputs["Base Color"].default_value = (rgba[0], rgba[1], rgba[2], 1.0)
            if "Roughness" in bsdf.inputs:
                bsdf.inputs["Roughness"].default_value = 0.42
            if "Alpha" in bsdf.inputs:
                bsdf.inputs["Alpha"].default_value = rgba[3]
    if len(obj.data.materials) == 0:
        obj.data.materials.append(mat)
    else:
        obj.data.materials[0] = mat


def get_points_collection(scene):
    import bpy
    col = bpy.data.collections.get("SoftVolume_Points")
    if col is None:
        col = bpy.data.collections.new("SoftVolume_Points")
        scene.collection.children.link(col)
    elif col.name not in scene.collection.children:
        scene.collection.children.link(col)
    return col


def world_bound_center(obj):
    import mathutils
    if hasattr(obj, "bound_box") and len(obj.bound_box) == 8:
        c = sum((obj.matrix_world @ mathutils.Vector(pt) for pt in obj.bound_box), mathutils.Vector()) * 0.125
        return c
    return obj.matrix_world.translation.copy()


def nearest_bone_object(scene, world_pos):
    bones = [o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
    if not bones:
        return None
    return min(bones, key=lambda b: (world_bound_center(b) - world_pos).length_squared)


def parent_keep_world(child_obj, parent_obj):
    import bpy
    if parent_obj is None:
        return
    #flush depsgraph so freshly set location/rotation becomes matrix_world before parenting
    bpy.context.view_layer.update()
    mw = child_obj.matrix_world.copy()
    child_obj.parent_type = "OBJECT"
    child_obj.parent = parent_obj
    child_obj.matrix_parent_inverse = parent_obj.matrix_world.inverted()
    child_obj.matrix_world = mw
    bpy.context.view_layer.update()


#farthest point sampling across evaluated bone triangles so auto surround works on any arbitrary mesh
#https://en.wikipedia.org/wiki/Farthest-first_traversal
def sample_bone_surface_points(bone_obj, depsgraph, count, offset):
    ev = bone_obj.evaluated_get(depsgraph)
    me = ev.to_mesh()
    mw = ev.matrix_world
    nmat = mw.to_3x3().inverted_safe().transposed()
    try:
        me.calc_loop_triangles()
        candidates = []
        for v in me.vertices:
            wp = mw @ v.co
            wn = (nmat @ v.normal).normalized()
            candidates.append((wp, wn))
        for tri in me.loop_triangles:
            v0 = mw @ me.vertices[tri.vertices[0]].co
            v1 = mw @ me.vertices[tri.vertices[1]].co
            v2 = mw @ me.vertices[tri.vertices[2]].co
            fn = (v1 - v0).cross(v2 - v0)
            if fn.length <= 1e-12:
                continue
            fn.normalize()
            for w0, w1, w2 in ((0.3333, 0.3333, 0.3334), (0.6, 0.2, 0.2), (0.2, 0.6, 0.2), (0.2, 0.2, 0.6), (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5)):
                candidates.append((w0 * v0 + w1 * v1 + w2 * v2, fn))
        if not candidates or count <= 0:
            return []
        chosen = [candidates[0]]
        min_d2 = [(c[0] - chosen[0][0]).length_squared for c in candidates]
        target = min(count, len(candidates))
        while len(chosen) < target:
            best_i = max(range(len(candidates)), key=lambda idx: min_d2[idx])
            pick = candidates[best_i]
            chosen.append(pick)
            for idx, cand in enumerate(candidates):
                d2 = (cand[0] - pick[0]).length_squared
                if d2 < min_d2[idx]:
                    min_d2[idx] = d2
        return [wp + offset * wn for wp, wn in chosen]
    finally:
        ev.to_mesh_clear()


#gather tagged scene objects (softvolume_role = bone, point, muscle) and run softvolume.dll
def solve_scene(scene, live_override=False, depsgraph=None):
    import bpy
    t0 = time.perf_counter()
    props = scene.softvolume_props
    api, sol = ensure_solver(props.dll_path)
    deps = depsgraph if depsgraph is not None else bpy.context.evaluated_depsgraph_get()

    bone_objs = sorted([o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"], key=lambda o: o.name)
    pt_objs = sorted([o for o in scene.objects if o.get("softvolume_role") == "point"], key=lambda o: o.name)
    mus_objs = sorted([o for o in scene.objects if o.type == "MESH" and o.get("softvolume_role") == "muscle"], key=lambda o: o.name)
    if not bone_objs:
        raise RuntimeError("no mesh objects tagged as Bone (select a closed mesh and click Set Bone)")

    if props.auto_materials and not live_override:
        for b in bone_objs:
            apply_layer_material(b, "SoftVolume_Mat_Bone", (0.92, 0.89, 0.80, 1.0))
        for m in mus_objs:
            apply_layer_material(m, "SoftVolume_Mat_Muscle", (0.78, 0.18, 0.18, 0.88))

    keep = []
    bone_index_by_name = {o.name: i for i, o in enumerate(bone_objs)}
    bone_by_arm_bone = {}
    for i, obj in enumerate(bone_objs):
        if obj.parent is not None and obj.parent.type == "ARMATURE" and obj.parent_type == "BONE" and obj.parent_bone:
            bone_by_arm_bone[(obj.parent.name, obj.parent_bone)] = i
        for mod in getattr(obj, "modifiers", []):
            if mod.type == "ARMATURE" and mod.object is not None and len(obj.vertex_groups) == 1:
                bone_by_arm_bone.setdefault((mod.object.name, obj.vertex_groups[0].name), i)

    bone_meshes = []
    bone_centers = []
    bone_bboxes = []
    bone_world_verts = []
    for i, obj in enumerate(bone_objs):
        va, fa, am, ctr, bvol = _read_blender_mesh_bounds(obj, deps)
        keep.extend([va, fa])
        bone_meshes.append(am)
        bone_centers.append(ctr)
        bone_bboxes.append(bvol)
        bone_world_verts.append((va, am.vertex_count))

    #assign each point to its parent bone mesh, shared armature bone, or nearest evaluated bone vertex
    pt_id_by_name = {o.name: 100 + i for i, o in enumerate(pt_objs)}
    pt_bone_slot = []
    for obj in pt_objs:
        if obj.parent is not None and obj.parent.name in bone_index_by_name:
            pt_bone_slot.append(bone_index_by_name[obj.parent.name])
        elif obj.parent is not None and obj.parent.type == "ARMATURE" and obj.parent_type == "BONE" and (obj.parent.name, obj.parent_bone) in bone_by_arm_bone:
            pt_bone_slot.append(bone_by_arm_bone[(obj.parent.name, obj.parent_bone)])
        else:
            w = obj.matrix_world.translation
            best_b = 0
            best_d2 = 1e30
            for bi, (va, nverts) in enumerate(bone_world_verts):
                if nverts == 0:
                    d2 = (bone_centers[bi] - w).length_squared
                    if d2 < best_d2:
                        best_d2 = d2; best_b = bi
                else:
                    step = max(1, nverts // 64)
                    for vi in range(0, nverts, step):
                        v = va[vi]
                        dx = v.x - w.x; dy = v.y - w.y; dz = v.z - w.z
                        d2 = dx * dx + dy * dy + dz * dz
                        if d2 < best_d2:
                            best_d2 = d2; best_b = bi
            pt_bone_slot.append(best_b)

    #collect coupled point pairs across bones
    coupling_pairs = []
    seen_pairs = set()
    for obj in pt_objs:
        partner_name = obj.get("softvolume_coupled_to", "")
        if partner_name and partner_name in pt_id_by_name and partner_name != obj.name:
            a = min(pt_id_by_name[obj.name], pt_id_by_name[partner_name])
            b = max(pt_id_by_name[obj.name], pt_id_by_name[partner_name])
            if (a, b) not in seen_pairs:
                seen_pairs.add((a, b))
                coupling_pairs.append((a, b))

    use_modular = len(bone_objs) > 1
    if use_modular:
        weights = [float(b_obj.get("softvolume_weight", 0.0)) for b_obj in bone_objs]
        use_weights = all(w > 0.0 for w in weights)
        total_w = sum(weights) if use_weights else sum(bone_bboxes)
        regs_arr = (SoftVolumeRegion * len(bone_objs))()
        for bi, b_obj in enumerate(bone_objs):
            b_single = (SoftVolumeBone * 1)(SoftVolumeBone(bi + 1, bone_meshes[bi]))
            keep.append(b_single)
            owned = [pi for pi, slot in enumerate(pt_bone_slot) if slot == bi]
            p_arr = (SoftVolumePoint * len(owned))() if owned else None
            if p_arr is not None:
                keep.append(p_arr)
            for k, pi in enumerate(owned):
                po = pt_objs[pi]
                w = po.matrix_world.translation
                tight = float(po.get("softvolume_tightness", getattr(po, "softvolume_tightness", 0.0)))
                p_arr[k] = SoftVolumePoint(100 + pi, bi + 1, SoftVolumeVec3(w.x, w.y, w.z), max(0.0, min(1.0, tight)), 0, SoftVolumeVec3(1.0, 0.0, 0.0))
            custom_v = float(b_obj.get("softvolume_volume", 0.0))
            share = (weights[bi] / total_w) if use_weights else (bone_bboxes[bi] / total_w)
            reg_vol = custom_v if custom_v > 0.0 else props.target_volume * share
            regs_arr[bi] = SoftVolumeRegion(bi + 1, 1, reg_vol, props.locality, b_single, 1, p_arr, len(owned))
        coup_arr = (SoftVolumeCoupling * len(coupling_pairs))(*[SoftVolumeCoupling(a, b) for a, b in coupling_pairs]) if coupling_pairs else None
        if coup_arr is not None:
            keep.append(coup_arr)
        keep.append(regs_arr)
        reg_ptr = regs_arr
        reg_cnt = len(bone_objs)
        coup_cnt = len(coupling_pairs)
    else:
        bones_arr = (SoftVolumeBone * len(bone_objs))(*[SoftVolumeBone(i + 1, bone_meshes[i]) for i in range(len(bone_objs))])
        pts_arr = (SoftVolumePoint * len(pt_objs))() if pt_objs else None
        for i, obj in enumerate(pt_objs):
            w = obj.matrix_world.translation
            tight = float(obj.get("softvolume_tightness", getattr(obj, "softvolume_tightness", 0.0)))
            pts_arr[i] = SoftVolumePoint(100 + i, pt_bone_slot[i] + 1, SoftVolumeVec3(w.x, w.y, w.z), max(0.0, min(1.0, tight)), 0, SoftVolumeVec3(1.0, 0.0, 0.0))
        single_reg = SoftVolumeRegion(1, 0, props.target_volume, props.locality, bones_arr, len(bone_objs), pts_arr, len(pt_objs))
        keep.extend([bones_arr, pts_arr, single_reg])
        reg_ptr = ctypes.pointer(single_reg)
        reg_cnt = 1
        coup_arr = None
        coup_cnt = 0

    ex_arr = (SoftVolumeMesh * len(mus_objs))() if mus_objs else None
    for i, obj in enumerate(mus_objs):
        va, fa, am = read_blender_mesh(obj, deps)
        keep.extend([va, fa])
        ex_arr[i] = am

    pose = SoftVolumePose(reg_ptr, reg_cnt, coup_arr, coup_cnt, ex_arr, len(mus_objs))

    cfg = api.defaults()
    cfg.cell = props.cell_size
    cfg.skin_cell = props.skin_cell_size
    cfg.iterations = props.iterations
    cfg.locality = props.locality

    fq = SOFTVOLUME_LIVE if live_override else int(props.flesh_quality)
    sq = SOFTVOLUME_VISUAL if (live_override and int(props.skin_quality) != SOFTVOLUME_NO_SKIN) else int(props.skin_quality)

    fr = SoftVolumeFrame()
    rc = api.solve(sol, ctypes.byref(pose), ctypes.byref(cfg), fq, sq, ctypes.byref(fr))
    if rc != SOFTVOLUME_OK:
        msg = api.error(sol)
        raise RuntimeError(f"softvolume solve failed ({rc}): {msg.decode('utf-8', 'ignore') if msg else 'unknown'}")

    alpha = max(0.0, min(0.92, float(getattr(props, "temporal_smooth", 0.0))))
    apply_smooth = bool(live_override) and alpha > 1e-4
    bone_clouds = _sample_bone_clouds(bone_world_verts)
    if not bool(live_override):
        clear_anim_history()

    flesh_verts = _smooth_frame_mesh("SoftVolume_Flesh", fr.flesh, bone_clouds, scene, alpha, apply_smooth)
    skin_verts = _smooth_frame_mesh("SoftVolume_Skin", fr.skin, bone_clouds, scene, alpha, apply_smooth) if sq != SOFTVOLUME_NO_SKIN else None
    _anim_hist["bones"] = bone_clouds
    _anim_hist["frame"] = int(scene.frame_current)

    col = scene.collection
    flesh_obj = write_blender_mesh("SoftVolume_Flesh", fr.flesh, col, flesh_verts)
    skin_obj = write_blender_mesh("SoftVolume_Skin", fr.skin, col, skin_verts) if sq != SOFTVOLUME_NO_SKIN else None
    if props.auto_materials:
        apply_layer_material(flesh_obj, "SoftVolume_Mat_Flesh", (0.94, 0.50, 0.36, 0.50), wire=False)
        if skin_obj is not None:
            apply_layer_material(skin_obj, "SoftVolume_Mat_Skin", (0.90, 0.80, 0.72, 0.26), wire=props.skin_wireframe)
    elif skin_obj is not None:
        skin_obj.show_wire = props.skin_wireframe

    dt_ms = (time.perf_counter() - t0) * 1000.0
    props.last_status = f"vol={fr.volume:.4f}/{fr.target_volume:.4f} | {dt_ms:.1f}ms | fv={fr.flesh.mesh.vertex_count} sv={fr.skin.mesh.vertex_count}"
    return fr


try:
    import bpy
    from bpy.app.handlers import persistent
    from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty

    def _on_point_tightness_changed(self, context):
        val = max(0.0, min(1.0, float(self.softvolume_tightness)))
        if abs(float(self.get("softvolume_tightness", -1.0)) - val) > 1e-7:
            self["softvolume_tightness"] = val
        scn = context.scene if context is not None else None
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            clear_anim_history()
            if _api is not None and _solver:
                _api.reset(_solver)
            try:
                solve_scene(scn, live_override=False)
            except Exception as exc:
                scn.softvolume_props.last_status = str(exc)

    def _on_skin_wire_changed(self, context):
        obj = bpy.data.objects.get("SoftVolume_Skin")
        if obj is not None:
            obj.show_wire = bool(self.skin_wireframe)

    def _on_live_param_changed(self, context):
        scn = context.scene if context is not None else None
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            try:
                solve_scene(scn, live_override=(_solver is not None))
            except Exception as exc:
                scn.softvolume_props.last_status = str(exc)

    def _on_live_toggled(self, context):
        scn = context.scene if context is not None else None
        if scn is not None and self.live_update and _solver is None:
            if any(o.type == "MESH" and o.get("softvolume_role") == "bone" for o in scn.objects):
                try:
                    solve_scene(scn, live_override=False)
                except Exception as exc:
                    self.last_status = str(exc)

    class SOFTVOLUME_Props(bpy.types.PropertyGroup):
        dll_path: StringProperty(name="softvolume.dll", subtype="FILE_PATH", default=default_dll_path())
        target_volume: FloatProperty(name="Target Volume", default=0.085, min=0.0001, soft_max=5.0, precision=4, step=0.05, update=_on_live_param_changed)
        cell_size: FloatProperty(name="Cell Size", default=0.055, min=0.005, soft_max=0.5, precision=3, step=0.2)
        skin_cell_size: FloatProperty(name="Skin Cell", default=0.05, min=0.005, soft_max=0.5, precision=3, step=0.2)
        locality: FloatProperty(name="Locality", default=0.0, min=0.0, soft_max=1.0)
        iterations: IntProperty(name="Iterations", default=24, min=1, max=128)
        flesh_quality: EnumProperty(name="Flesh", items=[("0", "Full", ""), ("2", "Adaptive", ""), ("1", "Preview", ""), ("3", "Live", "")], default="0")
        skin_quality: EnumProperty(name="Skin", items=[("0", "Checked", ""), ("1", "Visual", ""), ("2", "None", "")], default="0")
        new_point_tightness: FloatProperty(name="New Tightness", default=0.7, min=0.0, max=1.0)
        surround_count: IntProperty(name="Count", default=24, min=4, max=256)
        surround_offset: FloatProperty(name="Surface Offset", default=0.012, min=0.0, soft_max=0.25)
        auto_materials: BoolProperty(name="Translucent Layer Materials", default=True)
        skin_wireframe: BoolProperty(name="Skin Wireframe Overlay", default=True, update=_on_skin_wire_changed)
        temporal_smooth: FloatProperty(name="Frame Smooth", default=0.50, min=0.0, max=0.92, precision=2, description="Bone compensated temporal smoothing across animation frames")
        live_update: BoolProperty(name="Live Update", default=False, update=_on_live_toggled)
        last_status: StringProperty(name="Status", default="idle")

    class SOFTVOLUME_OT_tag_role(bpy.types.Operator):
        bl_idname = "softvolume.tag_role"
        bl_label = "Set SoftVolume Role"
        bl_options = {"REGISTER", "UNDO"}
        role: StringProperty(default="bone")
        def execute(self, context):
            objs = [o for o in context.selected_objects]
            if not objs and context.active_object is not None:
                objs = [context.active_object]
            if not objs:
                self.report({"WARNING"}, "Select at least one object first")
                return {"CANCELLED"}
            tagged = 0
            for o in objs:
                if self.role == "none":
                    for k in ("softvolume_role", "softvolume_tightness", "softvolume_coupled_to", "softvolume_auto"):
                        if k in o:
                            del o[k]
                    tagged += 1
                elif self.role in ("bone", "muscle"):
                    if o.type != "MESH":
                        continue
                    o["softvolume_role"] = self.role
                    if context.scene.softvolume_props.auto_materials:
                        if self.role == "bone":
                            apply_layer_material(o, "SoftVolume_Mat_Bone", (0.92, 0.89, 0.80, 1.0))
                        else:
                            apply_layer_material(o, "SoftVolume_Mat_Muscle", (0.78, 0.18, 0.18, 0.88))
                    tagged += 1
            if _api is not None and _solver:
                _api.reset(_solver)
            context.scene.softvolume_props.last_status = f"tagged {tagged} object(s) as {self.role}"
            return {"FINISHED"}

    class SOFTVOLUME_OT_add_point(bpy.types.Operator):
        bl_idname = "softvolume.add_point"
        bl_label = "Add Flesh Point at Cursor"
        bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene
            p = scn.softvolume_props
            cur = scn.cursor.location.copy()
            owner = context.active_object if (context.active_object is not None and context.active_object.get("softvolume_role") == "bone") else nearest_bone_object(scn, cur)
            col = get_points_collection(scn)
            idx = sum(1 for o in scn.objects if o.get("softvolume_role") == "point") + 1
            emp = bpy.data.objects.new(f"SV_Point_{idx:02d}", None)
            emp.empty_display_type = "SPHERE"
            emp.empty_display_size = 0.022
            emp.location = cur
            col.objects.link(emp)
            emp["softvolume_role"] = "point"
            emp["softvolume_tightness"] = float(p.new_point_tightness)
            emp.softvolume_tightness = float(p.new_point_tightness)
            if owner is not None:
                parent_keep_world(emp, owner)
            for o in context.selected_objects:
                o.select_set(False)
            emp.select_set(True)
            context.view_layer.objects.active = emp
            if _api is not None and _solver:
                _api.reset(_solver)
            p.last_status = f"added {emp.name} (tightness={p.new_point_tightness:.2f})"
            return {"FINISHED"}

    class SOFTVOLUME_OT_auto_surround(bpy.types.Operator):
        bl_idname = "softvolume.auto_surround"
        bl_label = "Auto Surround Bone (0 Tightness)"
        bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene
            p = scn.softvolume_props
            bones = [o for o in context.selected_objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
            if not bones and context.active_object is not None and context.active_object.type == "MESH":
                if context.active_object.get("softvolume_role") != "bone":
                    context.active_object["softvolume_role"] = "bone"
                bones = [context.active_object]
            if not bones:
                bones = [o for o in scn.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
            if not bones:
                self.report({"ERROR"}, "Select a Bone mesh first")
                return {"CANCELLED"}
            deps = context.evaluated_depsgraph_get()
            col = get_points_collection(scn)
            per_bone = max(4, p.surround_count // len(bones))
            added = 0
            base_idx = sum(1 for o in scn.objects if o.get("softvolume_role") == "point") + 1
            for b_obj in bones:
                pts = sample_bone_surface_points(b_obj, deps, per_bone, p.surround_offset)
                for wp in pts:
                    emp = bpy.data.objects.new(f"SV_AutoPt_{base_idx + added:02d}", None)
                    emp.empty_display_type = "SPHERE"
                    emp.empty_display_size = 0.016
                    emp.location = wp
                    col.objects.link(emp)
                    emp["softvolume_role"] = "point"
                    emp["softvolume_tightness"] = 0.0
                    emp["softvolume_auto"] = 1
                    emp.softvolume_tightness = 0.0
                    parent_keep_world(emp, b_obj)
                    added += 1
            if _api is not None and _solver:
                _api.reset(_solver)
            p.last_status = f"spawned {added} zero tightness points around {len(bones)} bone(s)"
            return {"FINISHED"}

    class SOFTVOLUME_OT_clear_zero(bpy.types.Operator):
        bl_idname = "softvolume.clear_zero_points"
        bl_label = "Clear Unused 0 Tightness Points"
        bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            scn = context.scene
            kill = [o for o in scn.objects if o.get("softvolume_role") == "point" and float(o.get("softvolume_tightness", 0.0)) <= 1e-6 and not o.get("softvolume_coupled_to", "")]
            n = len(kill)
            for o in kill:
                bpy.data.objects.remove(o, do_unlink=True)
            if _api is not None and _solver:
                _api.reset(_solver)
            scn.softvolume_props.last_status = f"removed {n} zero tightness point(s)"
            return {"FINISHED"}

    class SOFTVOLUME_OT_couple_points(bpy.types.Operator):
        bl_idname = "softvolume.couple_points"
        bl_label = "Couple 2 Selected Points"
        bl_options = {"REGISTER", "UNDO"}
        clear: BoolProperty(default=False)
        def execute(self, context):
            pts = [o for o in context.selected_objects if o.get("softvolume_role") == "point"]
            if self.clear:
                for o in pts:
                    partner = o.get("softvolume_coupled_to", "")
                    if partner and partner in bpy.data.objects and "softvolume_coupled_to" in bpy.data.objects[partner]:
                        del bpy.data.objects[partner]["softvolume_coupled_to"]
                    if "softvolume_coupled_to" in o:
                        del o["softvolume_coupled_to"]
                if _api is not None and _solver:
                    _api.reset(_solver)
                context.scene.softvolume_props.last_status = "uncoupled selected point(s)"
                return {"FINISHED"}
            if len(pts) != 2:
                self.report({"WARNING"}, "Select exactly 2 Flesh Points (one on each bone) to couple across a joint")
                return {"CANCELLED"}
            pts[0]["softvolume_coupled_to"] = pts[1].name
            pts[1]["softvolume_coupled_to"] = pts[0].name
            if _api is not None and _solver:
                _api.reset(_solver)
            context.scene.softvolume_props.last_status = f"coupled {pts[0].name} <-> {pts[1].name}"
            return {"FINISHED"}

    class SOFTVOLUME_OT_set_tightness(bpy.types.Operator):
        bl_idname = "softvolume.set_tightness"
        bl_label = "Set Selected Tightness"
        bl_options = {"REGISTER", "UNDO"}
        value: FloatProperty(default=0.0, min=0.0, max=1.0)
        def execute(self, context):
            pts = [o for o in context.selected_objects if o.get("softvolume_role") == "point"]
            if not pts and context.active_object is not None and context.active_object.get("softvolume_role") == "point":
                pts = [context.active_object]
            if not pts:
                self.report({"WARNING"}, "Select one or more Flesh Points first")
                return {"CANCELLED"}
            for o in pts:
                o["softvolume_tightness"] = float(self.value)
                o.softvolume_tightness = float(self.value)
            scn = context.scene
            scn.softvolume_props.last_status = f"set tightness={self.value:.2f} on {len(pts)} point(s)"
            return {"FINISHED"}

    class SOFTVOLUME_OT_attach_to_bone(bpy.types.Operator):
        bl_idname = "softvolume.attach_to_bone"
        bl_label = "Attach Points to Active Bone"
        bl_options = {"REGISTER", "UNDO"}
        def execute(self, context):
            act = context.active_object
            if act is None or act.get("softvolume_role") != "bone":
                self.report({"WARNING"}, "Make the target Bone the active object (Shift select last)")
                return {"CANCELLED"}
            pts = [o for o in context.selected_objects if o.get("softvolume_role") == "point"]
            if not pts:
                self.report({"WARNING"}, "Select one or more Flesh Points to reattach")
                return {"CANCELLED"}
            for p_obj in pts:
                parent_keep_world(p_obj, act)
            if _api is not None and _solver:
                _api.reset(_solver)
            context.scene.softvolume_props.last_status = f"attached {len(pts)} point(s) to {act.name}"
            return {"FINISHED"}

    class SOFTVOLUME_OT_toggle_layer(bpy.types.Operator):
        bl_idname = "softvolume.toggle_layer"
        bl_label = "Toggle SoftVolume Layer"
        layer: StringProperty(default="skin")
        def execute(self, context):
            scn = context.scene
            objs = []
            if self.layer == "bone":
                objs = [o for o in scn.objects if o.get("softvolume_role") == "bone"]
            elif self.layer == "muscle":
                objs = [o for o in scn.objects if o.get("softvolume_role") == "muscle"]
            elif self.layer == "point":
                objs = [o for o in scn.objects if o.get("softvolume_role") == "point"]
            elif self.layer == "flesh":
                o = bpy.data.objects.get("SoftVolume_Flesh")
                if o is not None:
                    objs = [o]
            elif self.layer == "skin":
                o = bpy.data.objects.get("SoftVolume_Skin")
                if o is not None:
                    objs = [o]
            if not objs:
                return {"CANCELLED"}
            show = any(o.hide_get() for o in objs)
            for o in objs:
                o.hide_set(not show)
                o.hide_render = not show
            return {"FINISHED"}

    class SOFTVOLUME_OT_solve(bpy.types.Operator):
        bl_idname = "softvolume.solve_once"
        bl_label = "Solve Flesh & Skin"
        def execute(self, context):
            try:
                solve_scene(context.scene, live_override=False)
                return {"FINISHED"}
            except Exception as exc:
                self.report({"ERROR"}, str(exc))
                return {"CANCELLED"}

    class SOFTVOLUME_OT_reset(bpy.types.Operator):
        bl_idname = "softvolume.reset_solver"
        bl_label = "Reset Solver"
        def execute(self, context):
            clear_anim_history()
            if _api is not None and _solver:
                _api.reset(_solver)
            context.scene.softvolume_props.last_status = "reset"
            return {"FINISHED"}

    class SOFTVOLUME_PT_panel(bpy.types.Panel):
        bl_label = "SoftVolume Flesh & Skin"
        bl_idname = "SOFTVOLUME_PT_panel"
        bl_space_type = "VIEW_3D"
        bl_region_type = "UI"
        bl_category = "SoftVolume"
        def draw(self, context):
            p = context.scene.softvolume_props
            layout = self.layout

            #1. Object tagging and active point inspector
            box = layout.box()
            act = context.active_object
            role = act.get("softvolume_role", "none") if act is not None else "none"
            box.label(text=f"Selected: {act.name if act else 'None'} ({role})", icon="OBJECT_DATA")
            row = box.row(align=True)
            op = row.operator("softvolume.tag_role", text="Set Bone", icon="BONE_DATA")
            op.role = "bone"
            op = row.operator("softvolume.tag_role", text="Set Muscle", icon="META_ELLIPSOID")
            op.role = "muscle"
            op = row.operator("softvolume.tag_role", text="Clear", icon="X")
            op.role = "none"
            if act is not None and role == "point":
                box.prop(act, "softvolume_tightness", text="Point Tightness", slider=True)
                trow = box.row(align=True)
                for tv in (0.0, 0.35, 0.7, 1.0):
                    op = trow.operator("softvolume.set_tightness", text=f"{tv:g}")
                    op.value = tv
                if act.parent is not None:
                    bname = f"{act.parent.name} [{act.parent_bone}]" if act.parent_type == "BONE" else act.parent.name
                    box.label(text=f"Attached Bone: {bname}", icon="CONSTRAINT_BONE")
                partner = act.get("softvolume_coupled_to", "")
                if partner:
                    box.label(text=f"Coupled To: {partner}", icon="LINKED")

            #2. Flesh point placement and auto surround
            pbox = layout.box()
            pbox.label(text="Flesh Points", icon="EMPTY_SINGLE_ARROW")
            row = pbox.row(align=True)
            row.operator("softvolume.add_point", text="Add Point at Cursor", icon="ADD")
            row.prop(p, "new_point_tightness", text="Tight", slider=True)
            srow = pbox.row(align=True)
            srow.prop(p, "surround_count")
            srow.prop(p, "surround_offset", text="Offset")
            pbox.operator("softvolume.auto_surround", icon="SHADING_WIRE")
            crow = pbox.row(align=True)
            op = crow.operator("softvolume.couple_points", text="Couple 2 Points", icon="LINKED")
            op.clear = False
            op = crow.operator("softvolume.couple_points", text="Uncouple", icon="UNLINKED")
            op.clear = True
            pbox.operator("softvolume.attach_to_bone", icon="CONSTRAINT_BONE")
            pbox.operator("softvolume.clear_zero_points", icon="TRASH")

            #3. Solver settings and execution
            sbox = layout.box()
            sbox.label(text="Solver & Layers", icon="MOD_PHYSICS")
            col = sbox.column(align=True)
            col.prop(p, "dll_path")
            col.separator()
            col.prop(p, "target_volume")
            col.prop(p, "cell_size")
            col.prop(p, "skin_cell_size")
            col.prop(p, "locality")
            col.prop(p, "iterations")
            col.prop(p, "flesh_quality")
            col.prop(p, "skin_quality")
            col.prop(p, "auto_materials")
            col.prop(p, "skin_wireframe")
            col.prop(p, "temporal_smooth", slider=True)
            col.prop(p, "live_update")
            lrow = sbox.row(align=True)
            scn = context.scene
            layer_vis = {
                "bone": any(not o.hide_get() for o in scn.objects if o.get("softvolume_role") == "bone"),
                "muscle": any(not o.hide_get() for o in scn.objects if o.get("softvolume_role") == "muscle"),
                "flesh": (bpy.data.objects.get("SoftVolume_Flesh") is not None and not bpy.data.objects["SoftVolume_Flesh"].hide_get()),
                "skin": (bpy.data.objects.get("SoftVolume_Skin") is not None and not bpy.data.objects["SoftVolume_Skin"].hide_get()),
                "point": any(not o.hide_get() for o in scn.objects if o.get("softvolume_role") == "point"),
            }
            for lid, lbl in (("bone", "Bone"), ("muscle", "Muscle"), ("flesh", "Flesh"), ("skin", "Skin"), ("point", "Pts")):
                op = lrow.operator("softvolume.toggle_layer", text=lbl, icon="HIDE_OFF" if layer_vis[lid] else "HIDE_ON")
                op.layer = lid
            col.separator()
            col.operator("softvolume.solve_once", icon="PLAY")
            col.operator("softvolume.reset_solver", icon="FILE_REFRESH")
            sbox.label(text=p.last_status)

    _CLASSES = [SOFTVOLUME_Props, SOFTVOLUME_OT_tag_role, SOFTVOLUME_OT_add_point, SOFTVOLUME_OT_auto_surround, SOFTVOLUME_OT_clear_zero, SOFTVOLUME_OT_couple_points, SOFTVOLUME_OT_attach_to_bone, SOFTVOLUME_OT_set_tightness, SOFTVOLUME_OT_toggle_layer, SOFTVOLUME_OT_solve, SOFTVOLUME_OT_reset, SOFTVOLUME_PT_panel]
    _busy = False

    @persistent
    def on_frame_change(scene, depsgraph=None):
        global _busy
        if _busy or not hasattr(scene, "softvolume_props") or not scene.softvolume_props.live_update:
            return
        _busy = True
        try:
            solve_scene(scene, live_override=(_solver is not None), depsgraph=depsgraph)
        except Exception as exc:
            scene.softvolume_props.last_status = str(exc)
        finally:
            _busy = False

    @persistent
    def on_live_tick(scene, depsgraph=None):
        global _busy
        if _busy or not hasattr(scene, "softvolume_props") or not scene.softvolume_props.live_update:
            return
        #ignore depsgraph pings triggered by our own SoftVolume_Flesh / SoftVolume_Skin writes
        if depsgraph is not None:
            touched = any((isinstance(u.id, bpy.types.Object) and (u.id.get("softvolume_role") in ("bone", "point", "muscle") or u.id.type == "ARMATURE")) or isinstance(u.id, bpy.types.Armature) for u in depsgraph.updates)
            if not touched:
                return
        _busy = True
        try:
            solve_scene(scene, live_override=(_solver is not None), depsgraph=depsgraph)
        except Exception as exc:
            scene.softvolume_props.last_status = str(exc)
        finally:
            _busy = False

    def _warmup_on_open():
        scn = bpy.context.scene
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            if any(o.type == "MESH" and o.get("softvolume_role") == "bone" for o in scn.objects):
                try:
                    solve_scene(scn, live_override=False)
                except Exception:
                    pass
        return None

    @persistent
    def on_load_post(_dummy):
        destroy_solver()
        scn = bpy.context.scene
        if scn is not None and hasattr(scn, "softvolume_props") and scn.softvolume_props.live_update:
            bpy.app.timers.register(_warmup_on_open, first_interval=0.05)

    def register():
        for cls in _CLASSES:
            bpy.utils.register_class(cls)
        bpy.types.Scene.softvolume_props = bpy.props.PointerProperty(type=SOFTVOLUME_Props)
        bpy.types.Object.softvolume_tightness = FloatProperty(name="Point Tightness", default=0.0, min=0.0, max=1.0, update=_on_point_tightness_changed)
        bpy.app.handlers.frame_change_post.append(on_frame_change)
        bpy.app.handlers.depsgraph_update_post.append(on_live_tick)
        bpy.app.handlers.load_post.append(on_load_post)

    def unregister():
        if on_load_post in bpy.app.handlers.load_post:
            bpy.app.handlers.load_post.remove(on_load_post)
        if on_frame_change in bpy.app.handlers.frame_change_post:
            bpy.app.handlers.frame_change_post.remove(on_frame_change)
        if on_live_tick in bpy.app.handlers.depsgraph_update_post:
            bpy.app.handlers.depsgraph_update_post.remove(on_live_tick)
        destroy_solver()
        if hasattr(bpy.types.Object, "softvolume_tightness"):
            del bpy.types.Object.softvolume_tightness
        del bpy.types.Scene.softvolume_props
        for cls in reversed(_CLASSES):
            bpy.utils.unregister_class(cls)
except ImportError:
    pass
