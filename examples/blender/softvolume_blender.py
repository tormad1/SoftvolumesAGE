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
_loaded_path = ""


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


#convert an evaluated blender mesh object in world space into ctypes SoftVolumeVec3 and SoftVolumeFace arrays
def read_blender_mesh(obj, depsgraph):
    ev = obj.evaluated_get(depsgraph)
    me = ev.to_mesh()
    mw = ev.matrix_world
    try:
        me.calc_loop_triangles()
        nv = len(me.vertices)
        nf = len(me.loop_triangles)
        v_arr = (SoftVolumeVec3 * nv)()
        f_arr = (SoftVolumeFace * nf)()
        #fixed missing matrix_world transform so moving bones in blender updates SoftVolume
        for i, v in enumerate(me.vertices):
            w = mw @ v.co
            v_arr[i] = SoftVolumeVec3(w.x, w.y, w.z)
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


#gather tagged scene objects (softvolume_role = bone, point, muscle) and run softvolume.dll
def solve_scene(context, live_override=False, depsgraph=None):
    props = context.scene.softvolume_props
    api, sol = ensure_solver(props.dll_path)
    deps = depsgraph if depsgraph is not None else context.evaluated_depsgraph_get()

    bone_objs = [o for o in context.scene.objects if o.type == "MESH" and o.get("softvolume_role") == "bone"]
    pt_objs = [o for o in context.scene.objects if o.get("softvolume_role") == "point"]
    mus_objs = [o for o in context.scene.objects if o.type == "MESH" and o.get("softvolume_role") == "muscle"]
    if not bone_objs:
        raise RuntimeError("no mesh objects tagged with custom property softvolume_role = bone")

    keep = []
    bones_arr = (SoftVolumeBone * len(bone_objs))()
    for i, obj in enumerate(bone_objs):
        va, fa, am = read_blender_mesh(obj, deps)
        keep.extend([va, fa])
        bones_arr[i] = SoftVolumeBone(i + 1, am)

    pts_arr = (SoftVolumePoint * len(pt_objs))() if pt_objs else None
    for i, obj in enumerate(pt_objs):
        w = obj.matrix_world.translation
        tight = float(obj.get("softvolume_tightness", 0.7))
        pts_arr[i] = SoftVolumePoint(100 + i, 1, SoftVolumeVec3(w.x, w.y, w.z), max(0.0, min(1.0, tight)), 0, SoftVolumeVec3(1.0, 0.0, 0.0))

    ex_arr = (SoftVolumeMesh * len(mus_objs))() if mus_objs else None
    for i, obj in enumerate(mus_objs):
        va, fa, am = read_blender_mesh(obj, deps)
        keep.extend([va, fa])
        ex_arr[i] = am

    reg = SoftVolumeRegion(1, 0, props.target_volume, props.locality, bones_arr, len(bone_objs), pts_arr, len(pt_objs))
    pose = SoftVolumePose(ctypes.pointer(reg), 1, None, 0, ex_arr, len(mus_objs))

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

    col = context.scene.collection
    write_blender_mesh("SOFTVOLUME_Flesh", fr.flesh, col)
    if sq != SOFTVOLUME_NO_SKIN:
        write_blender_mesh("SOFTVOLUME_Skin", fr.skin, col)
    props.last_status = f"vol={fr.volume:.4f}/{fr.target_volume:.4f} fv={fr.flesh.mesh.vertex_count} sv={fr.skin.mesh.vertex_count}"
    return fr


try:
    import bpy
    from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty

    class SOFTVOLUME_Props(bpy.types.PropertyGroup):
        dll_path: StringProperty(name="softvolume.dll", subtype="FILE_PATH", default=default_dll_path())
        target_volume: FloatProperty(name="Target Volume", default=0.085, min=0.0001, soft_max=5.0)
        cell_size: FloatProperty(name="Cell Size", default=0.065, min=0.005, soft_max=0.5)
        skin_cell_size: FloatProperty(name="Skin Cell", default=0.06, min=0.005, soft_max=0.5)
        locality: FloatProperty(name="Locality", default=0.0, min=0.0, soft_max=1.0)
        iterations: IntProperty(name="Iterations", default=24, min=1, max=128)
        flesh_quality: EnumProperty(name="Flesh", items=[("0", "Full", ""), ("2", "Adaptive", ""), ("1", "Preview", ""), ("3", "Live", "")], default="0")
        skin_quality: EnumProperty(name="Skin", items=[("0", "Checked", ""), ("1", "Visual", ""), ("2", "None", "")], default="0")
        live_update: BoolProperty(name="Live Update", default=False)
        last_status: StringProperty(name="Status", default="idle")

    class SOFTVOLUME_OT_solve(bpy.types.Operator):
        bl_idname = "softvolume.solve_once"
        bl_label = "Solve Flesh & Skin"
        def execute(self, context):
            try:
                solve_scene(context, live_override=False)
                return {"FINISHED"}
            except Exception as exc:
                self.report({"ERROR"}, str(exc))
                return {"CANCELLED"}

    class SOFTVOLUME_OT_make_demo(bpy.types.Operator):
        bl_idname = "softvolume.make_demo"
        bl_label = "Create Test Rig"
        def execute(self, context):
            col = context.scene.collection
            #spawn a simple stretched icosphere bone, 3 flesh control empties, and a muscle solid
            bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.08, location=(0.0, 0.0, 0.0))
            bone = context.active_object
            bone.name = "SOFTVOLUME_Bone_01"
            bone.scale = (3.8, 1.0, 1.0)
            bpy.ops.object.transform_apply(scale=True)
            bone["softvolume_role"] = "bone"

            bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.075, location=(0.02, 0.14, 0.03))
            mus = context.active_object
            mus.name = "SOFTVOLUME_Muscle_01"
            mus.scale = (2.1, 1.0, 1.0)
            bpy.ops.object.transform_apply(scale=True)
            mus["softvolume_role"] = "muscle"

            pts = [(-0.12, 0.21, 0.0, 0.7), (0.04, 0.25, 0.03, 0.85), (0.16, 0.19, -0.02, 0.7)]
            for idx, (x, y, z, tight) in enumerate(pts):
                emp = bpy.data.objects.new(f"SOFTVOLUME_Point_{idx + 1:02d}", None)
                emp.empty_display_type = "SPHERE"
                emp.empty_display_size = 0.025
                emp.location = (x, y, z)
                emp["softvolume_role"] = "point"
                emp["softvolume_tightness"] = tight
                col.objects.link(emp)

            context.scene.softvolume_props.last_status = "created test rig"
            return {"FINISHED"}

    class SOFTVOLUME_OT_reset(bpy.types.Operator):
        bl_idname = "softvolume.reset_solver"
        bl_label = "Reset Solver"
        def execute(self, context):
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
            col = self.layout.column(align=True)
            col.prop(p, "dll_path")
            col.separator()
            col.prop(p, "target_volume")
            col.prop(p, "cell_size")
            col.prop(p, "skin_cell_size")
            col.prop(p, "locality")
            col.prop(p, "iterations")
            col.prop(p, "flesh_quality")
            col.prop(p, "skin_quality")
            col.prop(p, "live_update")
            col.separator()
            col.operator("softvolume.make_demo", icon="MESH_ICOSPHERE")
            col.operator("softvolume.solve_once", icon="PLAY")
            col.operator("softvolume.reset_solver", icon="FILE_REFRESH")
            col.label(text=p.last_status)

    _CLASSES = [SOFTVOLUME_Props, SOFTVOLUME_OT_make_demo, SOFTVOLUME_OT_solve, SOFTVOLUME_OT_reset, SOFTVOLUME_PT_panel]
    _busy = False

    def on_live_tick(scene, depsgraph=None):
        global _busy
        if _busy or not hasattr(scene, "softvolume_props") or not scene.softvolume_props.live_update:
            return
        #ignore depsgraph pings triggered by our own SOFTVOLUME_Flesh / SOFTVOLUME_Skin writes
        if depsgraph is not None:
            touched = any(isinstance(u.id, bpy.types.Object) and u.id.get("softvolume_role") in ("bone", "point", "muscle") for u in depsgraph.updates)
            if not touched:
                return
        _busy = True
        try:
            solve_scene(bpy.context, live_override=True, depsgraph=depsgraph)
        except Exception as exc:
            scene.softvolume_props.last_status = str(exc)
        finally:
            _busy = False

    def register():
        for cls in _CLASSES:
            bpy.utils.register_class(cls)
        bpy.types.Scene.softvolume_props = bpy.props.PointerProperty(type=SOFTVOLUME_Props)
        bpy.app.handlers.frame_change_post.append(on_live_tick)
        bpy.app.handlers.depsgraph_update_post.append(on_live_tick)

    def unregister():
        if on_live_tick in bpy.app.handlers.frame_change_post:
            bpy.app.handlers.frame_change_post.remove(on_live_tick)
        if on_live_tick in bpy.app.handlers.depsgraph_update_post:
            bpy.app.handlers.depsgraph_update_post.remove(on_live_tick)
        destroy_solver()
        del bpy.types.Scene.softvolume_props
        for cls in reversed(_CLASSES):
            bpy.utils.unregister_class(cls)
except ImportError:
    pass
