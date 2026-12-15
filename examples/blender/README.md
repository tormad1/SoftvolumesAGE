# SoftVolume Blender Addon Example

Simple single file Python addon (`softvolume_blender.py`) talking directly to `softvolume.dll` (C ABI 1) via `ctypes` with zero third party Python packages.

## Quick test in Blender (3.6 / 4.x)

1. Build `softvolume.dll` in Release (`cmake --preset x64-release && cmake --build --preset x64-release`), which outputs `build/x64-release/softvolume.dll`.
2. Bundle the addon zip with `.\examples\blender\pack_addon.ps1` (writes `dist/softvolume_blender_addon.zip` containing both the Python addon and `softvolume.dll`).
3. In Blender: `Edit > Preferences > Add-ons` -> click the top right arrow `v` -> `Install from Disk...` and select `dist/softvolume_blender_addon.zip` (or select `examples/blender/softvolume_blender.py` directly and browse to `build/x64-release/softvolume.dll` in the SoftVolume panel), then enable **SoftVolume Flesh & Skin**.
4. Press `N` in the 3D Viewport, open the **SoftVolume** tab, click **Create Test Rig**, then click **Solve Flesh & Skin**.
5. Tick **Live Update** and grab (`G`) any `SOFTVOLUME_Point_*`, `SOFTVOLUME_Bone_01`, or `SOFTVOLUME_Muscle_01` object to deform flesh and skin interactively using `SOFTVOLUME_LIVE` + `SOFTVOLUME_VISUAL`.

## Tagging your own rig

Add custom properties on objects in Blender:
- `softvolume_role = "bone"` on closed mesh bone objects
- `softvolume_role = "point"` (and optional `softvolume_tightness` from `0.0` to `1.0`) on Empty control points
- `softvolume_role = "muscle"` on extra solid meshes that should shape outer skin without taking flesh volume
