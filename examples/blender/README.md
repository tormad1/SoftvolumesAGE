# SoftVolume Blender Addon Example

Simple single file Python addon (`softvolume_blender.py`) talking directly to `softvolume.dll` (C ABI 1) via `ctypes` with zero third party Python packages.

## Quick setup in Blender (3.6 / 4.x / 5.x)

1. Build `softvolume.dll` in Release (`cmake --preset x64-release && cmake --build --preset x64-release`), which outputs `build/x64-release/softvolume.dll`.
2. Bundle the addon zip with `.\examples\blender\pack_addon.ps1` (writes `dist/softvolume_blender_addon.zip` containing both the Python addon and `softvolume.dll`).
3. In Blender: `Edit > Preferences > Add-ons` -> click the top right arrow `v` -> `Install from Disk...` and select `dist/softvolume_blender_addon.zip`, then enable **SoftVolume Flesh & Skin**.
4. Press `N` in the 3D Viewport and open the **SoftVolume** tab:
   - Select any closed mesh and click **Set Bone** (or **Set Muscle** for extra solids that push outer skin without stealing flesh volume).
   - Click **Add Point at Cursor** to place individual flesh control points, or select a bone and click **Auto Surround Bone (0 Tightness)** to surround it with buried zero tightness points that you can pull outward (`G`) or dial up with the **Point Tightness** slider.
   - For multi bone joints, select 1 flesh point on each bone near the joint and click **Couple 2 Points** so they share one continuous volume preserving shell.
   - Click **Solve Flesh & Skin**, then tick **Live Update** to pose bones, points, or animations interactively (`SOFTVOLUME_LIVE` + `SOFTVOLUME_VISUAL`).
