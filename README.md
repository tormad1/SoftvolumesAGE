# SoftVolume

Blender addon and C++ library for generating flesh and skin around bone meshes. Place points on bones to shape the flesh, couple points across joints, and add muscles between two attachments. Pose the rig and it updates live.

![bones and muscles](examples/blender/media/arm-bones-and-muscles.png)

![generated skin](examples/blender/media/arm-skin.png)

Same curl with two target volumes (0.0018 left, 0.0027 right):

![arm curl volume comparison](examples/blender/media/compare-curl.gif)

## Install in Blender

Windows x64 only for the bundled DLL.

1. Open Edit > Preferences > Add-ons.
2. Click Install from Disk (or Install on older Blender) and pick softvolume_blender_addon.zip.
3. Enable SoftVolume Flesh & Skin.
4. In the 3D viewport press N and open the SoftVolume tab. It finds the bundled DLL automatically, or browse to softvolume.dll manually.

## Basic usage

- Select a closed mesh and click Set Bone. For rigged characters, parent mesh proxies to your armature bones and tag those.
- Select a bone and click Auto Surround Bone (0 Tightness) to scatter points around it, or add single ones with Add Point at Cursor. Move them with G and raise Point Tightness to pull the flesh toward them.
- To join flesh across a joint, put one point on each bone near the joint, select both, and click Couple 2 Points. Leave separate branches like fingers uncoupled so they dont merge together.
- Select two bone meshes (or two points / pose bones) and click Create Muscle (2 Bones/Pts). Change Volume (m3) to resize it, use Add Shape Pt or Surround (4) to shape it, and Snap to Cursor to move anchors. Set Muscle is for tagging an existing closed mesh as a skin obstacle instead.
- Click Solve Flesh & Skin. Use Bone / Muscle / Flesh / Skin / Pts to toggle layers, then turn on Live Update while posing or scrubbing.

Main settings:
- Target Volume: overall flesh volume (higher is fuller)
- Cell Size / Skin Cell: grid resolution (smaller gives more detail but runs slower)
- Iterations: solver step limit
- Frame Smooth: blends live frames to reduce flicker

![addon panel](examples/blender/media/softvolume-panel.png)

## Build from source

In a Visual Studio x64 Developer PowerShell (needs MSVC, CMake, Ninja):

```powershell
cmake --preset x64-release
cmake --build --preset x64-release
.\examples\blender\pack_addon.ps1
```

This builds `build/x64-release/softvolume.dll` and packs `dist/softvolume_blender_addon.zip`.

The C++20 library builds as `softvolume_core` with headers in `include/softvolume/`. DLL interface is in `PLUGIN.md` and Eigen notices are in `THIRD_PARTY.md`.
