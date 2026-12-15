# SoftVolume

Standalone C++20 geometry library (`softvolume_core`) and Windows C ABI 1 plugin (`softvolume.dll`) reconstructing smooth volume preserving flesh shells and exterior skin wraps from posed bones, control points, and extra solids.

## Layout

- `include/softvolume/` — public C++ headers (`softvolume.hpp`, `animation.hpp`, `couplings.hpp`, `exterior.hpp`, `redistribution.hpp`, `solve_frame.hpp`, `support_volume.hpp`) and C ABI 1 header (`plugin.h`)
- `src/` — core geometry, BVH, couplings, exterior skin wrap, sequence solver, and `src/reconstruction/` shell and live solvers
- `plugin/` — C ABI 1 `softvolume.dll` wrapper (`plugin.cpp`)
- `examples/` — minimal host integrations (`examples/blender/softvolume_blender.py` and `examples/unity/Scripts/`)
- `third_party/eigen/` — bundled Eigen headers for offline builds
- `docs/` — design specification and figures

## Building (Windows / MSVC / Ninja)

Open a Visual Studio x64 Native Tools command prompt (or launch Visual Studio via `Open-SoftVolume.cmd`) and build with the bundled Ninja preset into `build/x64-release/`:

```cmd
cmake --preset x64-release
cmake --build --preset x64-release
```

This writes `softvolume.dll`, `softvolume.lib`, and `softvolume_core.lib` to `build/x64-release/`.

To stage an offline zip archive and SHA-256 checksums under `dist/`:

```powershell
.\pack.ps1
```

See [PLUGIN.md](PLUGIN.md) for the `softvolume.dll` runtime ABI contract and [docs/softvolume-design.md](docs/softvolume-design.md) for the design specification.
