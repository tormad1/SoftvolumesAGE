# SoftVolume Plugin Contract (C ABI 1)

`softvolume.dll` exports a single entry point:

```c
const SoftVolumeApi *softvolume_get_api(uint32_t abi_version);
```

Pass `SOFTVOLUME_ABI_VERSION` (`1u`). Any unsupported version returns `NULL`.

## Lifecycle and ownership

1. Start settings from `api->defaults()`.
2. Create one solver per character or sequence with `api->create(independent_ids, count)`. Pass `(NULL, 0)` when there are no independent control points.
3. Call `api->solve(solver, &pose, &settings, flesh_quality, skin_quality, &frame)` serially per solver. All input pointers are borrowed for the duration of the call.
4. Returned `SoftVolumeFrame` vertex, face, normal, and `fallback_reason` pointers live inside solver owned buffers and stay valid until the next `solve`, `reset`, or `destroy`.
5. On non zero status codes (`SOFTVOLUME_INVALID`, `SOFTVOLUME_SOLVE_FAILED`, `SOFTVOLUME_SKIN_FAILED`, `SOFTVOLUME_INTERNAL`), `output` is zeroed and `api->error(solver)` holds the diagnostic message. On `SOFTVOLUME_SKIN_FAILED`, the flesh solver has already accepted the pose.
6. Release the solver with `api->destroy(solver)` before unloading `softvolume.dll`.

## Quality modes

- Flesh: `SOFTVOLUME_FULL` (checked), `SOFTVOLUME_ADAPTIVE` (subspace local solve), `SOFTVOLUME_PREVIEW` (1 step interactive), `SOFTVOLUME_LIVE` (preconditioned Nesterov interactive).
- Skin: `SOFTVOLUME_CHECKED` (signed distance union exterior), `SOFTVOLUME_VISUAL` (fast lifted sheet), `SOFTVOLUME_NO_SKIN` (flesh only).
- `frame.display_only` is `1` whenever the pose used a display flesh mode or `SOFTVOLUME_VISUAL` skin.
