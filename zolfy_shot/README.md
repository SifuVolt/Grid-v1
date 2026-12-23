# Zolfy shot search for Volt

This directory contains an isolated port of Zolfy-Botpack's `planners/dashstriker/src/shot.rs` touch search and the minimal RocketSim/FFI scaffolding required to run it.

Included:
- Original Zolfy touch candidate generation, mutation, reachability test, simulation, collision detection, post-contact scoring, and four-control output.
- RocketSim 0.4.3, matching the version declared by Zolfy's planner.
- Volt-side ctypes adapter in `util/zolfy_shot.py`.

Intentionally excluded:
- Zolfy's chain-dash movement planner and its 20,000-entry movement library.
- Zolfy's movement pilot, speedflip logic, boost-pad routing, and teamplay brain.
- Volt's existing `util/rocketsim_planner.py` and all of its current RocketSim integration.

## Build on Windows

From the Python Volt repository root:

```powershell
cargo build --release --manifest-path zolfy_shot/Cargo.toml
```

The DLL is expected at `zolfy_shot/target/release/zolfy_shot.dll`.

RocketSim collision meshes must be present at `collision_meshes/soccar/mesh_0.cmf` relative to the repository root. The user has already confirmed that this mesh exists in their local Python Volt folder; the mesh files are not duplicated in this crate.

## Volt integration

`tools for volt` keeps its existing parser, teamplay decision, intercept selection, and contact geometry. Only selected targeted ground, single-jump, and double-jump shots receive the final-touch adapter. Volt's original routine still owns the approach; once the car is grounded/upright and within Zolfy's strike radius, the adapter runs the original four-tick RocketSim search. The adapter patches the existing routine instance in place, preserving its class name and teamplay/stack identity.

Existing aerial routines, dedicated wall-shot routines, untargeted `find_any_shot`, and the old RocketSim planner are not changed.

## Attribution

Original shot-search implementation: Vermatten, Zolfy-Botpack, `planners/dashstriker/src/shot.rs` (https://github.com/Vermatten/Zolfy-Botpack). Used with permission as confirmed by the project maintainer. The RocketSim dependency is the published MIT-licensed 0.4.3 crate.

## Validation status

No native build or in-game test has been run from this environment. Build and runtime behaviour must be verified locally before treating the port as validated.
