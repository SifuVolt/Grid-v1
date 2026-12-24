# Zolfy movement and shot planner port for Volt

This branch ports the current Zolfy DashStriker movement planner into Volt while keeping Volt's RLBot/VirxERLU host and protected routines.

## Exact upstream source

Repository: https://github.com/Vermatten/Zolfy-Botpack

Inspected and pinned upstream commit: `7bd475996c9f4d44bc1d71893c4e8037c54f5dd8`

The source files were compared against that commit:

- `Zolfy/rlbot/bot.py` is retained as `zolfy_shot/upstream/bot_reference.py`; only package-relative imports differ.
- `brain.py`, `pilot.py`, `planner.py`, `hunter.py`, `surface.py`, `speedflip.py`, and `recorder.py` are copied from the same Zolfy source. Differences are limited to package-relative imports and the Volt native-DLL lookup path in `planner.py`.
- `planners/dashstriker/src/lib.rs`, `shot.rs`, and `arena.rs` are copied byte-for-byte into `zolfy_shot/src/`.
- The Cargo package and output DLL are named `zolfy_shot` so Volt can load `zolfy_shot.dll`; the RocketSim dependency remains version `0.4.3`.
- The 16 Soccar collision meshes match the upstream files. The `dashes.bin` seed library is 8,240,000 bytes and has the same Git blob SHA as the current upstream file: `c8db40a56a7949f171516856b5dbd434f9a748e4`.

## How the movement loop works

The source bot plans a block of four controls at a time. Its background worker uses the current world and already-queued controls; the Brain chooses the next order, the Pilot turns that order into controls, and the native Planner searches and rehearses candidate movement sequences.

Volt now uses one shared `_zolfy_runner` for ordinary navigation and the Zolfy attack routine. That means one Brain, one Pilot, one native Planner, one worker, and one queued-control timeline rather than two competing movement pilots.

For ordinary ground navigation:

1. Volt's routine stack decides whether ordinary movement is currently allowed to own the controller. The captured Volt target is only an owner/eligibility signal; it is not passed to the Zolfy planner as a destination.
2. On each four-tick planning block, the runner calls the original `Brain.decide(world)`. Zolfy selects the order and actual destination from the full world state.
3. An in-progress Zolfy flight uses `Brain.follow`, matching the source bot.
4. `Pilot.think` dispatches the order. `Pilot.dash` calls the native `Planner.plan`, which searches hop/dodge/drive/landing sequences using RocketSim and the saved `dashes.bin` plans.
5. The original queued-control, frame-gap, latency measurement, guard, and four-tick worker flow is retained in the Volt bridge.

The native planner is not a hand-written dash controller. It mutates and evaluates ten four-tick segments, uses warm-start plans from `dashes.bin`, simulates candidate sequences in RocketSim, and returns the next four controls. The Python Pilot handles order dispatch, turns, hop/dodge sequencing, wall surfaces, landing, aerials, and touch execution.

## Volt-specific substitutions and boundaries

- Volt's active routine/role gate determines when ordinary Zolfy navigation can take over. When it does, Zolfy's own `Brain.decide` chooses the movement order and destination; it is not constrained to the Volt routine's captured point.
- If Volt has already elected an attacker and pushed the dedicated `zolfy_attack` routine, the shared runner uses Zolfy's source `Brain.attack(me, world, alone=False)` for that attack. This is the deliberate substitute for Zolfy's own team-ranking call at that point: Volt has already made the attacker election. The same Pilot and queued controls continue across the handoff.
- Volt's kickoff, emergency-save, emergency-clear, wall-shot/wall-drive selection, and other protected special routines remain Volt-owned and are not overwritten by ordinary navigation.
- This is a faithful port of Zolfy's movement decision and execution machinery within Volt's existing host, not a replacement of every Volt behaviour with the complete standalone DashStriker bot. In particular, Volt still controls when the movement layer is eligible and retains its existing attacker election.

## Build and assets

From the repository root on Windows:

```powershell
cargo build --release --manifest-path zolfy_shot/Cargo.toml
.\zolfy_shot\fetch_dashes.ps1
```

The DLL is loaded from `zolfy_shot/target/release/zolfy_shot.dll`. The seed library is downloaded from the pinned upstream commit and checked for its expected size. The runner refuses to initialize without it.

## Validation

The Windows CI workflow compiles the native planner, checks Python syntax, downloads the seed library, runs the Dash/Pilot regression tests, and smoke-tests both native Planner instances. A passing CI run validates source/build/initialization and the deterministic native tests; it does not establish in-match dash frequency, smoothness, or teamplay quality. A Rocket League match test is still required.
