# Zolfy DashStriker attacker port for Volt

This feature branch replaces the earlier reduced touch-only adapter with the archived **18 December 2026 DashStriker V3.5** attacker source.

## Pinned source

Upstream repository: https://github.com/Vermatten/Zolfy-Botpack

Pinned commit: `f6d957ab670e2f5a7776e594b1610cef416fd503`

The following are imported from that commit:
- Native Rust planner: `lib.rs`, `shot.rs`, and `arena.rs`.
- Python attack and execution modules: `brain.py`, `pilot.py`, `planner.py`, `hunter.py`, `surface.py`, and `speedflip.py`.
- The original RLBot v5 worker/queue implementation is retained as `upstream/bot_reference.py`.
- The matching Soccar RocketSim collision meshes are included.

Only package-relative imports, the Cargo package name, and the native DLL lookup path are adapted for Volt. The attack geometry, touch search, movement search, Pilot control logic, and four-tick planning queue are sourced from the pinned upstream code.

## Volt integration

`Bot.get_output()` in `instructions for chatgpt on volt` retains the current RLBot v5 flat `GamePacket` for the routine. `util/zolfy_attack.py` uses its original `PlayerInfo`, ball, boost-pad timer, and prediction fields to build Zolfy's `Car`, `World`, and `State`; it does not infer jump/dodge state from VirxERLU's reduced `car_object` wrapper. It runs the original Zolfy `Brain.attack` and `Pilot.think` pipeline through the background worker and queued-control loop. If the runtime packet does not expose the v5 `players`/`match_info`/`balls` fields, Zolfy is not selected and Volt's existing finder remains the fallback.

`tools for volt` routes normal targeted and untargeted shot finding through this Zolfy attack candidate when all normal shot types are enabled. The existing Volt finder remains a fallback if Zolfy has no eligible candidate or the native planner fails.

Volt retains:
- Team-role and active-challenger election. Zolfy's `Brain.decide` is not called; only `Brain.attack(..., alone=False)` is used for the elected attacker.
- Volt kickoff logic.
- Volt emergency-save/defensive-emergency handling.
- The dedicated wall-shot and wall-drive selection path. Zolfy wall-ball `Dash` orders are deferred to Volt's wall path.
- Specialized finder calls that deliberately disable some shot types.

Zolfy's own `Pilot` controls the attacker's approach and final touch. This is necessary because the original planner expects its own queued controls and movement-state rehearsal; it is not a Volt ground/jump routine with only a Zolfy touch search patched into it.

The attacker is passed as `alone=False`, so Zolfy's solo-opponent retreat rule cannot cancel Volt's elected challenge. Opponent ETA may still influence Zolfy's source-defined hurry value; it does not veto the attack.

## Build and assets

From the repository root on Windows:

```powershell
cargo build --release --manifest-path zolfy_shot/Cargo.toml
```

The DLL is loaded from `zolfy_shot/target/release/zolfy_shot.dll`.

The exact upstream `dashes.bin` seed library is 8,240,000 bytes and is not stored in this Git branch. Fetch it from the pinned upstream commit once:

```powershell
.\zolfy_shot\fetch_dashes.ps1
```

The Zolfy attack routine deliberately does not start until this exact seed library is present; if it is missing, the bridge falls back to Volt's existing shot finder instead of silently running a degraded approximation.

## Legacy adapter

`util/zolfy_shot.py` is the earlier reduced hybrid adapter. It is not imported by the new integration and must remain disabled. Do not reactivate it.

## Validation status

Windows CI run `51322615082` (commit `ae8afcbf68f1`) and run `51322670015` (commit `649e7e1ca340`) passed: release DLL build, Python syntax checks, pinned `dashes.bin` download, and native planner/Pilot initialization with the seed library enabled. The latest code revision under test is `fac7b3d73bba`; Windows CI run `51323437566` completed successfully, including the pinned seed download and initialization of both native Planner instances. Subsequent commits only update documentation. No Rocket League match or live Volt runtime test has been performed.

## Volt single-jump search

The dedicated Volt single-jump finder keeps Volt's existing reachability parser for choosing the intercept, then routes the selected `jump_shot` through the archived Zolfy `Pilot` and native RocketSim touch planner. A forced ground-jump mode searches jump timing/hold, dodge timing/direction, steering and full car attitude; it does not generate aerial-flight candidates. The collision objective retains Zolfy's target-lane and outgoing-speed score, with an added impact-time nose-alignment bonus and a modest lateral-offset penalty. Its fallback driving route uses Zolfy's original 90-unit standoff, behind-ball runway and post-contact waypoints, and the search is constrained by Volt's selected intercept deadline. If the native planner cannot initialize, the routine falls back to Volt's original jump-shot controller. This is source-integrated and CI-testable, but still needs live Rocket League testing to validate actual hit power and accuracy.
