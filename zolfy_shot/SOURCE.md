# Zolfy source snapshot

Source of truth: `Vermatten/Zolfy-Botpack` commit `f6d957ab670e2f5a7776e594b1610cef416fd503` (the archived 18 December 2026 DashStriker V3.5 attacker).

The Rust planner and Python modules here are copied from that immutable commit. Only package-relative Python imports, the native library filename, and Cargo package name are adapted for Volt. The planner algorithms and bot logic have not been rewritten in this snapshot.

`bot_reference.py` preserves the original RLBot v5 worker/queue implementation for the Volt integration. This snapshot is not yet connected to Volt's live shot path.
