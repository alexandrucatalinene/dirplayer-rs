# Havok: dynamic collision work after terrain support

Goal: match Director playback, not just a plausible physical simulation. Keep the two stages below independently reviewable. The entry points are in `vm-rust/src/player/handlers/datum_handlers/cast_member/havok_physics.rs` unless noted. Capture a failing movie trace or native fixture before changing a path.

## Stage 3 — moving bodies against moving bodies

- Start at `detect_body_body_collisions`, `detect_all_collisions` and the relocation check. The pair path tests world-axis overlap, picks the least overlap and uses the midpoint. It excludes driven bodies and is gated by the passive scene check. Inventory pinned, asleep, disabled pairs, script-driven objects and scenes without static meshes before changing eligibility. Keep relocation queries side-effect free.
- Separate conservative world bounds from contact generation. Transform local shapes by the current pose, preserving offsets and scale exactly once. Keep the broad phase cheap. Start with sphere pairs and sphere/box, then oriented boxes (SAT on face and nondegenerate edge cross axes, clip faces for contacts). For arbitrary convex shapes evaluate GJK distance and EPA penetration with bounded iterations and degenerate fallbacks. Do not treat concave track meshes as convex bodies.
- Preserve normal direction, contact points, body ordering and relative speed for `havok.rs::step_with_callbacks`. Compare both body orders, rotated boxes whose AABBs overlap but whose shapes do not, off-centre glancing hits, separation and recontact, unequal masses, repeated stacking, disabled pairs and sleeping/wake transitions. Include `attemptMoveTo` and body deletion/reindexing.

## Stage 4 — solver and time integration

- Trace `step_native` → `step_single` → `resolve_contacts` → `resolve_single_contact` / `apply_impulse_pair`. A rejected step currently halves the whole scene interval; accepting a smaller interval can leave elapsed time unintegrated. Measure a free body's travel next to a colliding pair. Account for the full interval without double-applying forces or callbacks. Audit rollback of cached constraints as well as pose and velocity.
- Compare center-of-mass lever arms, world inverse inertia, normal and tangent effective masses, restitution thresholds, friction limits, driving impulses and positional correction. Measure energy before and after isolated collisions with gravity, scripted impulses and damping controlled. Test an off-centre spin, rolling versus sliding, stacks at rest and sustained contact on a slope. Do not remove angular damping or relax vehicle friction filters without cross-movie evidence.
- Add swept tests for fast bodies vs thin surfaces. Bound iterations and measure frame cost on large terrain. Retain the outer-step contact lifetime: a real early substep hit survives later empty substeps, but never repeats in an empty next step.

## Verification for each stage

Run native tests (`cargo test --manifest-path vm-rust/Cargo.toml -- --skip e2e`) and replay the matching JS/WASM artifact from `build-vm-patched.yml`. Compare wall-clock time, simulated time, body pose/velocity, contacts and callback counts with identical input. Check Max Drifter (loader, steering, wall recovery and flying cone), SuperSonic (ramps and overhead scenery), Final Drive (suspension), Age of Speed (loops) and a passive stack scene. Record untested cases explicitly. Max Drifter intentionally gives the cone 1.6 times the car's horizontal velocity; a sudden increase in height while vertical velocity is negative indicates a position correction, not necessarily an impulse.
