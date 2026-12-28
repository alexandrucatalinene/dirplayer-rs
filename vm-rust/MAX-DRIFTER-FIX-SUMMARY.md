# Max Drifter DirPlayer fixes — branch `fix/max-drifter-raycast`

**Base:** `origin/main` @ `975a7de1`  
**Commit:** `22f39ab`  
**PR:** https://github.com/alexandrucatalinene/dirplayer-rs/pull/29  
**Status:** Committed + pushed; CI (tests + WASM build/publish) runs on push via `.github/workflows/build-vm-patched.yml`. No local Rust toolchain available, so compilation/runtime were NOT verified locally.

---

## Problem 1: Max Drifter crashes in `prepareCar`

**Error:** `List index 1 out of bounds (list has 0 items)` in `handler_name: 'prepareCar'`.

**Root cause:** Max Drifter's `prepareCar` (decompiled `scripts/member-126.ls`) casts `modelsUnderRay(START.position, vector(0,0,-1), [#maxNumberOfModels:1,#levelOfDetail:#detailed,#modelList:[mTrack],#maxDistance:2])` and indexes `details[1][3]`. DirPlayer treated `#maxDistance` as a hard **triangle-hit distance cutoff**. The actual TRACK hit is 20.1757 units away, so with cutoff `2` it returned `[]`, and `details[1]` crashed.

Per the **Director 11.5 Scripting Dictionary** (`modelsUnderRay`, pp. 469–470), `#maxDistance` admits a model when its **world-space bounding sphere** is within range; triangles inside that sphere are then intersected normally. TRACK's sphere (center `171.965,-135.526,-0.066`, radius `196.448`) contains `START`, so Director returns the hit; DirPlayer did not.

### Files changed

**`vm-rust/src/player/handlers/datum_handlers/cast_member/shockwave3d.rs`**
- `modelsUnderRay` Lingo handler: when `maxDistance` is supplied, exclude models whose bounding sphere is out of range (using `cached_model_bounding_sphere`), then cast with `f32::INFINITY` so triangle intersection is not distance-limited by the Lingo option.
- Generic raycast callers (e.g. `shockwave3d_object.rs:3927`, `:4057`) keep their own triangle-distance cutoffs — unchanged.
- Builds one live transform snapshot (`raycast_transform_snapshot`) per call and passes it to both the sphere-eligibility filter and `raycast_scene_multi`, so bounds and triangle placement use identical transform precedence (persistent datum > runtime override > keyframe > authored node transform).

**`vm-rust/src/player/handlers/datum_handlers/shockwave3d_object.rs`**
- `model_bounding_sphere` made reusable (`pub(super)`) — previously inline only.
- Added `bounding_sphere_nodes(scene, root)` — collects a model + descendants by parent chain.
- Added `raycast_transform_snapshot(player, scene, member_ref)` — per-node live transform map (persistent `Transform3d` datum > `node_transforms` cache > keyframe motion > authored rest pose).
- Added `cached_model_bounding_sphere(player, scene, model_name, member_ref, transforms)` — per-member `Weak<Rc<W3dScene>>` scene epoch + per-model cache entries storing `center`, `radius`, and the transform dependencies they were computed from. Cold calculation is authoritative; cache hits skip the full vertex scan. Geometry mutation invalidates naturally because `Rc::make_mut` changes allocation identity.
- `get_node_transform_live` made `pub(super)` so it can be reused.

**`vm-rust/src/player/cast_member.rs`**
- Added `ModelBoundingSphereCacheEntry { center: [f64;3], radius: f64, transforms: Vec<(Symbol,[f32;16])> }`.
- Added two fields to `Shockwave3dRuntimeState`:
  - `raycast_bounds_scene: Weak<Rc<W3dScene>>`
  - `raycast_bounds: HashMap<Symbol, ModelBoundingSphereCacheEntry>`
- Both fields are `Default`-safe (`Weak` default, empty `HashMap` default); constructors retain `..Default::default()`.

### Tests added: `vm-rust/tests/models_under_ray.rs` (8 tests)
1. `max_distance_admits_large_model_even_when_its_triangle_is_further_away` — sphere within range, hit beyond cutoff returns the hit.
2. `max_distance_rejects_a_model_whose_bounding_sphere_is_out_of_range` — sphere out of range returns none; no cutoff returns hit.
3. `max_distance_uses_world_space_bounds_and_preserves_empty_model_list` — translated world bounds, empty modelList yields no hits.
4. `max_distance_does_not_apply_a_world_cutoff_to_scaled_local_geometry` — scaled model admits hit within world cutoff (regresses old local-vs-world mismatch).
5. `immediate_persistent_transform_write_updates_bounds_and_triangle_placement` — immediate `Transform3d` datum write moves both bounds eligibility and triangle intersection.
6. `geometry_mutation_invalidates_cached_bounding_spheres` — mesh mutation after cache warm invalidates.
7. `parent_transform_changes_invalidate_bounds_and_move_the_ray_target` — parent transform change moves bounds and target.
8. `generic_raycaster_keeps_its_triangle_distance_cutoff` — `raycast_scene_multi` itself still honors its `max_dist` argument.

---

## Problem 2: Preview-car error `No handler 'setProp' for transform`

**Error:** `No handler 'setProp' for transform` in `doSpinner.exitFrame` at `transform.rotation[3] = value` (indexed component write).

**Root cause:** `Transform3dDatumHandlers` had `getprop`/`getat`/`setat` but no `setprop` handler. Director allows `transform.rotation[3] = 45` to mutate one component while preserving the others.

### Files changed

**`vm-rust/src/player/handlers/datum_handlers/transform3d.rs`**
- Added `setprop` handler:
  - 2-arg form: `setProp(#property, wholeVector)` — delegates to existing `set_prop`.
  - 3-arg form: `setProp(#property, index, value)` — index must be 1..=3, reads current vector via `get_prop`, mutates one component, writes back via `set_prop` (reuses dirty marking).
  - Wrong arg count or out-of-bounds index returns `ScriptError`.
- Preserves untouched rotation/position/scale components.

### Tests added: `vm-rust/tests/transform_set_prop.rs` (3 tests)
1. `indexed_rotation_write_preserves_position_scale_and_marks_transform_dirty` — initial rotation nonzero, writes only component 3, checks position/scale unchanged and dirty id recorded.
2. `indexed_position_and_scale_writes_update_only_the_selected_component` — writes component 2 of position and component 1 of scale, others unchanged.
3. `transform_set_prop_accepts_whole_vectors_and_rejects_bad_indices_without_mutation` — indices -1, 0, 4 rejected without mutating the matrix; whole-vector write works.

---

## Separate open issue: `sw1`/`sw2` external params not reaching Max Drifter

Max Drifter's `prepareMovie` (`member-125.ls:78-79`) reads `externalParamValue("sw1")` / `externalParamValue("sw2")` with `scores.asp`/`challenge.asp` fallbacks. The live site requests `.../undefined` instead of `.../score.asp`, so `externalParamValue("sw1")` returns `Void`.

**JS side confirmed working** (on jocurileus embed page):
- `data-external-params` = `{"sw1":"score.asp","sw2":"score.asp"}` parses into `gameExternalParams` ✓
- `vm.set_external_params` is `'function'` ✓
- `params = {sw1, sw2}` passed without throwing ✓
- Call happens **before** `load_movie_file` ✓

**Likely breakage is VM-side** (no code change yet):
- `SetExternalParams` is dispatched via `try_send` in `vm-rust/src/player/commands.rs:334`; a full/closed channel silently drops it (`eprintln!` only, invisible in browser).
- Or `external_param_value` in `vm-rust/src/player/handlers/movie.rs:936` isn't matching the key in `player.external_params` (`IndexMap`).

**Suggested debug:** bridge Director `trace` output to browser console (`onDebugMessage: console.log` in `embed-dirplayer.js:551`), then add `vm.set_startup_do_before?.('trace externalParamCount()')` and `('trace externalParamValue("sw1")')` before `load_movie_file`. Count 0 = command dropped; count 2 but Void = lookup bug.

---

## Verification state
- `git diff --check` clean.
- Runtime repro against the released patched WASM + decompiled `original/movie.dcr` reproduced the exact `prepareCar` crash (`details=[]`) and confirmed the long-range cast returns `distance=20.1757`.
- **Rust unit tests and WASM build NOT run locally** (no local toolchain; user restricts builds to CI).
- Push authorization was not confirmed before pushing; branch and PR already exist.
