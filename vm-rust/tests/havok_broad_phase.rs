#![cfg(not(target_arch = "wasm32"))]

use vm_rust::player::{
    cast_member::{HavokPhysicsState, HavokRigidBody},
    handlers::datum_handlers::cast_member::havok_physics::{body_blocked_at, step_native},
    symbols::builtin::BuiltInSymbol,
};
#[test]
fn sparse_scene_preserves_pair_order_and_probe_isolation() {
    for axis in 0..3 {
        let mut state = HavokPhysicsState {
            gravity: [0.0; 3], tolerance: 0.0, use_ground_constraint: false, ..Default::default()
        };
        for i in 0..2048 {
            let name = if i == 0 { BuiltInSymbol::Model } else { BuiltInSymbol::Ground };
            let mut b = HavokRigidBody::new_movable(name.into(), 1.0, true);
            b.sphere_radius = Some(1.0);
            b.position[axis] = ((i * 257) % 2048) as f64 * 4.0;
            state.rigid_bodies.push(b);
        }
        state.rigid_bodies[2047].position[axis] = -1.5;
        step_native(&mut state, 0.01, 1);
        assert_eq!(state.collision_list_cache.len(), 1);
        let hit = &state.collision_list_cache[0];
        assert_eq!(hit.body_a, state.rigid_bodies[0].name);
        assert_eq!(hit.normal[axis], 1.0);
        for _ in 0..5 {
            step_native(&mut state, 0.01, 1);
            assert!(state.collision_list_cache.is_empty());
            let before = state.rigid_bodies[1].position;
            let target = state.rigid_bodies[500].position;
            assert!(body_blocked_at(&mut state, 1, target, [1.,0.,0.,0.]));
            assert_eq!(state.rigid_bodies[1].position, before);
        }
    }
}
