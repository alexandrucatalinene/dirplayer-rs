#![cfg(not(target_arch = "wasm32"))]

use vm_rust::player::{
    cast_member::{HavokPhysicsState, HavokRigidBody, RestingContact},
    handlers::datum_handlers::cast_member::havok_physics::{CollisionMesh, step_native},
    symbols::builtin::BuiltInSymbol,
};

fn chassis_on_track(received_force: bool, height: f64) -> HavokPhysicsState {
    let track = BuiltInSymbol::Ground.into();
    let mut mesh = CollisionMesh {
        name: track,
        vertices: vec![[-20.0, -20.0, 0.0], [20.0, -20.0, 0.0], [0.0, 20.0, 0.0]],
        triangles: vec![[0, 1, 2]],
        aabb_min: [0.0; 3],
        aabb_max: [0.0; 3],
        body_index: Some(0),
        lifetime_body_index: None,
    };
    mesh.compute_aabb();
    let mut floor = HavokRigidBody::new_fixed(track, false);
    floor.restitution = 0.0;
    let mut chassis = HavokRigidBody::new_movable(BuiltInSymbol::Model.into(), 5000.0, true);
    chassis.position[2] = height;
    chassis.driven = true;
    chassis.received_force = received_force;
    chassis.friction = 0.0;
    chassis.restitution = 0.0;
    chassis.inertia_half_extents = [1.5, 3.2, 0.31];
    for x in [-1.5, 1.5] {
        for y in [-3.2, 3.2] {
            for z in [-0.15, 0.47] {
                chassis.collision_hull_local.push([x, y, z]);
            }
        }
    }
    HavokPhysicsState {
        gravity: [0.0, 0.0, -90.81],
        tolerance: 0.3,
        rigid_bodies: vec![floor, chassis],
        collision_meshes: vec![mesh],
        ..Default::default()
    }
}

#[test]
fn chassis_can_descend_into_suspension_range_before_the_first_force() {
    let mut state = chassis_on_track(false, 5.0);
    let mesh = &mut state.collision_meshes[0];
    mesh.vertices = vec![[-0.4, -0.5, 0.0], [0.0, 0.5, 0.0], [0.4, -0.5, 0.0]];
    mesh.compute_aabb();
    for _ in 0..45 {
        step_native(&mut state, 0.0254, 5);
    }
    let height = state.rigid_bodies[1].position[2];
    assert!((0.15..1.74).contains(&height), "chassis height: {height}");
}

#[test]
fn low_speed_hull_contacts_do_not_snap_to_the_longest_half_extent() {
    let mut state = chassis_on_track(true, 0.44);
    for _ in 0..8 {
        step_native(&mut state, 0.0254, 5);
    }
    let height = state.rigid_bodies[1].position[2];
    assert!((0.4..0.5).contains(&height), "chassis height: {height}");
}

#[test]
fn stale_spherical_support_is_discarded_when_a_hull_becomes_driven() {
    let mut state = chassis_on_track(false, 3.5);
    let chassis = &mut state.rigid_bodies[1];
    chassis.driven = false;
    chassis.resting_normal = Some(RestingContact {
        owner: None,
        face: None,
        normal: [0.0, 0.0, 1.0],
        plane_point: [0.0; 3],
        ground_friction: 0.0,
        aabb_min: [-20.0, -20.0, 0.0],
        aabb_max: [20.0, 20.0, 0.0],
    });
    chassis.received_force = true;
    step_native(&mut state, 0.0254, 5);
    let chassis = &state.rigid_bodies[1];
    assert!(chassis.resting_normal.is_none());
    assert!(chassis.position[2] < 3.5);
}

#[test]
fn a_contact_is_not_reported_again_after_the_chassis_moves_away() {
    let mut state = chassis_on_track(true, 0.44);
    state.rigid_bodies[1].linear_velocity[2] = -12.0;
    step_native(&mut state, 0.0254, 1);
    assert!(!state.collision_list_cache.is_empty());

    state.rigid_bodies[1].position[2] = 10.0;
    step_native(&mut state, 0.0254, 5);
    assert!(state.collision_list_cache.is_empty());

    state.rigid_bodies[1].position[2] = 0.44;
    state.rigid_bodies[1].linear_velocity[2] = -12.0;
    step_native(&mut state, 0.0254, 5);
    assert!(!state.collision_list_cache.is_empty());
}

#[test]
fn small_box_falls_without_being_lifted_to_vehicle_height() {
    let mut state = chassis_on_track(false, 2.0);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.is_box = true;
    body.inertia_half_extents = [0.3, 0.3, 0.5];
    body.linear_velocity[2] = -1.0;

    step_native(&mut state, 0.0254, 5);
    let height = state.rigid_bodies[1].position[2];
    assert!((1.9..2.0).contains(&height), "box height: {height}");
}

#[test]
fn flat_ground_uses_rotated_box_support_and_preserves_unknown_clearance() {
    let mut state = HavokPhysicsState {
        ground_z: 0.0,
        ground_body_half_z: 4.0,
        gravity: [0.0; 3],
        ..Default::default()
    };
    let s = std::f64::consts::FRAC_1_SQRT_2;
    for rotation in [[1.0, 0.0, 0.0, 0.0], [s, 0.0, s, 0.0]] {
        let mut body = HavokRigidBody::new_movable(BuiltInSymbol::Model.into(), 1.0, true);
        body.is_box = true;
        body.orientation = rotation;
        body.inertia_half_extents = [6.0, 1.0, 0.5];
        body.position[0] = 30.0 * (state.rigid_bodies.len() + 1) as f64;
        state.rigid_bodies.push(body);
    }
    state.rigid_bodies.push(HavokRigidBody::new_movable(BuiltInSymbol::RigidBody.into(), 1.0, true));
    step_native(&mut state, 0.01, 1);
    assert_eq!(state.rigid_bodies[0].position[2], 0.5);
    assert!((state.rigid_bodies[1].position[2] - 6.0).abs() < 1e-8);
    assert_eq!(state.rigid_bodies[2].position[2], 4.0);
}

#[test]
fn box_uses_the_same_support_on_impact_and_while_sliding() {
    let mut state = chassis_on_track(false, 0.75);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.is_box = true;
    body.inertia_half_extents = [2.0, 1.0, 0.5];
    body.linear_velocity[0] = 3.0;
    for _ in 0..3 {
        step_native(&mut state, 0.01, 1);
        let body = &state.rigid_bodies[1];
        assert!((body.position[2] - 0.8).abs() < 1e-6);
        assert_eq!(body.angular_velocity, [0.0; 3]);
    }
}

#[test]
fn a_box_sliding_on_a_floor_can_still_hit_a_wall() {
    let mut state = chassis_on_track(false, 0.75);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.is_box = true;
    body.inertia_half_extents = [0.5; 3];
    body.linear_velocity[0] = 3.0;
    let mesh = &mut state.collision_meshes[0];
    mesh.vertices.extend([[1.0, -5.0, -5.0], [1.0, 5.0, -5.0], [1.0, 0.0, 5.0]]);
    mesh.triangles.push([3, 4, 5]);
    mesh.compute_aabb();
    step_native(&mut state, 0.01, 1);
    assert!(state.rigid_bodies[1].resting_normal.is_some());
    for _ in 0..10 {
        step_native(&mut state, 0.01, 1);
    }
    let body = &state.rigid_bodies[1];
    assert!((body.position[0] - 0.2).abs() < 1e-6);
    assert!((body.position[2] - 0.8).abs() < 1e-6);
}

fn sphere_on_track(height: f64) -> HavokPhysicsState {
    let mut state = chassis_on_track(false, height);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.sphere_radius = Some(0.5);
    state
}

#[test]
fn a_fast_sphere_stays_on_its_approach_side_of_a_thin_floor() {
    for side in [-1.0, 1.0] {
        let mut state = sphere_on_track(side);
        state.rigid_bodies[1].linear_velocity[2] = -110.0 * side;
        step_native(&mut state, 0.01, 1);
        let body = &state.rigid_bodies[1];
        assert!((body.position[2] - 0.8 * side).abs() < 1e-6);
        assert!(body.linear_velocity[2] * side >= -1e-6);
    }
}

#[test]
fn rotated_hulls_follow_the_rendered_mass_pivot() {
    for forced in [false, true] {
        let mut state = chassis_on_track(forced, 0.95);
        let body = &mut state.rigid_bodies[1];
        body.center_of_mass[2] = -0.1;
        body.orientation = [0.0, 1.0, 0.0, 0.0];
        step_native(&mut state, 0.01, 1);
        assert!((state.rigid_bodies[1].position[2] - 0.97).abs() < 1e-6);
    }
}

#[test]
fn a_hard_hull_impact_does_not_consume_another_bodys_time_or_force() {
    let mut s = chassis_on_track(true, 0.6);
    s.rigid_bodies[1].linear_velocity[2] = -30.0;
    let mut free = HavokRigidBody::new_movable(BuiltInSymbol::RigidBody.into(), 2.0, true);
    free.position[2] = 100.0;
    free.linear_velocity[0] = 5.0;
    free.step_force[0] = 8.0;
    s.rigid_bodies.push(free);
    step_native(&mut s, 0.01, 1);
    assert!(!s.collision_list_cache.is_empty());
    assert!((s.rigid_bodies[2].position[0] - 0.05).abs() < 1e-8);
    assert!((s.rigid_bodies[2].linear_velocity[0] - 5.04).abs() < 1e-8);
    assert!((s.rigid_bodies[2].linear_velocity[2] + 0.9081).abs() < 1e-8);
}

#[test]
fn fast_shapes_cannot_skip_a_thin_surface_in_either_direction() {
    for kind in 0..3 {
        for side in [-1.0, 1.0] {
            let mut s = chassis_on_track(false, 5.0 * side);
            s.gravity = [0.0; 3];
            let b = &mut s.rigid_bodies[1];
            if kind == 0 { b.sphere_radius = Some(0.5); }
            if kind == 1 { b.is_box = true; }
            b.linear_velocity[2] = -1000.0 * side;
            step_native(&mut s, 0.01, 1);
            assert_eq!(s.collision_list_cache.len(), 1, "kind {kind} side {side}");
            assert!(s.rigid_bodies[1].position[2] * side > 0.0);
            assert!(s.rigid_bodies[1].linear_velocity[2] * side >= -1e-6);
            assert!(s.collision_list_cache[0].normal[2] * side > 0.99);
        }
    }
}

#[test]
fn a_sweep_misses_empty_space_and_hits_the_nearest_face_first() {
    let mut s = sphere_on_track(5.0);
    s.gravity = [0.0; 3];
    let mesh = &mut s.collision_meshes[0];
    mesh.vertices.extend([[-20., -20., 2.], [20., -20., 2.], [0., 20., 2.]]);
    mesh.triangles.push([3, 5, 4]);
    mesh.compute_aabb();
    s.rigid_bodies[1].position[0] = 18.0;
    s.rigid_bodies[1].linear_velocity[2] = -1000.0;
    step_native(&mut s, 0.01, 1);
    assert!(s.collision_list_cache.is_empty());
    s.rigid_bodies[1].position = [0., 0., 5.];
    step_native(&mut s, 0.01, 1);
    assert!((s.rigid_bodies[1].position[2] - 2.8).abs() < 1e-5);
    assert_eq!(s.collision_list_cache.len(), 1);
}

#[test]
fn frictionless_spheres_do_not_gain_rotation_from_a_cached_plane() {
    let mut s = sphere_on_track(0.75);
    s.rigid_bodies[1].linear_velocity[0] = 3.0;
    for _ in 0..5 { step_native(&mut s, 0.01, 1); }
    let b = &s.rigid_bodies[1];
    assert!((b.linear_velocity[0] - 3.0).abs() < 1e-8);
    assert!(b.angular_velocity[1].abs() < 1e-8);
}

#[test]
fn a_disabled_floor_releases_cached_support_and_does_not_catch_a_sweep() {
    let mut s = sphere_on_track(0.75);
    step_native(&mut s, 0.01, 1);
    s.disabled_collision_pairs.push((s.rigid_bodies[1].name, s.rigid_bodies[0].name));
    s.rigid_bodies[1].linear_velocity[2] = -1.0;
    step_native(&mut s, 0.01, 1);
    assert!(s.rigid_bodies[1].position[2] < 0.8);
    s.rigid_bodies[1].linear_velocity[2] = -1000.0;
    step_native(&mut s, 0.01, 1);
    assert!(s.rigid_bodies[1].position[2] < -5.0);
    assert!(s.collision_list_cache.is_empty());
}

#[test]
fn a_sphere_keeps_support_while_rolling_down_a_slope() {
    let mut s = sphere_on_track(0.75);
    s.gravity[2] = -10.0;
    for v in &mut s.collision_meshes[0].vertices { v[2] = 0.2 * v[0]; }
    s.collision_meshes[0].compute_aabb();
    s.rigid_bodies[0].friction = 1.0;
    let b = &mut s.rigid_bodies[1];
    b.friction = 0.5;
    b.inverse_inertia_tensor = [0.002,0.,0., 0.,0.002,0., 0.,0.,0.002];
    for _ in 0..100 { step_native(&mut s, 0.01, 1); }
    let b = &s.rigid_bodies[1];
    assert!(b.position[0] < -0.1 && b.angular_velocity[1] < 0.0);
    assert!(((b.position[2] - 0.2 * b.position[0]) / 1.04_f64.sqrt() - 0.8).abs() < 1e-5);
}

#[test]
fn a_meshless_box_stack_settles_without_gaining_height() {
    let mut s = HavokPhysicsState { gravity: [0.,0.,-10.], ground_z: 0.0, scale: 1.0, ..Default::default() };
    for (i, name) in [BuiltInSymbol::Ground, BuiltInSymbol::Model, BuiltInSymbol::RigidBody].into_iter().enumerate() {
        let mut b = HavokRigidBody::new_movable(name.into(), 1.0, true);
        b.position[2] = 0.5 + i as f64;
        b.is_box = true;
        b.inertia_half_extents = [0.5; 3];
        s.rigid_bodies.push(b);
    }
    for _ in 0..240 { step_native(&mut s, 0.01, 2); }
    for (i, b) in s.rigid_bodies.iter().enumerate() {
        assert!((b.position[2] - 0.5 - i as f64).abs() < 0.03);
        assert!(b.linear_velocity[2].abs() < 0.1);
    }
}

#[test]
fn relocation_of_a_sleeping_body_checks_terrain_without_waking_it() {
    use vm_rust::player::handlers::datum_handlers::cast_member::havok_physics::body_blocked_at;
    let mut s = sphere_on_track(10.0);
    s.rigid_bodies[1].active = false;
    let q = s.rigid_bodies[1].orientation;
    assert!(body_blocked_at(&mut s, 1, [0., 0., 0.2], q));
    assert!(!s.rigid_bodies[1].active);
    assert_eq!(s.rigid_bodies[1].position[2], 10.0);
}

#[test]
fn a_translated_hull_crosses_terrain_even_if_its_model_origin_does_not() {
    let mut s = chassis_on_track(true, 15.0);
    s.gravity = [0.; 3];
    let b = &mut s.rigid_bodies[1];
    for v in &mut b.collision_hull_local { v[2] -= 10.0; }
    b.center_of_mass[2] = -10.0;
    b.linear_velocity[2] = -1000.0;
    step_native(&mut s, 0.01, 1);
    assert!(s.rigid_bodies[1].position[2] > 10.0);
    assert_eq!(s.collision_list_cache.len(), 1);
    assert!(s.collision_list_cache[0].normal[2] > 0.99);
}

#[test]
fn upward_velocity_releases_a_cached_floor() {
    let mut state = sphere_on_track(0.75);
    step_native(&mut state, 0.01, 1);
    assert!(state.rigid_bodies[1].resting_normal.is_some());
    state.rigid_bodies[1].linear_velocity[2] = 20.0;
    step_native(&mut state, 0.01, 1);
    let body = &state.rigid_bodies[1];
    assert!(body.resting_normal.is_none());
    assert!((body.position[2] - 1.0).abs() < 1e-6);
}

#[test]
fn flat_ground_does_not_cancel_a_primitive_launch() {
    let mut state = sphere_on_track(0.5);
    state.collision_meshes.clear();
    state.ground_z = 0.0;
    state.rigid_bodies[1].linear_velocity[2] = 20.0;
    step_native(&mut state, 0.01, 1);
    assert!((state.rigid_bodies[1].position[2] - 0.7).abs() < 1e-6);
    assert!(state.rigid_bodies[1].linear_velocity[2] > 0.0);
}

#[test]
fn an_unowned_floor_still_supports_frictional_props() {
    let mut state = sphere_on_track(0.75);
    state.collision_meshes[0].body_index = None;
    state.rigid_bodies[1].friction = 0.5;
    step_native(&mut state, 0.01, 1);
    assert!((state.rigid_bodies[1].position[2] - 0.8).abs() < 1e-6);
}

#[test]
fn a_sphere_leaving_the_triangle_does_not_rest_on_empty_space() {
    let mut state = sphere_on_track(0.1);
    let body = &mut state.rigid_bodies[1];
    body.driven = false;
    body.position[0] = 10.6;
    body.linear_velocity[0] = 5.0;
    for _ in 0..40 {
        step_native(&mut state, 0.01, 1);
    }
    let body = &state.rigid_bodies[1];
    assert!(body.position[2] < 0.0);
    assert!(body.resting_normal.is_none());
}

#[test]
fn invalid_indices_do_not_hide_valid_floor_faces() {
    let mut state = sphere_on_track(0.75);
    state.collision_meshes[0].triangles.insert(0, [0, 1, u32::MAX]);
    step_native(&mut state, 0.01, 1);
    assert!((state.rigid_bodies[1].position[2] - 0.8).abs() < 1e-6);
}

#[test]
fn offset_sphere_uses_its_radius_instead_of_the_inertia_bounds() {
    let mut state = chassis_on_track(false, 0.4);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.sphere_radius = Some(0.5);
    body.primitive_center[2] = 0.25;
    for _ in 0..3 {
        step_native(&mut state, 0.01, 1);
        assert!((state.rigid_bodies[1].position[2] - 0.55).abs() < 1e-6);
    }
}

#[test]
fn passive_hull_uses_its_vertices_without_a_script_force() {
    let mut state = chassis_on_track(false, 0.44);
    state.rigid_bodies[1].driven = false;
    step_native(&mut state, 0.01, 1);
    assert!((state.rigid_bodies[1].position[2] - 0.45).abs() < 1e-6);
}

#[test]
fn a_fast_box_contact_does_not_consume_another_bodys_time() {
    let mut state = chassis_on_track(false, 0.81);
    let body = &mut state.rigid_bodies[1];
    body.collision_hull_local.clear();
    body.is_box = true;
    body.inertia_half_extents = [0.5; 3];
    body.linear_velocity[2] = -30.0;
    let mut free = HavokRigidBody::new_movable(BuiltInSymbol::RigidBody.into(), 1.0, false);
    free.position = [0.0, 100.0, 100.0];
    free.linear_velocity[0] = 4.0;
    state.rigid_bodies.push(free);

    step_native(&mut state, 0.005, 1);
    assert!(!state.collision_list_cache.is_empty());
    assert!((state.rigid_bodies[1].position[2] - 0.8).abs() < 1e-6);
    assert!((state.rigid_bodies[2].position[0] - 0.02).abs() < 1e-6);
}

#[test]
fn resting_hull_does_not_shorten_the_step_for_a_free_body() {
    let mut state = chassis_on_track(false, 0.45);
    let mut free = HavokRigidBody::new_movable(BuiltInSymbol::RigidBody.into(), 1.0, false);
    free.position = [0.0, 100.0, 100.0];
    free.linear_velocity[0] = 4.0;
    state.rigid_bodies.push(free);
    step_native(&mut state, 0.025, 5);
    let distance = state.rigid_bodies[2].position[0];
    assert!((distance - 0.1).abs() < 1e-6, "free body traveled {distance}");
}
