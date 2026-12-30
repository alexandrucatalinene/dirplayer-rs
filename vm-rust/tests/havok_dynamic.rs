#![cfg(not(target_arch = "wasm32"))]

use vm_rust::player::{
    cast_member::{HavokPhysicsState, HavokRigidBody},
    handlers::datum_handlers::cast_member::havok_physics::{body_blocked_at, step_native},
    symbols::builtin::BuiltInSymbol,
};

fn pair(x: f64) -> HavokPhysicsState {
    let mut a = HavokRigidBody::new_movable(BuiltInSymbol::Model.into(), 1.0, true);
    let mut b = HavokRigidBody::new_movable(BuiltInSymbol::Ground.into(), 2.0, true);
    b.position[0] = x;
    for body in [&mut a, &mut b] {
        body.sphere_radius = Some(1.0);
        body.inertia_half_extents = [1.0; 3];
        body.friction = 0.0;
        body.restitution = 0.0;
    }
    HavokPhysicsState {
        gravity: [0.0; 3], tolerance: 0.0, use_ground_constraint: false,
        rigid_bodies: vec![a, b], ..Default::default()
    }
}

#[test]
fn exact_touch_wakes_a_sleeping_target_only_for_a_closing_impact() {
    for sphere in [true, false] {
        let mut s = pair(2.5);
        if !sphere {
            for b in &mut s.rigid_bodies {
                b.sphere_radius = None;
                b.is_box = true;
            }
        }
        s.rigid_bodies[0].linear_velocity[0] = 4.0;
        s.rigid_bodies[1].active = false;
        s.rigid_bodies[1].sleep_countdown = 0.0;
        step_native(&mut s, 0.125, 1);
        assert!(s.rigid_bodies[1].active, "sphere: {sphere}");
        assert!((s.rigid_bodies[1].linear_velocity[0] - 4.0 / 3.0).abs() < 1e-8);
        assert_eq!(s.collision_list_cache.len(), 1);
        s.rigid_bodies[0].linear_velocity = [0.; 3];
        s.rigid_bodies[1].linear_velocity = [0.; 3];
        s.rigid_bodies[1].active = false;
        step_native(&mut s, 0.01, 1);
        assert!(!s.rigid_bodies[1].active);
        assert!(s.collision_list_cache.is_empty());
    }
}

#[test]
fn separating_overlap_does_not_report_an_incoming_impact() {
    let mut s = pair(1.5);
    s.rigid_bodies[0].linear_velocity[0] = -3.0;
    step_native(&mut s, 0.01, 1);
    assert_eq!(s.collision_list_cache[0].normal_rel_vel, 0.0);
    assert_eq!(s.rigid_bodies[0].linear_velocity[0], -3.0);
}

#[test]
fn spheres_without_scenery_exchange_momentum_and_wake() {
    for reverse in [false, true] {
        let mut s = pair(2.1);
        s.rigid_bodies[0].linear_velocity[0] = 3.0;
        s.rigid_bodies[1].active = false;
        if reverse { s.rigid_bodies.reverse(); }
        step_native(&mut s, 0.05, 1);
        assert_eq!(s.collision_list_cache.len(), 1);
        let hit = &s.collision_list_cache[0];
        assert_eq!(hit.body_a, s.rigid_bodies[0].name);
        assert_eq!(hit.normal[0], if reverse { 1.0 } else { -1.0 });
        assert!((hit.normal_rel_vel - 3.0).abs() < 1e-8);
        assert!((hit.point[0] - 1.125).abs() < 1e-8);
        for b in &s.rigid_bodies {
            assert!(b.active && (b.linear_velocity[0] - 1.0).abs() < 1e-8);
        }
        s.rigid_bodies[0].position[0] = 10.0;
        step_native(&mut s, 0.01, 1);
        assert!(s.collision_list_cache.is_empty());
        s.rigid_bodies[0].position[0] = s.rigid_bodies[1].position[0] + 1.9;
        step_native(&mut s, 0.01, 1);
        assert_eq!(s.collision_list_cache.len(), 1);
    }
}

#[test]
fn relocation_uses_round_corners_and_respects_disabled_pairs() {
    let mut s = pair(0.0);
    s.rigid_bodies[1].is_box = true;
    s.rigid_bodies[1].sphere_radius = None;
    let q = s.rigid_bodies[0].orientation;
    assert!(!body_blocked_at(&mut s, 0, [1.8, 1.8, 0.0], q));
    assert!(body_blocked_at(&mut s, 0, [1.6, 1.6, 0.0], q));
    s.disabled_collision_pairs.push((s.rigid_bodies[1].name, s.rigid_bodies[0].name));
    assert!(!body_blocked_at(&mut s, 0, [1.6, 1.6, 0.0], q));
    assert_eq!(s.rigid_bodies[0].position, [0.0; 3]);
    step_native(&mut s, 0.01, 1);
    assert!(s.collision_list_cache.is_empty());
}

#[test]
fn parallel_diagonal_boxes_use_clipped_faces_not_world_bounds() {
    let mut s = pair(0.0);
    let angle = std::f64::consts::FRAC_PI_8;
    for b in &mut s.rigid_bodies {
        b.is_box = true;
        b.sphere_radius = None;
        b.inertia_half_extents = [3.0, 0.2, 0.2];
        b.orientation = [angle.cos(), 0.0, 0.0, angle.sin()];
    }
    let q = s.rigid_bodies[0].orientation;
    assert!(!body_blocked_at(&mut s, 0, [-0.36, 0.36, 0.0], q));
    s.rigid_bodies[0].position = [-0.25, 0.25, 0.0];
    step_native(&mut s, 0.01, 1);
    let c = &s.collision_list_cache[0];
    assert!(c.normal[0] < -0.7 && c.normal[1] > 0.7);
    assert!(c.point[2].abs() < 1e-6);
}

#[test]
fn tetrahedron_excludes_empty_bounds_and_accepts_inside_sphere() {
    let mut s = pair(0.0);
    s.rigid_bodies[0].sphere_radius = Some(0.1);
    let hull = &mut s.rigid_bodies[1];
    hull.sphere_radius = None;
    hull.collision_hull_local = vec![[0.0; 3], [2.,0.,0.], [0.,2.,0.], [0.,0.,2.]];
    let q = s.rigid_bodies[0].orientation;
    assert!(!body_blocked_at(&mut s, 0, [0.9; 3], q));
    assert!(body_blocked_at(&mut s, 0, [0.3; 3], q));
}

#[test]
fn a_centered_hit_uses_the_mass_pivot_not_the_model_origin() {
    let mut s = pair(2.1);
    for b in &mut s.rigid_bodies {
        b.primitive_center[1] = 2.0;
        b.center_of_mass = b.primitive_center;
    }
    s.rigid_bodies[0].linear_velocity[0] = 3.0;
    step_native(&mut s, 0.05, 1);
    for b in &s.rigid_bodies { assert!(b.angular_velocity[2].abs() < 1e-8); }
}

#[test]
fn sliding_contact_cannot_create_kinetic_energy() {
    let mut s = pair(2.1);
    for b in &mut s.rigid_bodies {
        b.friction = 2.0;
        b.inverse_inertia_tensor = [10.,0.,0., 0.,10.,0., 0.,0.,10.];
    }
    s.rigid_bodies[0].position[1] = -0.15;
    s.rigid_bodies[0].linear_velocity = [3.,3.,0.];
    step_native(&mut s, 0.05, 1);
    let mut energy = 0.0;
    for b in &s.rigid_bodies {
        energy += 0.5 * b.mass * b.linear_velocity.iter().map(|x| x*x).sum::<f64>();
        energy += 0.05 * b.angular_velocity.iter().map(|x| x*x).sum::<f64>();
        assert!(b.angular_velocity[2].abs() > 0.01);
    }
    assert!(energy <= 9.0, "energy after sliding: {energy}");
}

#[test]
fn two_sleepers_or_script_driven_bodies_do_not_exchange_impulses() {
    let mut s = pair(1.0);
    for b in &mut s.rigid_bodies { b.active = false; }
    step_native(&mut s, 0.01, 1);
    assert!(s.collision_list_cache.is_empty());
    s.rigid_bodies[0].active = true;
    s.rigid_bodies[0].driven = true;
    step_native(&mut s, 0.01, 1);
    assert!(s.collision_list_cache.is_empty());
}
