//! Scripted moves must not reuse the contact plane at the previous position.
#![cfg(not(target_arch = "wasm32"))]
use vm_rust::{
    director::lingo::datum::{Datum, DatumType, HavokObjectRef, PhysXObjectRef},
    player::{
        cast_lib::{CastLib, CastLibState, cast_member_ref},
        cast_member::{
            CastMemberType, HavokPhysicsMember, HavokPhysicsState, HavokRigidBody,
            PhysXPhysicsMember, PhysXRigidBody, RestingContact,
        },
        datum_ref::DatumRef,
        handlers::datum_handlers::{
            cast_member::havok_physics::{CollisionMesh, step_native},
            havok_object::HavokObjectDatumHandlers as Handler,
            player_call_datum_handler,
        },
        reserve_player_mut, reserve_player_ref,
        symbols::{builtin::BuiltInSymbol, symbol::Symbol, symbol_table::init_symbol_table},
        testing::{TestPlayer, run_test},
    },
};
use std::collections::VecDeque;
fn empty_cast(number: u32) -> CastLib {
    CastLib {
        number,
        state: CastLibState::Loaded,
        name: String::new(),
        file_name: String::new(),
        is_external: false,
        lctx: None,
        members: Default::default(),
        scripts: Default::default(),
        name_symbols: vec![],
        preload_mode: 0,
        capital_x: false,
        dir_version: 0,
        palette_id_offset: 0,
        name_index: Default::default(),
        font_table: Default::default(),
    }
}
fn setup() -> (TestPlayer, DatumRef) {
    init_symbol_table();
    let player = TestPlayer::new();
    let obj = reserve_player_mut(|p| {
        p.movie.cast_manager.casts = vec![empty_cast(1)];
        let r = p
            .movie
            .cast_manager
            .get_cast_mut(1)
            .create_member_at(1, "field", &mut p.bitmap_manager)
            .unwrap();
        let mut physics = HavokPhysicsMember::new(vec![]);
        let state = &mut physics.state;
        state.gravity = [0., -2000., 0.];
        state.tolerance = 0.;
        state.use_ground_constraint = false;
        let name = Symbol::from_str("ball");
        let mut rb = HavokRigidBody::new_movable(name, 1., true);
        rb.inertia_half_extents = [10.; 3];
        rb.position = [0., 10., -500.];
        rb.active = true;
        rb.driven = true;
        rb.resting_normal = Some(RestingContact {
            normal: [0., 0.8, 0.6],
            plane_point: [0., 2., -506.],
            ground_friction: 0.,
            aabb_min: [-1000.; 3],
            aabb_max: [1000.; 3],
        });
        state.rigid_bodies.push(rb);
        p.movie
            .cast_manager
            .find_mut_member_by_ref(&r)
            .unwrap()
            .member_type = CastMemberType::HavokPhysics(physics);
        p.alloc_datum(Datum::HavokObjectRef(HavokObjectRef {
            cast_lib: 1,
            cast_member: 1,
            object_type: BuiltInSymbol::RigidBody,
            name,
        }))
    });
    (player, obj)
}

fn world<T>(f: impl FnOnce(&mut HavokPhysicsState) -> T) -> T {
    reserve_player_mut(|p| {
        let member = p
            .movie
            .cast_manager
            .find_mut_member_by_ref(&cast_member_ref(1, 1))
            .unwrap();
        let CastMemberType::HavokPhysics(h) = &mut member.member_type else {
            panic!("physics fixture")
        };
        f(&mut h.state)
    })
}

fn vector(pos: [f64; 3]) -> DatumRef {
    reserve_player_mut(|p| p.alloc_datum(Datum::Vector(pos)))
}

fn rotation(axis: [f64; 3], angle: f64) -> DatumRef {
    reserve_player_mut(|p| {
        let mut items = VecDeque::new();
        items.push_back(p.alloc_datum(Datum::Vector(axis)));
        items.push_back(p.alloc_datum(Datum::Float(angle)));
        p.alloc_datum(Datum::List(DatumType::List, items, false))
    })
}

#[test]
fn checkpoint_does_not_snap_back_to_the_old_slope_on_the_next_step() {
    run_test(async {
        let (_player, obj) = setup();
        let moved = Handler::call(&obj, "attemptMoveTo", &vec![vector([0., 70., -100.])]).unwrap();
        assert_eq!(
            reserve_player_ref(|p| p.get_datum(&moved).int_value().unwrap()),
            1
        );
        world(|state| {
            step_native(state, 0.01, 1);
            let body = &state.rigid_bodies[0];
            assert_eq!(body.position[2], -100.);
            assert!(body.resting_normal.is_none());
        });
    });
}

#[test]
fn a_blocked_destination_is_checked_and_original_support_survives() {
    run_test(async {
        let (_player, obj) = setup();
        world(|state| {
            let mut mesh = CollisionMesh {
                name: Symbol::empty(),
                vertices: vec![[-100., 0., -100.], [0., 0., 100.], [100., 0., -100.]],
                triangles: vec![[0, 1, 2]],
                aabb_min: [0.; 3],
                aabb_max: [0.; 3],
                body_index: None,
                 lifetime_body_index: None,
            };
            mesh.compute_aabb();
            state.collision_meshes.push(mesh);
        });
        let moved = Handler::call(&obj, "attemptMoveTo", &vec![vector([0., 2., 0.])]).unwrap();
        assert_eq!(
            reserve_player_ref(|p| p.get_datum(&moved).int_value().unwrap()),
            0
        );
        world(|state| {
            let rb = &state.rigid_bodies[0];
            assert_eq!(rb.position, [0., 10., -500.]);
            assert!(rb.resting_normal.is_some());
        });
    });
}

#[test]
fn direct_and_corrective_position_changes_release_the_contact() {
    run_test(async {
        let (_player, obj) = setup();
        let old = world(|s| s.rigid_bodies[0].resting_normal.clone());
        for op in ["position", "correctorMoveTo", "interpolatingMoveTo"] {
            world(|s| {
                let rb = &mut s.rigid_bodies[0];
                rb.resting_normal = old.clone();
                rb.position = [0., 10., -500.];
                rb.received_force = true;
            });
            let pos = vector([0., 70., -100.]);
            if op == "position" {
                Handler::set_prop(&obj, op, pos).unwrap();
            } else {
                Handler::call(&obj, op, &vec![pos]).unwrap();
            }
            world(|s| {
                let rb = &s.rigid_bodies[0];
                assert_eq!(rb.position, [0., 70., -100.]);
                assert!(rb.resting_normal.is_none(), "{op}");
            });
        }
    });
}

#[test]
fn direct_rotation_releases_the_old_contact() {
    run_test(async {
        let (_player, obj) = setup();
        Handler::set_prop(&obj, "rotation", rotation([0., 1., 0.], 90.)).unwrap();

        world(|s| {
            assert!(s.rigid_bodies[0].resting_normal.is_none());
        });
    });
}

#[test]
fn scripted_relocation_wakes_a_sleeping_body() {
    run_test(async {
        let (_player, obj) = setup();
        world(|state| {
            let rb = &mut state.rigid_bodies[0];
            rb.active = false;
            rb.sleep_countdown = 0.0;
            rb.lingo_disturbed = false;
        });

        Handler::set_prop(&obj, "position", vector([0., 70., -100.])).unwrap();

        world(|state| {
            let rb = &state.rigid_bodies[0];
            assert_eq!(rb.position, [0., 70., -100.]);
            assert!(rb.active);
            assert_eq!(rb.sleep_countdown, 0.5);
            assert!(rb.lingo_disturbed);
        });
    });
}

#[test]
fn rigid_body_set_prop_replaces_one_component_and_wakes_the_body() {
    run_test(async {
        let (_player, havok_body) = setup();
        world(|state| {
            state.rigid_bodies[0].active = false;
            state.rigid_bodies[0].angular_velocity = [2., 3., 10.];
        });
        let (physx_body, prop, z, value) = reserve_player_mut(|p| {
            let member_ref = p
                .movie
                .cast_manager
                .get_cast_mut(1)
                .create_member_at(2, "field", &mut p.bitmap_manager)
                .unwrap();
            let name = Symbol::from_str("box");
            let mut physics = PhysXPhysicsMember::new();
            physics.state.bodies.push(PhysXRigidBody {
                name,
                angular_velocity: [2., 3., 10.],
                cached_is_sleeping: true,
                ..Default::default()
            });
            p.movie.cast_manager.find_mut_member_by_ref(&member_ref).unwrap().member_type =
                CastMemberType::PhysXPhysics(physics);
            (
                p.alloc_datum(Datum::PhysXObjectRef(PhysXObjectRef {
                    cast_lib: 1,
                    cast_member: 2,
                    object_type: BuiltInSymbol::RigidBody,
                    id: 0,
                    name,
                })),
                p.alloc_datum(Datum::Symbol(Symbol::from_str("angularVelocity"))),
                p.alloc_datum(Datum::Int(3)),
                p.alloc_datum(Datum::Float(2.)),
            )
        });
        for body in [&havok_body, &physx_body] {
            player_call_datum_handler(
                body,
                BuiltInSymbol::SetProp.into(),
                &vec![prop.clone(), z.clone(), value.clone()],
            )
            .await
            .unwrap();
        }
        world(|state| {
            let body = &state.rigid_bodies[0];
            assert_eq!(body.angular_velocity, [2., 3., 2.]);
            assert!(body.active && body.lingo_disturbed);
        });
        reserve_player_ref(|p| {
            let member = p
                .movie
                .cast_manager
                .find_member_by_ref(&cast_member_ref(1, 2))
                .unwrap();
            let CastMemberType::PhysXPhysics(physics) = &member.member_type else {
                panic!("physics fixture");
            };
            let body = &physics.state.bodies[0];
            assert_eq!(body.angular_velocity, [2., 3., 2.]);
            assert!(!body.cached_is_sleeping);
        });
    });
}

#[test]
fn rigid_body_set_prop_preserves_the_standard_setter_and_rejects_bad_indices() {
    run_test(async {
        let (_player, body) = setup();
        let (position, rotation, angle) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::Symbol(Symbol::from_str("position"))),
                p.alloc_datum(Datum::Symbol(Symbol::from_str("rotation"))),
                p.alloc_datum(Datum::Float(45.)),
            )
        });
        let set_prop = BuiltInSymbol::SetProp.into();
        assert!(player_call_datum_handler(&body, set_prop, &vec![]).await.is_err());
        for index in [0, -1, 4, i32::MIN] {
            let index = reserve_player_mut(|p| p.alloc_datum(Datum::Int(index)));
            let err = player_call_datum_handler(&body, set_prop, &vec![position.clone(), index, angle.clone()])
                .await
                .unwrap_err();
            assert!(err.message.contains("out of bounds"));
        }
        world(|state| {
            assert_eq!(state.rigid_bodies[0].position, [0., 10., -500.]);
            assert!(state.rigid_bodies[0].resting_normal.is_some());
        });
        player_call_datum_handler(&body, set_prop, &vec![position, vector([1., 2., 3.])])
            .await
            .unwrap();
        let second = reserve_player_mut(|p| p.alloc_datum(Datum::Int(2)));
        player_call_datum_handler(&body, set_prop, &vec![rotation, second, angle])
            .await
            .unwrap();
        world(|state| {
            let body = &state.rigid_bodies[0];
            assert_eq!(body.position, [1., 2., 3.]);
            assert_eq!(body.rotation_angle, 45.);
            assert!(body.resting_normal.is_none());
        });
    });
}


#[test]
fn rigid_body_set_prop_is_case_insensitive_for_handler_and_property() {
    run_test(async {
        let (_player, body) = setup();
        let (prop_upper, index, value) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::Symbol(Symbol::from_str("AngularVelocity"))),
                p.alloc_datum(Datum::Int(3)),
                p.alloc_datum(Datum::Float(7.)),
            )
        });
        // setProp handler name is case-insensitive; property name is too.
        let setprop_lower = reserve_player_mut(|p| p.alloc_datum(Datum::Symbol(Symbol::from_str("setprop"))));
        let err = player_call_datum_handler(&body, setprop_lower.into(), &vec![prop_upper.clone(), index.clone(), value.clone()])
            .await
            .unwrap_err();
        assert!(err.message.contains("index must be a number") || err.message.contains("out of bounds") || err.message.contains("Cannot index"), "unexpected error: {}", err.message);
        // Index 3 on angularVelocity (a 3-component vector) is valid; should succeed.
        player_call_datum_handler(&body, BuiltInSymbol::SetProp.into(), &vec![prop_upper.clone(), index.clone(), value.clone()])
            .await
            .unwrap();
        world(|state| {
            assert_eq!(state.rigid_bodies[0].angular_velocity, [0., 10., -500.]);
        });
    });
}

#[test]
fn rigid_body_set_prop_rejects_non_numeric_index() {
    run_test(async {
        let (_player, body) = setup();
        let (position, bad_index, value) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::Symbol(Symbol::from_str("position"))),
                p.alloc_datum(Datum::Symbol(Symbol::from_str("notanumber"))),
                p.alloc_datum(Datum::Float(1.)),
            )
        });
        let set_prop = BuiltInSymbol::SetProp.into();
        let err = player_call_datum_handler(&body, set_prop, &vec![position.clone(), bad_index, value.clone()])
            .await
            .unwrap_err();
        assert!(err.message.contains("must be a number"), "unexpected error: {}", err.message);
    });
}

#[test]
fn rigid_body_set_prop_rejects_zero_and_negative_indices() {
    run_test(async {
        let (_player, body) = setup();
        let (position, value) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::Symbol(Symbol::from_str("position"))),
                p.alloc_datum(Datum::Float(1.)),
            )
        });
        let set_prop = BuiltInSymbol::SetProp.into();
        for index_val in [0, -1, i32::MIN] {
            let index = reserve_player_mut(|p| p.alloc_datum(Datum::Int(index_val)));
            let err = player_call_datum_handler(&body, set_prop, &vec![position.clone(), index, value.clone()])
                .await
                .unwrap_err();
            assert!(err.message.contains("out of bounds"), "index {index_val}: unexpected error: {}", err.message);
        }
    });
}

#[test]
fn rigid_body_get_prop_indexed_read_is_safe_for_bad_indices() {
    run_test(async {
        let (_player, body) = setup();
        let (position, bad_index) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::Symbol(Symbol::from_str("position"))),
                p.alloc_datum(Datum::Int(0)),
            )
        });
        let get_prop = BuiltInSymbol::GetProp.into();
        let err = player_call_datum_handler(&body, get_prop, &vec![position.clone(), bad_index])
            .await
            .unwrap_err();
        assert!(err.message.contains("out of bounds"), "unexpected error: {}", err.message);
    });
}
