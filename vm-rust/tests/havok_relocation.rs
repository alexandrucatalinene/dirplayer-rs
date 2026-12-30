//! Scripted moves must not reuse the contact plane at the previous position.
#![cfg(not(target_arch = "wasm32"))]
use std::{collections::VecDeque, rc::Rc};
use vm_rust::{
    director::{
        chunks::w3d::types::{W3dNode, W3dNodeType, W3dScene},
        enums::Shockwave3dInfo,
        lingo::datum::{Datum, DatumType, HavokObjectRef, PhysXObjectRef, Shockwave3dObjectRef},
    },
    player::{
        cast_lib::{CastLib, CastLibState, cast_member_ref},
        cast_member::{
            CastMember, CastMemberType, HavokPhysicsMember, HavokPhysicsState, HavokRigidBody,
            PhysXPhysicsMember, PhysXRigidBody, RestingContact, Shockwave3dMember,
        },
        datum_ref::DatumRef,
        handlers::datum_handlers::{
            cast_member::havok_physics::{CollisionMesh, step_native},
            havok_object::HavokObjectDatumHandlers as Handler,
            physx_object::PhysXObjectDatumHandlers as PhysXHandler,
            player_call_datum_handler,
            shockwave3d_object::Shockwave3dObjectDatumHandlers,
        },
        reserve_player_mut, reserve_player_ref,
        symbols::{builtin::BuiltInSymbol, symbol::Symbol, symbol_table::init_symbol_table},
        testing::{TestPlayer, run_test},
    },
};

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
            owner: None,
            face: None,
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

fn alloc(value: Datum) -> DatumRef {
    reserve_player_mut(|p| p.alloc_datum(value))
}

fn add_physx_body() -> DatumRef {
    let name = Symbol::from_str("box");
    let mut physics = PhysXPhysicsMember::new();
    physics.state.bodies.push(PhysXRigidBody {
        name,
        angular_velocity: [2., 3., 10.],
        cached_is_sleeping: true,
        ..Default::default()
    });
    reserve_player_mut(|p| {
        let member = CastMember::new(2, CastMemberType::PhysXPhysics(physics));
        p.movie
            .cast_manager
            .get_cast_mut(1)
            .insert_member(2, member);
    });
    alloc(Datum::PhysXObjectRef(PhysXObjectRef {
        cast_lib: 1,
        cast_member: 2,
        object_type: BuiltInSymbol::RigidBody,
        id: 0,
        name,
    }))
}

#[test]
fn indexed_velocity_read_modify_write_wakes_both_backends() {
    run_test(async {
        let (_player, havok) = setup();
        let physx = add_physx_body();
        world(|state| {
            state.rigid_bodies[0].active = false;
            state.rigid_bodies[0].angular_velocity = [2., 3., 10.];
        });
        for body in [&havok, &physx] {
            let prop = alloc(Datum::Symbol(Symbol::from_str("angularVelocity")));
            let mut args = vec![prop, alloc(Datum::Int(3))];
            let z = player_call_datum_handler(body, BuiltInSymbol::GetProp.into(), &args)
                .await
                .unwrap();
            let speed = reserve_player_ref(|p| p.get_datum(&z).to_float().unwrap());
            args.push(alloc(Datum::Float(speed * 0.2)));
            player_call_datum_handler(body, BuiltInSymbol::SetProp.into(), &args)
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
                panic!("expected PhysX member");
            };
            let body = &physics.state.bodies[0];
            assert_eq!(body.angular_velocity, [2., 3., 2.]);
            assert!(!body.cached_is_sleeping);
        });
    });
}

#[test]
fn rigid_body_property_calls_validate_arguments_before_writing() {
    run_test(async {
        let (_player, havok) = setup();
        let physx = add_physx_body();
        let handlers = [Handler::call, PhysXHandler::call];
        for (body, call) in [&havok, &physx].into_iter().zip(handlers) {
            let prop = alloc(Datum::String("PoSiTiOn".into()));
            let value = alloc(Datum::Float(42.));
            call(body, "SeTpRoP", &vec![prop.clone(), vector([1., 2., 3.])]).unwrap();
            assert!(call(body, "getProp", &vec![]).is_err());
            assert!(call(body, "setProp", &vec![]).is_err());
            assert!(call(body, "setProp", &vec![prop.clone()]).is_err());
            let mut extra = vec![prop.clone(), alloc(Datum::Int(1)), value.clone()];
            assert!(call(body, "getProp", &extra).is_err());
            extra.push(value.clone());
            assert!(call(body, "setProp", &extra).is_err());
            for index in [
                Datum::Int(i32::MIN),
                Datum::Int(-1),
                Datum::Int(0),
                Datum::Int(4),
                Datum::Float(f64::NAN),
            ] {
                let mut args = vec![prop.clone(), alloc(index)];
                assert!(call(body, "getProp", &args).is_err());
                args.push(value.clone());
                let err = call(body, "setProp", &args).unwrap_err();
                assert!(err.message.contains("out of bounds"));
            }
            let bad = alloc(Datum::Symbol(Symbol::from_str("bad")));
            let err = call(body, "setProp", &vec![prop.clone(), bad, value.clone()]).unwrap_err();
            assert!(err.message.contains("must be a number"));
            for invalid in [Datum::Float(f64::NAN), Datum::String("bad".into())] {
                let args = vec![prop.clone(), alloc(Datum::Int(1)), alloc(invalid)];
                assert!(call(body, "setProp", &args).is_err());
            }
            let second = alloc(Datum::String("2".into()));
            let y = call(body, "GeTpRoP", &vec![prop.clone(), second]).unwrap();
            assert_eq!(
                reserve_player_ref(|p| p.get_datum(&y).to_float().unwrap()),
                2.
            );
            call(
                body,
                "setProp",
                &vec![prop.clone(), alloc(Datum::Int(2)), value],
            )
            .unwrap();
            let pos = call(body, "getProp", &vec![prop]).unwrap();
            reserve_player_ref(|p| {
                let Datum::Vector(v) = p.get_datum(&pos) else {
                    panic!("expected vector")
                };
                assert_eq!(*v, [1., 42., 3.]);
            });
        }
    });
}

#[test]
fn indexed_orientation_preserves_the_physx_axis_and_validates_the_angle() {
    run_test(async {
        let (_player, _havok) = setup();
        let body = add_physx_body();
        let prop = alloc(Datum::Symbol(Symbol::from_str("orientation")));
        let mut args = vec![prop, alloc(Datum::Int(2))];
        args.push(alloc(Datum::Float(45.)));
        PhysXHandler::call(&body, "setProp", &args).unwrap();
        args[2] = alloc(Datum::Float(f64::INFINITY));
        assert!(PhysXHandler::call(&body, "setProp", &args).is_err());
        args.pop();
        let angle = PhysXHandler::call(&body, "getProp", &args).unwrap();
        args[1] = alloc(Datum::Int(1));
        let axis = PhysXHandler::call(&body, "getProp", &args).unwrap();
        reserve_player_ref(|p| {
            assert_eq!(p.get_datum(&angle).to_float().unwrap(), 45.);
            let Datum::Vector(v) = p.get_datum(&axis) else {
                panic!("expected vector")
            };
            assert_eq!(*v, [1., 0., 0.]);
        });
    });
}

fn attach_model() -> DatumRef {
    let name = world(|state| {
        state.w3d_cast_lib = 1;
        state.w3d_cast_member = 2;
        state.rigid_bodies[0].name
    });
    let mut scene = W3dScene::default();
    scene.nodes.push(W3dNode {
        name,
        node_type: W3dNodeType::Model,
        ..Default::default()
    });
    let scene = Rc::new(scene);
    let model = Shockwave3dMember {
        info: Shockwave3dInfo {
            loops: false,
            duration: 0,
            direct_to_stage: false,
            animation_enabled: false,
            preload: false,
            reg_point: (0, 0),
            default_rect: (0, 0, 320, 240),
            camera_position: None,
            camera_rotation: None,
            bg_color: None,
            ambient_color: None,
        },
        w3d_data: vec![],
        source_scene: Some(scene.clone()),
        parsed_scene: Some(scene),
        runtime_state: Default::default(),
        converted_from_text: false,
        text3d_state: None,
        text3d_source: None,
    };
    reserve_player_mut(|p| {
        let member = CastMember::new(2, CastMemberType::Shockwave3d(model));
        p.movie
            .cast_manager
            .get_cast_mut(1)
            .insert_member(2, member);
    });
    let model = alloc(Datum::Shockwave3dObjectRef(Shockwave3dObjectRef {
        cast_lib: 1,
        cast_member: 2,
        object_type: BuiltInSymbol::Model,
        name,
    }));
    Shockwave3dObjectDatumHandlers::get_prop(&model, "transform").unwrap()
}

#[test]
fn rotation_updates_the_linked_model_before_the_next_step() {
    run_test(async {
        let (_player, body) = setup();
        let transform = attach_model();
        let check_pose = |x_axis: [f32; 3]| {
            reserve_player_ref(|p| {
                let member = p
                    .movie
                    .cast_manager
                    .find_member_by_ref(&cast_member_ref(1, 2))
                    .unwrap();
                let state = &member.member_type.as_shockwave3d().unwrap().runtime_state;
                let matrix = state.node_transforms[&Symbol::from_str("ball")];
                assert_eq!(&matrix[12..15], &[0., 10., -500.]);
                for (actual, expected) in matrix.iter().zip(x_axis) {
                    assert!((actual - expected).abs() < 1e-5);
                }
                let Datum::Transform3d(cached) = p.get_datum(&transform) else {
                    panic!("expected transform")
                };
                assert_eq!(**cached, matrix.map(f64::from));
            });
        };
        Handler::set_prop(&body, "rotation", rotation([0., 1., 0.], 180.)).unwrap();
        check_pose([-1., 0., 0.]);
        let set = |index, value| {
            let prop = alloc(Datum::Symbol(Symbol::from_str("rotation")));
            Handler::call(
                &body,
                "setProp",
                &vec![prop, alloc(Datum::Int(index)), value],
            )
        };
        set(2, alloc(Datum::Float(90.))).unwrap();
        check_pose([0., 0., -1.]);
        set(1, vector([0., 0., 1.])).unwrap();
        check_pose([0., 1., 0.]);
        world(|state| state.rigid_bodies[0].active = false);
        assert!(set(1, alloc(Datum::Int(7))).is_err());
        assert!(set(2, vector([1.; 3])).is_err());
        assert!(set(2, alloc(Datum::String("bad".into()))).is_err());
        assert!(set(2, alloc(Datum::Float(f64::NAN))).is_err());
        assert!(set(1, vector([f64::INFINITY, 0., 0.])).is_err());
        assert!(set(3, alloc(Datum::Int(7))).is_err());
        check_pose([0., 1., 0.]);
        world(|state| {
            let rb = &state.rigid_bodies[0];
            assert_eq!(rb.rotation_axis, [0., 0., 1.]);
            assert_eq!(rb.rotation_angle, 90.);
            assert!(!rb.active);
        });
    });
}
