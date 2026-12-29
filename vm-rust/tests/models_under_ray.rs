#![cfg(not(target_arch = "wasm32"))]

use std::{collections::VecDeque, rc::Rc};

use vm_rust::{
    director::{
        chunks::{handler::{Bytecode, HandlerDef}, script::ScriptChunk},
        chunks::w3d::types::{
            ClodDecodedMesh, W3dKeyframe, W3dMotion, W3dMotionTrack, W3dNode, W3dNodeType,
            W3dRawMesh, W3dScene,
        },
        enums::{ScriptType, Shockwave3dInfo},
        lingo::{datum::{Datum, DatumType, Shockwave3dObjectRef}, opcode::OpCode},
    },
    player::{
        cast_lib::{CastLib, CastLibState, cast_member_ref},
        cast_member::{BonesPlayerState, CastMember, CastMemberType, ScriptMember, Shockwave3dMember, Shockwave3dRuntimeState},
        datum_ref::DatumRef,
        events::tick_w3d_collisions,
        handlers::datum_handlers::{
            cast_member::shockwave3d::Shockwave3dMemberHandlers,
            shockwave3d_object::Shockwave3dObjectDatumHandlers,
            transform3d::Transform3dDatumHandlers,
        },
        reserve_player_mut, reserve_player_ref, script::Script,
        symbols::{builtin::BuiltInSymbol, symbol::Symbol, symbol_table::init_symbol_table},
        testing::{TestPlayer, run_test},
    },
};

const IDENTITY: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
];

fn setup(half_width: f32, translation: [f32; 3]) -> (TestPlayer, DatumRef) {
    setup_in_cast(1, half_width, translation)
}

fn empty_cast(number: u32) -> CastLib {
    CastLib {
        name: String::new(),
        file_name: String::new(),
        number,
        is_external: number > 1,
        state: CastLibState::Loaded,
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

fn setup_in_cast(cast_number: u32, half_width: f32, translation: [f32; 3]) -> (TestPlayer, DatumRef) {
    init_symbol_table();
    let player = TestPlayer::new();
    let member = reserve_player_mut(|p| {
        let name = Symbol::from_str("track");
        let mut transform = IDENTITY;
        transform[12..15].copy_from_slice(&translation);
        let mut scene = W3dScene::default();
        scene.nodes.push(W3dNode {
            name,
            parent_name: Symbol::from_str("world"),
            model_resource_name: name,
            node_type: W3dNodeType::Model,
            transform,
            ..Default::default()
        });
        scene.clod_meshes.insert(name, vec![ClodDecodedMesh {
            name,
            positions: vec![
                [-half_width, -half_width, 0.0],
                [half_width, -half_width, 0.0],
                [half_width, half_width, 0.0],
                [-half_width, half_width, 0.0],
            ],
            faces: vec![[0, 1, 2], [0, 2, 3]],
            ..Default::default()
        }]);
        let scene = Rc::new(scene);
        let info = Shockwave3dInfo {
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
        };
        let runtime_state = Shockwave3dRuntimeState::from_info(&info, Some(&scene));
        let world = Shockwave3dMember {
            info,
            w3d_data: vec![],
            source_scene: Some(scene.clone()),
            parsed_scene: Some(scene),
            runtime_state,
            converted_from_text: false,
            text3d_state: None,
            text3d_source: None,
        };
        let mut cast = empty_cast(cast_number);
        cast.insert_member(1, CastMember::new(1, CastMemberType::Shockwave3d(world)));
        p.movie.cast_manager.casts = (1..cast_number).map(empty_cast).chain([cast]).collect();
        p.alloc_datum(Datum::CastMember(cast_member_ref(cast_number as i32, 1)))
    });
    (player, member)
}

#[test]
fn collision_callback_passes_the_explicit_target_then_the_collision_details() {
    run_test(async {
        for (cast_number, first_param, script_type) in [
            (1, "me", ScriptType::Movie),
            (1, "me", ScriptType::Parent),
            (1, "source", ScriptType::Parent),
            (2, "me", ScriptType::Parent),
        ] {
            let (_player, _) = setup_in_cast(cast_number, 1.0, [0.0; 3]);
            let target = cast_member_ref(cast_number as i32, 2);
            let track = Symbol::from_str("track");
            let obstacle = Symbol::from_str("obstacle");
            let handler = Symbol::from_str("collision");
            let received_target = Symbol::from_str("receivedTarget");
            let received_details = Symbol::from_str("receivedDetails");
            let model_a = Symbol::from_str("modelA");
            let model_b = Symbol::from_str("modelB");
            reserve_player_mut(|p| {
                let cast = p.movie.cast_manager.get_cast_mut(cast_number);
                cast.capital_x = true;
                cast.name_symbols = vec![
                    handler, Symbol::from_str(first_param), Symbol::from_str("collisionDetails"),
                    received_target, received_details,
                ];
                let handler_def = HandlerDef {
                    name_id: 0,
                    bytecode_array: vec![
                        Bytecode::new(OpCode::GetParam, 0, 0),
                        Bytecode::new(OpCode::SetGlobal, 3, 2),
                        Bytecode::new(OpCode::GetParam, 1, 4),
                        Bytecode::new(OpCode::SetGlobal, 4, 6),
                        Bytecode::new(OpCode::Ret, 0, 8),
                    ],
                    bytecode_index_map: Default::default(),
                    argument_name_ids: vec![1, 2],
                    local_name_ids: vec![],
                    global_name_ids: vec![3, 4],
                    compiled_ir: Default::default(),
                };
                cast.scripts.insert(2, Rc::new(Script {
                    member_ref: target.clone(),
                    name: "Callbacks".into(),
                    chunk: ScriptChunk {
                        script_number: 1,
                        literals: vec![],
                        handlers: vec![],
                        property_name_ids: vec![],
                        property_defaults: Default::default(),
                    },
                    script_type,
                    handlers: [(handler, Rc::new(handler_def))].into_iter().collect(),
                    handler_names_raw: vec!["collision".into()],
                    handler_names: vec![handler],
                    properties: Default::default(),
                }));
                cast.insert_member(2, CastMember::new(2, CastMemberType::Script(ScriptMember {
                    script_id: 1,
                    script_type,
                    name: "Callbacks".into(),
                })));
                let world = cast.find_mut_member_by_number(1).unwrap().member_type
                    .as_shockwave3d_mut().unwrap();
                let scene = Rc::make_mut(world.parsed_scene.as_mut().unwrap());
                let mut node = scene.nodes[0].clone();
                node.name = obstacle;
                scene.nodes.push(node);
                world.runtime_state.collision_modifiers.entry(obstacle).or_default();
                let modifier = world.runtime_state.collision_modifiers.entry(track).or_default();
                modifier.callback_handler = Some(handler.to_string());
                modifier.callback_target = Some(Datum::CastMember(target.clone()));
            });

            tick_w3d_collisions().await;

            reserve_player_ref(|p| {
                assert!(matches!(p.get_global(received_target), Some(Datum::CastMember(actual)) if *actual == target));
                let Some(Datum::PropList(details, _)) = p.get_global(received_details) else {
                    panic!("expected collision details as the second argument");
                };
                for (key, name) in [(model_a, track), (model_b, obstacle)] {
                    assert!(details.iter().any(|(k, v)| {
                        matches!(p.get_datum(k), Datum::Symbol(s) if *s == key)
                            && matches!(p.get_datum(v), Datum::Shockwave3dObjectRef(model)
                                if model.name == name && model.cast_lib == cast_number as i32 && model.cast_member == 1)
                    }));
                }
            });
        }
    });
}

fn cast_ray(member: &DatumRef, origin: [f64; 3], direction: [f64; 3], max_distance: Option<f64>, empty_list: bool) -> DatumRef {
    let args = reserve_player_mut(|p| {
        let mut options = VecDeque::new();
        let mut option = |key: &str, value: Datum| {
            let key = p.alloc_datum(Datum::Symbol(Symbol::from_str(key)));
            let value = p.alloc_datum(value);
            options.push_back((key, value));
        };
        option("levelOfDetail", Datum::Symbol(Symbol::from_str("detailed")));
        if let Some(distance) = max_distance {
            option("maxDistance", Datum::Float(distance));
        }
        let model = p.alloc_datum(Datum::Shockwave3dObjectRef(Shockwave3dObjectRef {
            cast_lib: 1,
            cast_member: 1,
            object_type: BuiltInSymbol::Model,
            name: Symbol::from_str("track"),
        }));
        let list = if empty_list { VecDeque::new() } else { VecDeque::from([model]) };
        let key = p.alloc_datum(Datum::Symbol(Symbol::from_str("modelList")));
        let value = p.alloc_datum(Datum::List(DatumType::List, list, false));
        options.push_back((key, value));
        vec![
            p.alloc_datum(Datum::Vector(origin)),
            p.alloc_datum(Datum::Vector(direction)),
            p.alloc_datum(Datum::PropList(options, false)),
        ]
    });
    Shockwave3dMemberHandlers::call(member, Symbol::from_str("modelsUnderRay"), &args).unwrap()
}

fn hit_distance(result: &DatumRef) -> Option<f64> {
    reserve_player_ref(|p| {
        let Datum::List(_, hits, _) = p.get_datum(result) else { panic!("expected ray hits") };
        let hit = hits.front()?;
        let Datum::PropList(properties, _) = p.get_datum(hit) else { panic!("expected detailed hit") };
        properties.iter().find_map(|(key, value)| {
            let Datum::Symbol(name) = p.get_datum(key) else { return None };
            if *name == Symbol::from_str("distance") {
                Some(p.get_datum(value).to_float().unwrap())
            } else {
                None
            }
        })
    })
}

#[test]
fn max_distance_admits_large_model_even_when_its_triangle_is_further_away() {
    run_test(async {
        let (_player, member) = setup(100.0, [0.0; 3]);
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
    });
}

#[test]
fn max_distance_admits_a_model_when_the_origin_is_outside_its_sphere_but_in_range() {
    run_test(async {
        let (_player, member) = setup(13.5, [0.0; 3]);
        let origin = [0.0, 0.0, 20.0];
        let direction = [0.0, 0.0, -1.0];
        assert_eq!(hit_distance(&cast_ray(&member, origin, direction, Some(0.5), false)), None);
        assert_eq!(hit_distance(&cast_ray(&member, origin, direction, Some(2.0), false)), Some(20.0));
    });
}

#[test]
fn max_distance_rejects_a_model_whose_bounding_sphere_is_out_of_range() {
    run_test(async {
        let (_player, member) = setup(1.0, [0.0; 3]);
        for direction in [[0.0, 0.0, -1.0], [0.0, 0.0, -100.0]] {
            let hit = cast_ray(&member, [0.0, 0.0, 20.0], direction, Some(2.0), false);
            assert_eq!(hit_distance(&hit), None);
        }
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], None, false);
        assert_eq!(hit_distance(&hit), Some(20.0));
    });
}

#[test]
fn max_distance_includes_later_raw_meshes_with_or_without_clod_geometry() {
    run_test(async {
        for keep_clod in [false, true] {
            let (_player, member) = setup(1.0, [0.0; 3]);
            reserve_player_mut(|p| {
                let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
                let world = member.member_type.as_shockwave3d_mut().unwrap();
                let scene = Rc::make_mut(world.parsed_scene.as_mut().unwrap());
                let name = Symbol::from_str("track");
                let mut clod = scene.clod_meshes.remove(&name).unwrap();
                let mesh = &clod[0];
                for (chain_index, offset) in [(0, 50.0), (1, 0.0)] {
                    scene.raw_meshes.push(W3dRawMesh {
                        name,
                        chain_index,
                        positions: mesh.positions.iter().map(|[x, y, z]| [x + offset, *y, *z]).collect(),
                        normals: Vec::new(),
                        tex_coords: Vec::new(),
                        vertex_colors: Vec::new(),
                        faces: mesh.faces.clone(),
                    });
                }
                if keep_clod {
                    for position in &mut clod[0].positions {
                        position[0] += 75.0;
                    }
                    scene.clod_meshes.insert(name, clod);
                }
            });
            let hit = cast_ray(&member, [0.0, 0.0, 2.0], [0.0, 0.0, -1.0], Some(0.5), false);
            assert_eq!(hit_distance(&hit), Some(2.0));
        }
    });
}

#[test]
fn reading_an_animated_models_transform_does_not_move_its_raycast_target() {
    run_test(async {
        let (_player, member) = setup(1.0, [5.0, 0.0, 10.0]);
        let model = reserve_player_mut(|p| {
            let name = Symbol::from_str("track");
            let motion = Symbol::from_str("track_motion");
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let world = member.member_type.as_shockwave3d_mut().unwrap();
            Rc::make_mut(world.parsed_scene.as_mut().unwrap()).motions.push(W3dMotion {
                name: motion,
                tracks: vec![W3dMotionTrack {
                    bone_name: name,
                    keyframes: vec![W3dKeyframe { pos_x: 20.0, scale_x: 2.0, ..Default::default() }],
                }],
            });
            world.runtime_state.bones_players.insert(name, BonesPlayerState {
                animation_playing: true,
                current_motion: Some(motion),
                ..Default::default()
            });
            p.alloc_datum(Datum::Shockwave3dObjectRef(Shockwave3dObjectRef {
                cast_lib: 1,
                cast_member: 1,
                object_type: BuiltInSymbol::Model,
                name,
            }))
        });
        let origin = [30.0, 0.0, 12.0];
        let direction = [0.0, 0.0, -1.0];
        assert_eq!(hit_distance(&cast_ray(&member, origin, direction, Some(1.0), false)), Some(2.0));
        Shockwave3dObjectDatumHandlers::get_prop(&model, "transform").unwrap();
        assert_eq!(hit_distance(&cast_ray(&member, origin, direction, Some(1.0), false)), Some(2.0));
    });
}

#[test]
fn max_distance_uses_world_space_bounds_and_preserves_empty_model_list() {
    run_test(async {
        let (_player, member) = setup(100.0, [1000.0, -500.0, 10.0]);
        let origin = [1000.0, -500.0, 30.0];
        let hit = cast_ray(&member, origin, [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
        let hit = cast_ray(&member, origin, [0.0, 0.0, -1.0], Some(2.0), true);
        assert_eq!(hit_distance(&hit), None);
    });
}

#[test]
fn max_distance_does_not_apply_a_world_cutoff_to_scaled_local_geometry() {
    run_test(async {
        let (_player, member) = setup(100.0, [0.0; 3]);
        reserve_player_mut(|p| {
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let CastMemberType::Shockwave3d(world) = &mut member.member_type else { panic!("expected world") };
            let mut transform = IDENTITY;
            transform[0] = 0.1;
            transform[5] = 0.2;
            transform[10] = 0.1;
            world.runtime_state.node_transforms.insert(Symbol::from_str("track"), transform);
        });
        let hit = cast_ray(&member, [0.0, 0.0, 2.0], [0.0, 0.0, -1.0], Some(0.5), false);
        assert_eq!(hit_distance(&hit), Some(2.0));
    });
}

#[test]
fn immediate_persistent_transform_write_updates_bounds_and_triangle_placement() {
    run_test(async {
        let (_player, member) = setup(100.0, [0.0; 3]);
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
        reserve_player_mut(|p| {
            let datum = p.alloc_datum(Datum::transform3d(IDENTITY.map(f64::from)));
            let position = p.alloc_datum(Datum::Vector([1000.0, 0.0, 10.0]));
            Transform3dDatumHandlers::set_prop(p, &datum, Symbol::from_str("position"), &position).unwrap();
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let CastMemberType::Shockwave3d(world) = &mut member.member_type else { panic!("expected world") };
            world.runtime_state.node_transform_datums.insert(Symbol::from_str("track"), datum);
        });
        let hit = cast_ray(&member, [1000.0, 0.0, 30.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
    });
}

#[test]
fn geometry_mutation_invalidates_cached_bounding_spheres() {
    run_test(async {
        let (_player, member) = setup(1.0, [0.0; 3]);
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), None);
        reserve_player_mut(|p| {
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let CastMemberType::Shockwave3d(world) = &mut member.member_type else { panic!("expected world") };
            let scene = Rc::make_mut(world.parsed_scene.as_mut().unwrap());
            for position in &mut scene.clod_meshes.get_mut(&Symbol::from_str("track")).unwrap()[0].positions {
                position[0] *= 100.0;
                position[1] *= 100.0;
            }
        });
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
    });
}

#[test]
fn parent_transform_changes_invalidate_bounds_and_move_the_ray_target() {
    run_test(async {
        let (_player, member) = setup(100.0, [0.0; 3]);
        reserve_player_mut(|p| {
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let CastMemberType::Shockwave3d(world) = &mut member.member_type else { panic!("expected world") };
            let scene = Rc::make_mut(world.parsed_scene.as_mut().unwrap());
            scene.nodes[0].parent_name = Symbol::from_str("parent");
            scene.nodes.push(W3dNode {
                name: Symbol::from_str("parent"),
                parent_name: Symbol::from_str("world"),
                transform: IDENTITY,
                ..Default::default()
            });
        });
        let hit = cast_ray(&member, [0.0, 0.0, 20.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
        reserve_player_mut(|p| {
            let mut transform = IDENTITY.map(|value| value as f64);
            transform[0] = 2.0;
            let datum = p.alloc_datum(Datum::transform3d(transform));
            let position = p.alloc_datum(Datum::Vector([1000.0, 0.0, 10.0]));
            Transform3dDatumHandlers::set_prop(p, &datum, Symbol::from_str("position"), &position).unwrap();
            let member = p.movie.cast_manager.find_mut_member_by_ref(&cast_member_ref(1, 1)).unwrap();
            let CastMemberType::Shockwave3d(world) = &mut member.member_type else { panic!("expected world") };
            world.runtime_state.node_transform_datums.insert(Symbol::from_str("parent"), datum);
        });
        let hit = cast_ray(&member, [1000.0, 0.0, 30.0], [0.0, 0.0, -1.0], Some(2.0), false);
        assert_eq!(hit_distance(&hit), Some(20.0));
    });
}

#[test]
fn generic_raycaster_keeps_its_triangle_distance_cutoff() {
    run_test(async {
        let (_player, _) = setup(100.0, [0.0; 3]);
        reserve_player_ref(|p| {
            use vm_rust::director::chunks::w3d::raycast::{Ray, raycast_scene_multi};
            let world = p.movie.cast_manager.find_member_by_ref(&cast_member_ref(1, 1)).unwrap()
                .member_type.as_shockwave3d().unwrap();
            let scene = world.parsed_scene.as_ref().unwrap();
            let ray = Ray { origin: [0.0, 0.0, 20.0], direction: [0.0, 0.0, -1.0] };
            assert!(raycast_scene_multi(&ray, scene, 2.0, 1, None, None, None).is_empty());
            let hits = raycast_scene_multi(&ray, scene, 21.0, 1, None, None, None);
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].distance, 20.0);
        });
    });
}
