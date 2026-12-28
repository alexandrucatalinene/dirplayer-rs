#![cfg(not(target_arch = "wasm32"))]

use vm_rust::{
    director::lingo::datum::Datum,
    player::{
        handlers::datum_handlers::transform3d::{Transform3dDatumHandlers, euler_to_matrix, take_dirty_ids},
        reserve_player_mut,
        symbols::{symbol::Symbol, symbol_table::init_symbol_table},
        testing::{TestPlayer, run_test},
    },
};

const MATRIX: [f64; 16] = [
    2.0, 0.0, 0.0, 0.0,
    0.0, 3.0, 0.0, 0.0,
    0.0, 0.0, 4.0, 0.0,
    10.0, 20.0, 30.0, 1.0,
];

#[test]
fn indexed_rotation_write_preserves_position_scale_and_marks_transform_dirty() {
    run_test(async {
        init_symbol_table();
        let _player = TestPlayer::new();
        let (transform, args) = reserve_player_mut(|p| {
            (
                p.alloc_datum(Datum::transform3d(MATRIX)),
                vec![
                    p.alloc_datum(Datum::Symbol(Symbol::from_str("rotation"))),
                    p.alloc_datum(Datum::Int(3)),
                    p.alloc_datum(Datum::Float(45.0)),
                ],
            )
        });
        reserve_player_mut(|p| {
            let rotation = p.alloc_datum(Datum::Vector([10.0, 20.0, 30.0]));
            Transform3dDatumHandlers::set_prop(p, &transform, Symbol::from_str("rotation"), &rotation).unwrap();
        });
        take_dirty_ids();
        Transform3dDatumHandlers::call(&transform, Symbol::from_str("setProp"), &args).unwrap();
        assert!(take_dirty_ids().contains(&transform.unwrap()));
        reserve_player_mut(|p| {
            for (name, expected) in [
                ("position", [10.0, 20.0, 30.0]),
                ("scale", [2.0, 3.0, 4.0]),
                ("rotation", [10.0, 20.0, 45.0]),
            ] {
                let Datum::Vector(actual) = Transform3dDatumHandlers::get_prop(p, &transform, Symbol::from_str(name)).unwrap() else { panic!("expected vector") };
                for i in 0..3 {
                    assert!((actual[i] - expected[i]).abs() < 1e-8, "{name}: {actual:?}");
                }
            }
        });
    });
}

#[test]
fn indexed_z_rotation_reads_back_correctly_at_gimbal_lock() {
    run_test(async {
        init_symbol_table();
        let _player = TestPlayer::new();
        let rotation = Symbol::from_str("rotation");
        for pitch in [-90.0, 90.0] {
            let (transform, args) = reserve_player_mut(|p| (
                p.alloc_datum(Datum::transform3d(euler_to_matrix(0.0, pitch, 30.0))),
                vec![
                    p.alloc_datum(Datum::Symbol(rotation)),
                    p.alloc_datum(Datum::Int(3)),
                    p.alloc_datum(Datum::Float(45.0)),
                ],
            ));
            Transform3dDatumHandlers::call(&transform, Symbol::from_str("setProp"), &args).unwrap();
            reserve_player_mut(|p| {
                let Datum::Vector(angles) = Transform3dDatumHandlers::get_prop(p, &transform, rotation).unwrap() else { panic!("expected vector") };
                assert!((angles[1] - pitch).abs() < 1e-8, "{angles:?}");
                assert!((angles[2] - 45.0).abs() < 1e-8, "{angles:?}");
            });
        }
    });
}

#[test]
fn indexed_position_and_scale_writes_update_only_the_selected_component() {
    run_test(async {
        init_symbol_table();
        let _player = TestPlayer::new();
        for (name, index, value, expected) in [
            ("position", 2, 60.0, [10.0, 60.0, 30.0]),
            ("scale", 1, 5.0, [5.0, 3.0, 4.0]),
        ] {
            let (transform, args) = reserve_player_mut(|p| (
                p.alloc_datum(Datum::transform3d(MATRIX)),
                vec![
                    p.alloc_datum(Datum::Symbol(Symbol::from_str(name))),
                    p.alloc_datum(Datum::Int(index)),
                    p.alloc_datum(Datum::Float(value)),
                ],
            ));
            Transform3dDatumHandlers::call(&transform, Symbol::from_str("setProp"), &args).unwrap();
            reserve_player_mut(|p| {
                let actual = Transform3dDatumHandlers::get_prop(p, &transform, Symbol::from_str(name)).unwrap();
                assert!(matches!(actual, Datum::Vector(vector) if vector == expected));
            });
        }
    });
}

#[test]
fn transform_set_prop_accepts_whole_vectors_and_rejects_bad_indices_without_mutation() {
    run_test(async {
        init_symbol_table();
        let _player = TestPlayer::new();
        let transform = reserve_player_mut(|p| p.alloc_datum(Datum::transform3d(MATRIX)));
        for index in [-1, 0, 4] {
            let args = reserve_player_mut(|p| vec![
                p.alloc_datum(Datum::Symbol(Symbol::from_str("rotation"))),
                p.alloc_datum(Datum::Int(index)),
                p.alloc_datum(Datum::Int(90)),
            ]);
            assert!(Transform3dDatumHandlers::call(&transform, Symbol::from_str("setProp"), &args).is_err());
            reserve_player_mut(|p| assert!(matches!(p.get_datum(&transform), Datum::Transform3d(m) if **m == MATRIX)));
        }
        let args = reserve_player_mut(|p| vec![
            p.alloc_datum(Datum::Symbol(Symbol::from_str("position"))),
            p.alloc_datum(Datum::Vector([1.0, 2.0, 3.0])),
        ]);
        Transform3dDatumHandlers::call(&transform, Symbol::from_str("setProp"), &args).unwrap();
        reserve_player_mut(|p| {
            let position = Transform3dDatumHandlers::get_prop(p, &transform, Symbol::from_str("position")).unwrap();
            assert!(matches!(position, Datum::Vector(vector) if vector == [1.0, 2.0, 3.0]));
        });
    });
}
