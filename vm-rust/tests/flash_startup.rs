#![cfg(not(target_arch = "wasm32"))]

use vm_rust::{
    director::lingo::datum::Datum,
    player::{
        handlers::datum_handlers::sprite::SpriteDatumHandlers,
        reserve_player_mut,
        symbols::symbol_table::init_symbol_table,
        testing::{TestPlayer, run_test},
    },
};

#[test]
fn flash_variable_writes_do_not_wait_for_sprite_startup() {
    run_test(async {
        init_symbol_table();
        let _player = TestPlayer::new();
        let sprite = reserve_player_mut(|player| player.alloc_datum(Datum::SpriteRef(7)));
        assert!(!SpriteDatumHandlers::has_async_handler(&sprite, "setVariable").unwrap());
        for name in ["getVariable", "callFunction", "setCallback"] {
            assert!(SpriteDatumHandlers::has_async_handler(&sprite, name).unwrap());
        }
    });
}
