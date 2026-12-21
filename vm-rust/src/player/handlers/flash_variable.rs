use crate::director::lingo::datum::Datum;
use wasm_bindgen::JsValue;

enum FlashScalar {
    String(String),
    Boolean(bool),
    Number(f64),
}

fn scalar_to_datum(value: FlashScalar) -> Datum {
    match value {
        FlashScalar::String(s) => Datum::String(s),
        FlashScalar::Boolean(b) => Datum::Int(if b { 1 } else { 0 }),
        FlashScalar::Number(n) if n.fract() == 0.0 && n.abs() < i32::MAX as f64 => Datum::Int(n as i32),
        FlashScalar::Number(n) => Datum::Float(n),
    }
}

pub(super) fn value_to_datum(value: &JsValue) -> Option<Datum> {
    let scalar = if let Some(s) = value.as_string() {
        FlashScalar::String(s)
    } else if let Some(b) = value.as_bool() {
        FlashScalar::Boolean(b)
    } else if let Some(n) = value.as_f64() {
        FlashScalar::Number(n)
    } else {
        return None;
    };
    Some(scalar_to_datum(scalar))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_variable_booleans_are_strings() {
        assert!(matches!(scalar_to_datum(FlashScalar::Boolean(true)), Datum::String(s) if s == "true"));
        assert!(matches!(scalar_to_datum(FlashScalar::Boolean(false)), Datum::String(s) if s == "false"));
    }
}
