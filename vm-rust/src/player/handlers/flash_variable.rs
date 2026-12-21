use crate::director::lingo::datum::Datum;
use wasm_bindgen::JsValue;

enum FlashValue {
    String(String),
    Boolean(bool),
    Number(f64),
    Other,
}

fn convert(value: FlashValue, as_object: bool) -> Option<Datum> {
    match value {
        FlashValue::String(s) if as_object && (s.starts_with("[object ") || s.starts_with("[type ")) => None,
        FlashValue::String(s) => Some(Datum::String(s)),
        FlashValue::Boolean(b) if as_object => Some(Datum::Int(i32::from(b))),
        FlashValue::Boolean(b) => Some(Datum::String(b.to_string())),
        FlashValue::Number(n) if !as_object => Some(Datum::String(n.to_string())),
        FlashValue::Number(n) if n.fract() == 0.0 && n >= i32::MIN as f64 && n <= i32::MAX as f64 => Some(Datum::Int(n as i32)),
        FlashValue::Number(n) => Some(Datum::Float(n)),
        FlashValue::Other => None,
    }
}

pub(super) fn value_to_datum(value: &JsValue, as_object: bool) -> Option<Datum> {
    let value = if let Some(s) = value.as_string() {
        FlashValue::String(s)
    } else if let Some(b) = value.as_bool() {
        FlashValue::Boolean(b)
    } else if let Some(n) = value.as_f64() {
        FlashValue::Number(n)
    } else {
        FlashValue::Other
    };
    convert(value, as_object)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_variable_booleans_are_strings() {
        assert!(matches!(convert(FlashValue::Boolean(true), false), Some(Datum::String(s)) if s == "true"));
        assert!(matches!(convert(FlashValue::Boolean(false), false), Some(Datum::String(s)) if s == "false"));
    }

    #[test]
    fn object_mode_returns_primitive_booleans_as_integers() {
        assert!(matches!(convert(FlashValue::Boolean(true), true), Some(Datum::Int(1))));
        assert!(matches!(convert(FlashValue::Boolean(false), true), Some(Datum::Int(0))));
    }

    #[test]
    fn numbers_follow_the_requested_mode() {
        assert!(matches!(convert(FlashValue::Number(1.0), false), Some(Datum::String(s)) if s == "1"));
        assert!(matches!(convert(FlashValue::Number(1.0), true), Some(Datum::Int(1))));
        assert!(matches!(convert(FlashValue::Number(2.5), false), Some(Datum::String(s)) if s == "2.5"));
        assert!(matches!(convert(FlashValue::Number(2.5), true), Some(Datum::Float(n)) if n == 2.5));
    }

    #[test]
    fn numeric_strings_still_compare_to_integers() {
        let allocator = crate::player::allocator::DatumAllocator::default();
        let value = convert(FlashValue::String("1".into()), false).unwrap();
        assert!(crate::player::compare::datum_equals(&value, &Datum::Int(1), &allocator).unwrap());
        let value = convert(FlashValue::Number(1.0), false).unwrap();
        assert!(crate::player::compare::datum_equals(&value, &Datum::Int(1), &allocator).unwrap());
    }

    #[test]
    fn strings_are_preserved_and_object_coercions_remain_handles() {
        assert!(matches!(convert(FlashValue::String("00".into()), false), Some(Datum::String(s)) if s == "00"));
        assert!(matches!(convert(FlashValue::String("1".into()), true), Some(Datum::String(s)) if s == "1"));
        assert!(convert(FlashValue::String("[object MovieClip]".into()), true).is_none());
        assert!(convert(FlashValue::String("[type Object]".into()), true).is_none());
        assert!(convert(FlashValue::Other, true).is_none());
        assert!(convert(FlashValue::Other, false).is_none());
    }
}
