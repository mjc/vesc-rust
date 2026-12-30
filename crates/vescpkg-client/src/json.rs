//! Shared strict JSON object validation helpers for host client documents and profiles.

use serde_json::{Map, Value};

pub(crate) fn required_str<'a, E>(
    obj: &'a Map<String, Value>,
    key: &str,
    make_err: impl FnOnce(String) -> E,
) -> Result<&'a str, E> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| make_err(format!("missing string field `{key}`")))
}

pub(crate) fn reject_unknown_keys<E>(
    obj: &Map<String, Value>,
    allowed: &[&str],
    context: Option<&str>,
    make_err: impl FnOnce(String) -> E,
) -> Result<(), E> {
    for key in obj.keys() {
        if !allowed.contains(&key.as_str()) {
            let message = match context {
                Some(ctx) => format!("unknown field `{key}` in {ctx}"),
                None => format!("unknown field `{key}`"),
            };
            return Err(make_err(message));
        }
    }
    Ok(())
}
