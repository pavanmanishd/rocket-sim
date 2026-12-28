//! Assemble the self-contained HTML page (styles, script and data inline).

use crate::data::Document;

const TEMPLATE: &str = include_str!("../assets/index.html");
const STYLE: &str = include_str!("../assets/style.css");
const SCRIPT: &str = include_str!("../assets/app.js");

/// Render the page. `<`, `>` and `&` in the JSON payload are escaped so the
/// data can never terminate the inline script element.
pub fn render(doc: &Document) -> Result<String, String> {
    let json = serde_json::to_string(doc).map_err(|e| e.to_string())?;
    let json = json
        .replace('<', "\\u003c")
        .replace('>', "\\u003e")
        .replace('&', "\\u0026");
    Ok(TEMPLATE
        .replace("/*__STYLE__*/", STYLE)
        .replace("/*__SCRIPT__*/", SCRIPT)
        .replace("\"__DATA__\"", &json))
}

/// Element ids the script relies on; `--check` verifies they are present.
pub const REQUIRED_IDS: [&str; 10] = [
    "gl",
    "overlay",
    "dispersion",
    "plots",
    "play",
    "scrub",
    "speed",
    "hud",
    "faults",
    "summary",
];
