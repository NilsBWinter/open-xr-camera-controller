//! Mapping profiles: named sets of bindings, so each game can have its own
//! mapping. "Default" is built in ([`default_bindings`]); others are TOML
//! files in `$XDG_CONFIG_HOME/open-xr-camera-controller/profiles/`, edited
//! by hand for now (format: see [`to_toml`] and [`Binding`]).

use std::path::PathBuf;

use anyhow::{Context, Result, ensure};
use serde::Deserialize;

use crate::mapping::{Binding, ControlKind, Target, default_bindings};
use crate::settings;
use crate::signals::Signal;

pub const BUILT_IN: &str = "Default";

/// A profile the user can pick.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileEntry {
    pub name: String,
    /// `None` for the built-in default.
    pub path: Option<PathBuf>,
}

impl ProfileEntry {
    pub fn built_in() -> Self {
        Self {
            name: BUILT_IN.into(),
            path: None,
        }
    }
}

pub fn profiles_dir() -> Option<PathBuf> {
    settings::config_dir().map(|d| d.join("profiles"))
}

/// The built-in default, then every `*.toml` in the profiles folder by name.
pub fn list() -> Vec<ProfileEntry> {
    let mut files: Vec<ProfileEntry> = profiles_dir()
        .and_then(|dir| std::fs::read_dir(dir).ok())
        .into_iter()
        .flatten()
        .filter_map(|e| {
            let path = e.ok()?.path();
            (path.extension()? == "toml").then_some(())?;
            let name = path.file_stem()?.to_string_lossy().into_owned();
            Some(ProfileEntry {
                name,
                path: Some(path),
            })
        })
        .collect();
    files.sort_by_key(|p| p.name.to_lowercase());
    let mut all = vec![ProfileEntry::built_in()];
    all.extend(files);
    all
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ProfileFile {
    /// Free text for the reader of the file.
    #[serde(default)]
    #[allow(dead_code)]
    description: Option<String>,
    #[serde(rename = "binding", default)]
    bindings: Vec<Binding>,
}

pub fn parse(text: &str) -> Result<Vec<Binding>> {
    let file: ProfileFile = toml::from_str(text)?;
    ensure!(!file.bindings.is_empty(), "the profile has no [[binding]]");
    Ok(file.bindings)
}

pub fn load(entry: &ProfileEntry) -> Result<Vec<Binding>> {
    let Some(path) = &entry.path else {
        return Ok(default_bindings());
    };
    let text =
        std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    parse(&text).with_context(|| format!("profile \"{}\" ({})", entry.name, path.display()))
}

/// A profile file for `bindings`, with a header explaining the format.
pub fn to_toml(bindings: &[Binding]) -> String {
    let signals: Vec<String> = Signal::all().iter().map(|s| s.key()).collect();
    let targets: Vec<&str> = Target::ALL.iter().map(|t| t.key()).collect();
    let mut out = String::from(
        "# Open XR Camera Controller mapping profile.\n\
         # Each [[binding]] lets one body signal drive one gamepad control:\n\
         #   signal = which body measurement (list below)\n\
         #   target = which gamepad control (list below)\n\
         #   button = { on = .., off = .., hold = seconds }\n\
         #            pressed when the signal reaches `on`, released when it passes `off`\n\
         #            (on > off: high values press, on < off: low values press);\n\
         #            hold = how long it must stay on before pressing (optional)\n\
         #   axis   = { from = .., to = .., bipolar = true/false, deadzone = 0..1, recenter = seconds }\n\
         #            maps signal `from`..`to` to the stick (-1..1 when bipolar) or trigger (0..1)\n\
         # Several bindings may drive the same target. After editing, save the file and\n\
         # press ⟳ next to the profile picker.\n#\n",
    );
    out += &wrapped_list("# Signals: ", &signals);
    out += &wrapped_list("# Targets: ", &targets);
    out += "\ndescription = \"\"\n";
    for b in bindings {
        out += &format!(
            "\n[[binding]]\nsignal = \"{}\"\ntarget = \"{}\"\n",
            b.signal.key(),
            b.target.key()
        );
        out += &match b.kind {
            ControlKind::Button { on, off, hold } => {
                format!("button = {{ on = {on}, off = {off}, hold = {hold} }}\n")
            }
            ControlKind::Axis {
                from,
                to,
                bipolar,
                deadzone,
                recenter,
            } => format!(
                "axis = {{ from = {from}, to = {to}, bipolar = {bipolar}, \
                 deadzone = {deadzone}, recenter = {recenter} }}\n"
            ),
        };
    }
    out
}

fn wrapped_list(prefix: &str, items: &[impl AsRef<str>]) -> String {
    let mut out = String::new();
    let mut line = prefix.to_string();
    for (i, item) in items.iter().enumerate() {
        let item = item.as_ref();
        let sep = if i + 1 < items.len() { ", " } else { "" };
        if line.len() + item.len() + sep.len() > 100 {
            out += line.trim_end();
            out += "\n";
            line = "#   ".into();
        }
        line += item;
        line += sep;
    }
    out + &line + "\n"
}

/// Saves `bindings` as a new profile file named after `name` (with a number
/// added if taken) and returns it, as a starting point for editing.
pub fn save_copy(name: &str, bindings: &[Binding]) -> Result<ProfileEntry> {
    let dir = profiles_dir().context("no config folder (HOME not set)")?;
    std::fs::create_dir_all(&dir).with_context(|| format!("creating {}", dir.display()))?;
    let base: String = name
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || c == '-' || c == '_' {
                c.to_ascii_lowercase()
            } else {
                '-'
            }
        })
        .collect();
    let (name, path) = (1..)
        .map(|n| {
            let name = if n == 1 {
                format!("{base}-copy")
            } else {
                format!("{base}-copy-{n}")
            };
            let path = dir.join(format!("{name}.toml"));
            (name, path)
        })
        .find(|(_, path)| !path.exists())
        .expect("an unused name");
    std::fs::write(&path, to_toml(bindings))
        .with_context(|| format!("writing {}", path.display()))?;
    Ok(ProfileEntry {
        name,
        path: Some(path),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_profile_survives_a_round_trip_through_toml() {
        let text = to_toml(&default_bindings());
        assert_eq!(parse(&text).unwrap(), default_bindings());
    }

    #[test]
    fn every_signal_key_parses_back() {
        for s in Signal::all() {
            assert_eq!(Signal::from_key(&s.key()), Some(s), "{}", s.key());
        }
        let keys: std::collections::HashSet<String> =
            Signal::all().iter().map(|s| s.key()).collect();
        assert_eq!(keys.len(), Signal::all().len(), "keys must be unique");
    }

    #[test]
    fn hand_written_profile_with_integers_and_defaults() {
        let bindings = parse(
            r#"
            [[binding]]
            signal = "jump"
            target = "a"
            button = { on = 0.25, off = 0.12 }

            [[binding]]
            signal = "lean"
            target = "left_stick_x"
            axis = { from = -1, to = 1, bipolar = true }
            "#,
        )
        .unwrap();
        assert_eq!(
            bindings[0].kind,
            ControlKind::Button {
                on: 0.25,
                off: 0.12,
                hold: 0.0
            }
        );
        assert_eq!(
            bindings[1].kind,
            ControlKind::Axis {
                from: -1.0,
                to: 1.0,
                bipolar: true,
                deadzone: 0.0,
                recenter: 0.0
            }
        );
    }

    #[test]
    fn mistakes_are_reported_with_the_valid_names() {
        let err =
            parse("[[binding]]\nsignal = \"jumpp\"\ntarget = \"a\"\nbutton = { on = 1, off = 0 }")
                .unwrap_err();
        let msg = format!("{err:#}");
        assert!(
            msg.contains("unknown signal \"jumpp\"") && msg.contains("arm_raise.right"),
            "{msg}"
        );
        assert!(parse("").is_err(), "an empty profile is refused");
        let typo =
            parse("[[binding]]\nsignal = \"jump\"\ntarget = \"a\"\nbutton = { on = 1, of = 0 }");
        assert!(typo.is_err(), "unknown field in button");
    }
}
