//! Mapping profiles: named sets of bindings, so each game can have its own
//! mapping. "Default" (gamepad, [`default_bindings`]) and "VR" (VR
//! controllers, [`vr_bindings`]) are built in and read-only; others are TOML
//! files in `$XDG_CONFIG_HOME/open-xr-camera-controller/profiles/`, edited
//! by hand for now (format: see [`to_toml`] and [`Binding`]).

use std::path::PathBuf;

use anyhow::{Context, Result, ensure};
use serde::Deserialize;

use crate::mapping::{Binding, ControlKind, Target, default_bindings, vr_bindings};
use crate::settings;
use crate::signals::Signal;

pub const BUILT_IN: &str = "Default";
pub const BUILT_IN_VR: &str = "VR";
/// The built-in presets, in picker order.
const BUILT_INS: [&str; 2] = [BUILT_IN, BUILT_IN_VR];

/// The bindings of a built-in preset (the gamepad default for unknown names).
fn built_in_bindings(name: &str) -> Vec<Binding> {
    if name == BUILT_IN_VR {
        vr_bindings()
    } else {
        default_bindings()
    }
}

/// A profile the user can pick.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileEntry {
    pub name: String,
    /// `None` for a built-in preset.
    pub path: Option<PathBuf>,
}

impl ProfileEntry {
    /// The built-in gamepad default.
    pub fn built_in() -> Self {
        Self::built_in_named(BUILT_IN)
    }

    fn built_in_named(name: &str) -> Self {
        Self {
            name: name.into(),
            path: None,
        }
    }
}

pub fn profiles_dir() -> Option<PathBuf> {
    settings::config_dir().map(|d| d.join("profiles"))
}

/// The built-in presets, then every `*.toml` in the profiles folder by name.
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
    let mut all: Vec<ProfileEntry> = BUILT_INS
        .iter()
        .map(|n| ProfileEntry::built_in_named(n))
        .collect();
    all.extend(files);
    all
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ProfileFile {
    /// Free text for the reader of the file, kept when the app saves.
    #[serde(default)]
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
        return Ok(built_in_bindings(&entry.name));
    };
    let text =
        std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    parse(&text).with_context(|| format!("profile \"{}\" ({})", entry.name, path.display()))
}

/// A profile file for `bindings`, with a header explaining the format.
pub fn to_toml(bindings: &[Binding], description: &str) -> String {
    let signals: Vec<String> = Signal::all().iter().map(|s| s.key()).collect();
    let targets: Vec<&str> = Target::ALL.iter().map(|t| t.key()).collect();
    let mut out = String::from(
        "# Open XR Camera Controller mapping profile.\n\
         # Each [[binding]] lets one body signal drive one gamepad or VR control:\n\
         #   signal = which body measurement (list below)\n\
         #   target = which gamepad or VR controller input (list below)\n\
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
    out += &format!(
        "\ndescription = {}\n",
        toml::Value::String(description.to_string())
    );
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

/// Checks a name for a new or renamed preset: usable as a file name, not
/// the built-in one, and not taken (ignoring case, so "racing" and "Racing"
/// can't both exist). `own` is the preset being renamed, if any.
pub fn validate_name(name: &str, own: Option<&ProfileEntry>) -> Result<String> {
    let name = name.trim();
    ensure!(!name.is_empty(), "Enter a name");
    ensure!(
        name.chars().count() <= 60,
        "The name is too long (max. 60 characters)"
    );
    ensure!(
        !name.starts_with('.') && !name.contains(['/', '\\', ':', '*', '?', '"', '<', '>', '|']),
        "The name can't contain / \\ : * ? \" < > | or start with a dot"
    );
    let taken = list().into_iter().any(|p| {
        p.name.to_lowercase() == name.to_lowercase()
            && (p.path.is_none() || own.is_none_or(|o| o.path != p.path))
    });
    ensure!(!taken, "A preset named \"{name}\" already exists");
    Ok(name.to_string())
}

/// Saves `bindings` as a new preset file and returns it.
pub fn create(name: &str, bindings: &[Binding]) -> Result<ProfileEntry> {
    let name = validate_name(name, None)?;
    let dir = profiles_dir().context("no config folder (HOME not set)")?;
    std::fs::create_dir_all(&dir).with_context(|| format!("creating {}", dir.display()))?;
    let path = dir.join(format!("{name}.toml"));
    std::fs::write(&path, to_toml(bindings, ""))
        .with_context(|| format!("writing {}", path.display()))?;
    Ok(ProfileEntry {
        name,
        path: Some(path),
    })
}

/// Renames a preset file; the built-in one can't be renamed.
pub fn rename(entry: &ProfileEntry, new_name: &str) -> Result<ProfileEntry> {
    let path = entry
        .path
        .as_ref()
        .context("the original preset can't be renamed")?;
    let name = validate_name(new_name, Some(entry))?;
    let new_path = path.with_file_name(format!("{name}.toml"));
    std::fs::rename(path, &new_path).with_context(|| format!("renaming {}", path.display()))?;
    Ok(ProfileEntry {
        name,
        path: Some(new_path),
    })
}

/// Deletes a preset file; the built-in one can't be deleted.
pub fn delete(entry: &ProfileEntry) -> Result<()> {
    let path = entry
        .path
        .as_ref()
        .context("the original preset can't be deleted")?;
    std::fs::remove_file(path).with_context(|| format!("deleting {}", path.display()))
}

/// The original values for a binding: the built-in binding (from any
/// built-in preset) with the same signal and target, if there is one.
pub fn original_kind(binding: &Binding) -> Option<ControlKind> {
    BUILT_INS
        .iter()
        .flat_map(|n| built_in_bindings(n))
        .find(|b| b.signal == binding.signal && b.target == binding.target)
        .map(|b| b.kind)
}

/// Writes `bindings` into the profile's file (the built-in default can't be
/// overwritten: use [`create`]). The file's `description` is kept;
/// comments written by hand are not.
pub fn save(entry: &ProfileEntry, bindings: &[Binding]) -> Result<()> {
    let path = entry
        .path
        .as_ref()
        .context("the built-in profile is read-only")?;
    let description = std::fs::read_to_string(path)
        .ok()
        .and_then(|text| toml::from_str::<ProfileFile>(&text).ok())
        .and_then(|f| f.description)
        .unwrap_or_default();
    std::fs::write(path, to_toml(bindings, &description))
        .with_context(|| format!("writing {}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_profile_survives_a_round_trip_through_toml() {
        let text = to_toml(&default_bindings(), "Say \"hi\"\nsecond line");
        assert_eq!(parse(&text).unwrap(), default_bindings());
        let file: ProfileFile = toml::from_str(&text).unwrap();
        assert_eq!(file.description.unwrap(), "Say \"hi\"\nsecond line");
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
    fn preset_names_must_be_usable_and_free() {
        assert!(validate_name("  ", None).is_err());
        assert!(validate_name("a/b", None).is_err());
        assert!(validate_name(".hidden", None).is_err());
        assert!(
            validate_name("default", None).is_err(),
            "the built-in name is taken"
        );
        assert_eq!(validate_name(" Racing game ", None).unwrap(), "Racing game");
        // Renaming the built-in to its own name is still refused (no file).
        let built_in = ProfileEntry::built_in();
        assert!(validate_name("Default", Some(&built_in)).is_err());
        assert!(
            validate_name("vr", None).is_err(),
            "the VR preset's name too"
        );
    }

    #[test]
    fn the_vr_preset_is_built_in_and_survives_toml() {
        let vr = list().into_iter().find(|p| p.name == BUILT_IN_VR).unwrap();
        assert!(vr.path.is_none());
        let bindings = load(&vr).unwrap();
        assert_eq!(bindings, vr_bindings());
        assert!(bindings.iter().all(|b| b.target.is_vr()));
        assert_eq!(parse(&to_toml(&bindings, "")).unwrap(), bindings);
        assert_eq!(original_kind(&bindings[0]), Some(bindings[0].kind));
    }

    #[test]
    fn every_target_key_parses_back() {
        for t in Target::ALL {
            let text = format!(
                "[[binding]]\nsignal = \"jump\"\ntarget = \"{}\"\nbutton = {{ on = 1, off = 0 }}",
                t.key()
            );
            assert_eq!(parse(&text).unwrap()[0].target, t, "{}", t.key());
        }
    }

    #[test]
    fn original_values_are_found_by_signal_and_target() {
        let mut b = default_bindings()[0].clone();
        let original = b.kind;
        b.kind = ControlKind::Button {
            on: 1.0,
            off: 0.0,
            hold: 0.0,
        };
        assert_eq!(original_kind(&b), Some(original));
        b.target = Target::DPadUp;
        assert_eq!(original_kind(&b), None);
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
