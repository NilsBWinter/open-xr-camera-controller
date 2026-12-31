#!/usr/bin/env bash
# Builds the SteamVR driver and registers its folder with SteamVR, so SteamVR
# loads it next time it starts. `--remove` unregisters it again. Works in the
# repository (builds the driver first) and in an unpacked release, where the
# driver folder oxr_camera/ sits next to this script.
#
# SteamVR keeps its driver list in openvrpaths.vrpath ("external_drivers").
# The native Steam package keeps it in ~/.config/openvr, the Steam snap in its
# own home; both are updated, with a backup next to each before every
# change. Close SteamVR first: it may rewrite the file while running.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
if [ -d "$HERE/oxr_camera" ]; then
  DRIVER_DIR="$HERE/oxr_camera" # unpacked release
  BUILD=
else
  cd "$HERE/.."
  DRIVER_DIR="$(pwd)/vr-driver/oxr_camera"
  BUILD=1
fi

# Every SteamVR registry found: the native Steam package and the Steam snap
# (the snap can't drive the headset display, see the project skill).
VRPATHS=()
for candidate in \
  "$HOME/.config/openvr/openvrpaths.vrpath" \
  "$HOME/snap/steam/common/.config/openvr/openvrpaths.vrpath"; do
  if [ -f "$candidate" ]; then
    VRPATHS+=("$candidate")
  fi
done
if [ ${#VRPATHS[@]} -eq 0 ]; then
  echo "openvrpaths.vrpath not found: start SteamVR once, then run this again." >&2
  exit 1
fi

if pgrep -x vrserver >/dev/null; then
  echo "SteamVR is running: close it first, then run this again." >&2
  exit 1
fi

ACTION=add
if [ "${1:-}" = "--remove" ]; then
  ACTION=remove
elif [ -n "$BUILD" ]; then
  make -C vr-driver
fi

for VRPATH in "${VRPATHS[@]}"; do
cp "$VRPATH" "$VRPATH.bak"
python3 -I - "$VRPATH" "$DRIVER_DIR" "$ACTION" <<'EOF2'
import json, sys
path, driver, action = sys.argv[1:]
with open(path) as f:
    data = json.load(f)
drivers = [d for d in (data.get("external_drivers") or []) if d != driver]
if action == "add":
    drivers.append(driver)
data["external_drivers"] = drivers or None
with open(path, "w") as f:
    json.dump(data, f, indent="\t")
print(("Registered " if action == "add" else "Unregistered ") + driver)
print("in " + path)
EOF2
done
