#!/usr/bin/env bash
# Builds the SteamVR driver and registers its folder with SteamVR, so SteamVR
# loads it next time it starts. `--remove` unregisters it again.
#
# SteamVR keeps its driver list in openvrpaths.vrpath ("external_drivers").
# With the Steam snap that file lives inside the snap's home; a backup is
# written next to it before every change. Close SteamVR first: it may
# rewrite the file while running.
set -euo pipefail
cd "$(dirname "$0")/.."

DRIVER_DIR="$(pwd)/vr-driver/oxr_camera"

VRPATH=""
for candidate in \
  "$HOME/snap/steam/common/.config/openvr/openvrpaths.vrpath" \
  "$HOME/.config/openvr/openvrpaths.vrpath"; do
  if [ -f "$candidate" ]; then
    VRPATH="$candidate"
    break
  fi
done
if [ -z "$VRPATH" ]; then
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
else
  make -C vr-driver
fi

cp "$VRPATH" "$VRPATH.bak"
python3 -I - "$VRPATH" "$DRIVER_DIR" "$ACTION" <<'EOF'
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
EOF
