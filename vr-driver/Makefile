# Builds the SteamVR driver into oxr_camera/, the folder registered with
# SteamVR (see scripts/register-vr-driver.sh).
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -fPIC -fvisibility=hidden
# Static C++ runtime: SteamVR runs inside the Steam runtime, whose libstdc++
# can be older than the one this is built with.
LDFLAGS ?= -static-libstdc++ -static-libgcc
OUT := oxr_camera/bin/linux64/driver_oxr_camera.so

$(OUT): src/driver.cpp third_party/openvr/openvr_driver.h
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -isystem third_party/openvr -shared -o $@ src/driver.cpp $(LDFLAGS)

.PHONY: clean
clean:
	rm -f $(OUT)
