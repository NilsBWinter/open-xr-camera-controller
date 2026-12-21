# Builds the SteamVR driver into oxr_camera/, the folder registered with
# SteamVR (see scripts/register-vr-driver.sh).
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -fPIC -fvisibility=hidden
# Static C++ runtime: SteamVR runs inside the Steam runtime, whose libstdc++
# can be older than the one this is built with.
LDFLAGS ?= -static-libstdc++ -static-libgcc
OUT := oxr_camera/bin/linux64/driver_oxr_camera.so

SAMPLES := third_party/openvr_samples
INCLUDES := -isystem third_party/openvr -isystem $(SAMPLES)

# Valve's sample code is kept unmodified (see its README); its warnings are
# silenced (-w) instead of patched.
$(OUT): src/driver.cpp $(SAMPLES)/hand_simulation.cpp $(SAMPLES)/hand_simulation.h \
		$(SAMPLES)/vrmath.h third_party/openvr/openvr_driver.h
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $(OUT).driver.o src/driver.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -w -c -o $(OUT).hand.o $(SAMPLES)/hand_simulation.cpp
	$(CXX) -shared -o $@ $(OUT).driver.o $(OUT).hand.o $(LDFLAGS)
	rm -f $(OUT).driver.o $(OUT).hand.o

.PHONY: clean
clean:
	rm -f $(OUT)
