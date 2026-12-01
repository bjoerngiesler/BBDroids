# BBRemotes Simulator -- a simulated D-O (macOS and Linux; SDL3 required: brew install sdl3 / dnf install SDL3-devel).
# Shares Dear ImGui and the 3D view (DroidView) with the Transmitter app, and the transport options with the
# Monaco host tools.
#   make            build bbr_simulator
#   make STATIC=1   release build for Linux: SDL3 and the C++ runtime linked in
#   make check      the C++ port against the browser simulation's core (test/expected.csv), and the Transmitter
#                   (headless) pairing with and driving the simulator (headless) over loopback
#   make reference  regenerate test/expected.csv from reference/dosim.js (needs jsc on macOS, or node)
#   make clean
APP      := bbr_simulator
LIB      := ../../src
HOST     := ../../host
TX       := ../Transmitter
IMGUI    := $(TX)/third_party/imgui
TOOLS    := ../../examples/MonacoHostTools
BUILD    := build
CXX      ?= c++

SDL_CFLAGS := $(shell pkg-config --cflags sdl3 2>/dev/null || (test -d /opt/homebrew/include/SDL3 && echo -I/opt/homebrew/include) || (test -d /usr/local/include/SDL3 && echo -I/usr/local/include))
SDL_LIBS   := $(shell pkg-config --libs sdl3 2>/dev/null || (test -d /opt/homebrew/lib && echo -L/opt/homebrew/lib -Wl,-rpath,/opt/homebrew/lib -lSDL3) || echo -lSDL3)
ifeq ($(STATIC),1)
SDL_LIBS   := $(shell pkg-config --static --libs sdl3)
LDFLAGS    += -static-libstdc++ -static-libgcc
endif

# 32-bit draw list indices: the droid model has more vertices than 16 bits can address
CXXFLAGS := -std=gnu++17 -O2 -g -Wall -Wno-unused -MMD -MP -DBBR_HOST=1 '-DImDrawIdx=unsigned int' -I$(HOST)/include -I$(LIB) \
            -I$(IMGUI) -I$(IMGUI)/backends -I$(TX)/src -I$(TOOLS) -Isrc $(SDL_CFLAGS)
LDFLAGS  += $(SDL_LIBS) -lpthread

LIBSRC   := $(shell find $(LIB) -name '*.cpp') $(HOST)/arduino_host.cpp
IMGUISRC := imgui.cpp imgui_draw.cpp imgui_tables.cpp imgui_widgets.cpp backends/imgui_impl_sdl3.cpp backends/imgui_impl_sdlrenderer3.cpp
APPSRC   := src/main.cpp src/SimLink.cpp src/SimParams.cpp src/SimTelemetry.cpp src/DOSim.cpp src/Course.cpp
OBJ      := $(patsubst ../../%.cpp,$(BUILD)/bbr/%.o,$(LIBSRC)) $(patsubst %.cpp,$(BUILD)/imgui/%.o,$(IMGUISRC)) \
            $(patsubst %.cpp,$(BUILD)/%.o,$(APPSRC)) $(BUILD)/tx/DroidView.o $(BUILD)/tx/UrdfModel.o $(BUILD)/tx/ModelAnimator.o
# Bluetooth LE backend: CoreBluetooth on macOS, BlueZ on Linux (libsystemd), else none. "make BLE=0": without BLE
ifeq ($(shell uname),Darwin)
OBJ      += $(BUILD)/bbr/host/ble_macos.o
LDFLAGS  += -framework CoreBluetooth -framework Foundation -Wl,-sectcreate,__TEXT,__info_plist,$(HOST)/Info.plist
else ifeq ($(BLE)$(shell pkg-config --exists libsystemd && echo yes),yes)
OBJ      += $(BUILD)/bbr/host/ble_bluez.o
CXXFLAGS += $(shell pkg-config --cflags libsystemd)
LDFLAGS  += $(shell pkg-config --libs libsystemd)
else
OBJ      += $(BUILD)/bbr/host/ble_none.o
endif

all: $(APP)

$(BUILD)/bbr/%.o: ../../%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w -c $< -o $@

$(BUILD)/bbr/%.o: ../../%.mm Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -fobjc-arc -w -c $< -o $@

$(BUILD)/imgui/%.o: $(IMGUI)/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w -c $< -o $@

$(BUILD)/tx/%.o: $(TX)/src/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/src/%.o: src/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(APP): $(OBJ)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/dosim_check: test/dosim_check.cpp src/DOSim.cpp src/DOSim.h src/Course.cpp
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -o $@ test/dosim_check.cpp src/DOSim.cpp src/Course.cpp

check: $(APP) $(BUILD)/dosim_check
	@./$(BUILD)/dosim_check test/expected.csv
	@./$(BUILD)/dosim_check --course test/expected_course.csv
	@$(MAKE) -s -C $(TX) bbr_transmitter
	@mkdir -p $(BUILD)/check && rm -f $(BUILD)/check/pairing_*; \
	./$(APP) --headless --loopback --data-dir $(BUILD)/check --name SimCheck --seconds 9 > $(BUILD)/sim.log 2>&1 & simpid=$$!; \
	sleep 1; BBR_UDP_IF=127.0.0.1 $(TX)/bbr_transmitter --headless --loopback --pair SimCheck --seconds 6 > $(BUILD)/tx.log 2>&1; tx=$$?; \
	wait $$simpid; sim=$$?; grep -hE "Paired|SIM done|Transmitter ready" $(BUILD)/tx.log $(BUILD)/sim.log | head -8; \
	if [ $$tx -eq 0 ] && [ $$sim -eq 0 ] && grep -q "remote drove" $(BUILD)/sim.log; then echo "simulator check PASSED"; \
	else echo "simulator check FAILED (transmitter $$tx, simulator $$sim)"; tail -5 $(BUILD)/sim.log; exit 1; fi

JSC := /System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc
reference:
	@if [ -x $(JSC) ]; then $(JSC) reference/scenario.js -- reference/dosim.js > test/expected.csv; else node reference/scenario.js > test/expected.csv; fi
	@if [ -x $(JSC) ]; then $(JSC) reference/scenario.js -- reference/dosim.js course > test/expected_course.csv; else node reference/scenario.js course > test/expected_course.csv; fi
	@echo "test/expected.csv regenerated from reference/dosim.js"

clean:
	rm -rf $(BUILD) $(APP)

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)

.PHONY: all check reference clean
