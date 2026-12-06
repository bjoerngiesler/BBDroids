# BBRemotes Simulator -- simulated droids (macOS and Linux; SDL3 required: brew install sdl3 / dnf install SDL3-devel).
# Shares Dear ImGui and the 3D view (DroidView) with Monaco Deck, and the transport options with the
# Monaco host tools. The droids are plugins (include/BBSimPlugin.h), built into droids/.
#   make            build bbr_simulator, the droid plugins (droids/do, droids/bb8) and the batch tools
#   make STATIC=1   release build for Linux: SDL3 and the C++ runtime linked in
#   make check      the C++ ports against the browser simulations' cores (test/expected*.csv), and Monaco Deck
#                   (headless) pairing with and driving the simulator (headless) over loopback, D-O and BB-8
#   make reference  regenerate test/expected*.csv from reference/*.js (needs jsc on macOS, or node)
#   make clean
APP      := bbr_simulator
LIB      := ../../src
HOST     := ../../host
TX       := ../MonacoDeck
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
            -I$(IMGUI) -I$(IMGUI)/backends -I$(TX)/src -I$(TOOLS) -Isrc -Icore -Iinclude $(SDL_CFLAGS)
LDFLAGS  += $(SDL_LIBS) -lpthread
ifneq ($(shell uname),Darwin)
LDFLAGS  += -ldl
endif

# Droid plugins: shared libraries with only the simulation (no BBRemotes, no SDL), loaded at run time
ifeq ($(shell uname),Darwin)
PLUGEXT  := dylib
PLUGFLAGS:= -dynamiclib
else
PLUGEXT  := so
PLUGFLAGS:= -shared
endif
PLUGCXX  := -std=gnu++17 -O2 -g -Wall -Wno-unused -fPIC -fvisibility=hidden -Iinclude -Icore
PLUGINS  := droids/do.$(PLUGEXT) droids/bb8.$(PLUGEXT)
CORESRC  := core/Course.cpp
DOSRC    := plugins/do/DOSim.cpp plugins/do/DOPlugin.cpp
BB8SRC   := plugins/bb8/BB8Sim.cpp plugins/bb8/BB8Plugin.cpp
TOOLSBIN := bbr_simrun $(BUILD)/bb8_robustness

LIBSRC   := $(shell find $(LIB) -name '*.cpp') $(HOST)/arduino_host.cpp
IMGUISRC := imgui.cpp imgui_draw.cpp imgui_tables.cpp imgui_widgets.cpp backends/imgui_impl_sdl3.cpp backends/imgui_impl_sdlrenderer3.cpp
APPSRC   := src/main.cpp src/SimLink.cpp src/SimParams.cpp src/SimTelemetry.cpp core/SimPlugin.cpp core/Course.cpp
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

all: $(APP) $(PLUGINS) $(TOOLSBIN)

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

$(BUILD)/core/%.o: core/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

droids/do.$(PLUGEXT): $(DOSRC) $(CORESRC) plugins/do/DOSim.h include/BBSimPlugin.h core/PluginSupport.h core/Terrain.h Makefile
	@mkdir -p droids
	$(CXX) $(PLUGCXX) $(PLUGFLAGS) -Iplugins/do $(DOSRC) -o $@

droids/bb8.$(PLUGEXT): $(BB8SRC) plugins/bb8/BB8Sim.h include/BBSimPlugin.h core/PluginSupport.h core/Terrain.h Makefile
	@mkdir -p droids
	$(CXX) $(PLUGCXX) $(PLUGFLAGS) -Iplugins/bb8 $(BB8SRC) -o $@

# Batch tools: load the plugins, no BBRemotes, no SDL
bbr_simrun: tools/simrun.cpp core/SimPlugin.cpp core/SimPlugin.h core/Course.cpp include/BBSimPlugin.h Makefile
	$(CXX) $(PLUGCXX) -o $@ tools/simrun.cpp core/SimPlugin.cpp core/Course.cpp -lpthread $(filter -ldl,$(LDFLAGS))

$(BUILD)/bb8_robustness: tools/bb8_robustness.cpp core/SimPlugin.cpp core/SimPlugin.h include/BBSimPlugin.h Makefile
	@mkdir -p $(BUILD)
	$(CXX) $(PLUGCXX) -o $@ tools/bb8_robustness.cpp core/SimPlugin.cpp -lpthread $(filter -ldl,$(LDFLAGS))

$(APP): $(OBJ)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/dosim_check: test/dosim_check.cpp plugins/do/DOSim.cpp plugins/do/DOSim.h core/Course.cpp
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -Icore -Iplugins/do -o $@ test/dosim_check.cpp plugins/do/DOSim.cpp core/Course.cpp

$(BUILD)/bb8sim_check: test/bb8sim_check.cpp plugins/bb8/BB8Sim.cpp plugins/bb8/BB8Sim.h core/Course.cpp
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -Icore -Iplugins/bb8 -o $@ test/bb8sim_check.cpp plugins/bb8/BB8Sim.cpp core/Course.cpp

check: all $(BUILD)/dosim_check $(BUILD)/bb8sim_check
	@./$(BUILD)/dosim_check test/expected.csv
	@./$(BUILD)/dosim_check --course test/expected_course.csv
	@./$(BUILD)/bb8sim_check flat test/expected_bb8.csv
	@./$(BUILD)/bb8sim_check autopos test/expected_bb8_autopos.csv
	@./$(BUILD)/bb8sim_check course test/expected_bb8_course.csv
	@./$(BUILD)/bb8_robustness > $(BUILD)/robustness.txt && diff $(BUILD)/robustness.txt test/expected_bb8_robustness.txt > /dev/null \
	  && echo "bb8 robustness sweep: same as the browser simulation's" || (echo "bb8 robustness sweep FAILED (differs from test/expected_bb8_robustness.txt)"; exit 1)
	@./bbr_simrun do --list > /dev/null && ./bbr_simrun bb8 --list > /dev/null && echo "plugin parameter names: valid" || (echo "plugin parameter names FAILED (bbr_simrun <droid> --list)"; exit 1)
	@$(MAKE) -s -C $(TX) monaco_deck
	@for droid in do bb8; do \
	  mkdir -p $(BUILD)/check && rm -f $(BUILD)/check/pairing_*; \
	  ./$(APP) --droid $$droid --headless --loopback --data-dir $(BUILD)/check --name SimCheck --password check-password --seconds 9 > $(BUILD)/sim.log 2>&1 & simpid=$$!; \
	  sleep 1; BBR_UDP_IF=127.0.0.1 $(TX)/monaco_deck --headless --loopback --password check-password --pair SimCheck --seconds 6 > $(BUILD)/tx.log 2>&1; tx=$$?; \
	  wait $$simpid; sim=$$?; grep -hE "Droid:|Paired|SIM done" $(BUILD)/sim.log $(BUILD)/tx.log | sed 's|(/.*/droids/|(droids/|' | head -4; \
	  if [ $$tx -eq 0 ] && [ $$sim -eq 0 ] && grep -q "remote drove" $(BUILD)/sim.log; then echo "simulator check ($$droid) PASSED"; \
	  else echo "simulator check ($$droid) FAILED (transmitter $$tx, simulator $$sim)"; tail -5 $(BUILD)/sim.log; exit 1; fi; \
	done

JSC := /System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc
reference:
	@if [ -x $(JSC) ]; then $(JSC) reference/scenario.js -- reference/dosim.js > test/expected.csv; else node reference/scenario.js > test/expected.csv; fi
	@if [ -x $(JSC) ]; then $(JSC) reference/scenario.js -- reference/dosim.js course > test/expected_course.csv; else node reference/scenario.js course > test/expected_course.csv; fi
	@for v in flat autopos course; do f=test/expected_bb8_$$v.csv; [ $$v = flat ] && f=test/expected_bb8.csv; \
	  if [ -x $(JSC) ]; then $(JSC) reference/bb8_scenario.js -- reference/bb8sim.js $$v > $$f; else node reference/bb8_scenario.js $$v > $$f; fi; done
	@if [ -x $(JSC) ]; then printf "var module = {exports: {}};\nload('reference/bb8sim.js');\nvar __sim = module.exports;\nvar require = function() { return __sim; };\nvar console = {log: function() { print(Array.prototype.join.call(arguments, ' ')); }};\nload('reference/bb8_robustness.js');\n" > $(BUILD)/robustness_shim.js && $(JSC) $(BUILD)/robustness_shim.js > test/expected_bb8_robustness.txt; \
	  else (cd reference && node bb8_robustness.js) > test/expected_bb8_robustness.txt; fi
	@echo "test/expected*.csv and test/expected_bb8_robustness.txt regenerated from reference/*.js"

clean:
	rm -rf $(BUILD) $(APP) droids bbr_simrun

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)

.PHONY: all check reference clean
