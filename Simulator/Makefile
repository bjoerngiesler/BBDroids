# Monaco Simulator -- simulated BBDroids droids (macOS, Linux and Windows; SDL3 required: brew install sdl3 /
# dnf install SDL3-devel / in an MSYS2 UCRT64 shell: pacman -S mingw-w64-ucrt-x86_64-{gcc,sdl3,pkgconf} make).
# Needs a BBRemotes checkout (BBREMOTES, below): shares Dear ImGui and the 3D view (DroidView) with Monaco Deck,
# and the transport options with the Monaco host tools. The droids are plugins (include/BBSimPlugin.h), built into droids/.
#   make            build MonacoSimulator, the droid plugins (droids/do, droids/bb8, droids/boxdroid) and the batch tools (on macOS
#                   also "Monaco Simulator.app", the app bundle with icon, plugins and models)
#   make app        just the app bundle (macOS)
#   make STATIC=1   release build: SDL3 linked in (on Linux and Windows also the C++ runtime)
#   make check      the C++ ports against the browser simulations' cores (test/expected*.csv), BoxDroid against
#                   the MuJoCo study's results, and Monaco Deck
#                   (headless) pairing with and driving the simulator (headless) over loopback, all three droids
#   make reference  regenerate test/expected*.csv from reference/*.js (needs jsc on macOS, or node)
#   make clean
APP      := MonacoSimulator
BUNDLE   := Monaco Simulator
# BBRemotes (the Monaco library, the host layer, Monaco Deck's 3D view and ImGui, the host tools, the droid models):
# a checkout next to BBDroids by default, or BBREMOTES=<path> (relative to this folder, or absolute without spaces)
BBREMOTES ?= ../../BBRemotes
ifeq ($(wildcard $(BBREMOTES)/src/BBRConfig.h),)
$(error BBRemotes not found at $(BBREMOTES): clone github.com/bjoerngiesler/BBRemotes next to BBDroids, or make BBREMOTES=<path>)
endif
LIB      := $(BBREMOTES)/src
HOST     := $(BBREMOTES)/host
TX       := $(BBREMOTES)/apps/MonacoDeck
MODELS   := $(BBREMOTES)/apps/models
BUNDLER  := $(BBREMOTES)/apps/tools/make_app_bundle.sh
IMGUI    := $(TX)/third_party/imgui
TOOLS    := $(BBREMOTES)/apps/MonacoHostTools
BUILD    := build
CXX      ?= c++
include $(HOST)/platform.mk

SDL_CFLAGS := $(shell pkg-config --cflags sdl3 2>/dev/null || (test -d /opt/homebrew/include/SDL3 && echo -I/opt/homebrew/include) || (test -d /usr/local/include/SDL3 && echo -I/usr/local/include))
SDL_LIBS   := $(shell pkg-config --libs sdl3 2>/dev/null || (test -d /opt/homebrew/lib && echo -L/opt/homebrew/lib -Wl,-rpath,/opt/homebrew/lib -lSDL3) || echo -lSDL3)
ifeq ($(STATIC),1)
SDL_LIBS   := $(shell pkg-config --static --libs sdl3)
LDFLAGS    += $(STATIC_LDFLAGS)
endif

# 32-bit draw list indices: the droid model has more vertices than 16 bits can address
CXXFLAGS := -std=gnu++17 -O2 -g -Wall -Wno-unused -MMD -MP -DBBR_HOST=1 '-DImDrawIdx=unsigned int' -I$(HOST)/include -I$(LIB) \
            -I$(IMGUI) -I$(IMGUI)/backends -I$(TX)/src -I$(TOOLS) -Isrc -Icore -Iinclude -I$(BUILD)/gen $(SDL_CFLAGS) $(PLATFORM_CXXFLAGS)
LDFLAGS  += $(SDL_LIBS) -lpthread $(PLATFORM_LDFLAGS)
ifeq ($(PLATFORM),linux)
LDFLAGS  += -ldl
endif

# Droid plugins: shared libraries with only the simulation (no BBRemotes, no SDL), loaded at run time
ifeq ($(PLATFORM),macos)
PLUGEXT  := dylib
PLUGFLAGS:= -dynamiclib
PLUGCXX  := -fPIC
else ifeq ($(PLATFORM),windows)
PLUGEXT  := dll
PLUGFLAGS:= -shared -static   # the C++ runtime inside each DLL: nothing else to ship
PLUGCXX  :=
else
PLUGEXT  := so
PLUGFLAGS:= -shared
PLUGCXX  := -fPIC
endif
PLUGCXX  += -std=gnu++17 -O2 -g -Wall -Wno-unused -fvisibility=hidden -Iinclude -Icore
PLUGINS  := droids/do.$(PLUGEXT) droids/bb8.$(PLUGEXT) droids/boxdroid.$(PLUGEXT)
CORESRC  := core/Course.cpp
DOSRC    := plugins/do/DOSim.cpp plugins/do/DOPlugin.cpp ../DODroid/src/DOAutotune.cpp   # the firmware's autotune, plain C++
BB8SRC   := plugins/bb8/BB8Sim.cpp plugins/bb8/BB8Plugin.cpp ../BB8Droid/src/BB8Autotune.cpp   # the firmware's autotune
BOXSRC   := plugins/boxdroid/BoxSim.cpp plugins/boxdroid/BoxPlugin.cpp
TOOLSBIN := bbr_simrun$(EXE) $(BUILD)/bb8_robustness$(EXE)

LIBSRC   := $(shell find $(LIB) -name '*.cpp') $(HOST)/arduino_host.cpp
IMGUISRC := imgui.cpp imgui_draw.cpp imgui_tables.cpp imgui_widgets.cpp backends/imgui_impl_sdl3.cpp backends/imgui_impl_sdlrenderer3.cpp
APPSRC   := src/main.cpp src/SimLink.cpp src/SimParams.cpp src/SimTelemetry.cpp core/SimPlugin.cpp core/Course.cpp
OBJ      := $(patsubst $(BBREMOTES)/%.cpp,$(BUILD)/bbr/%.o,$(LIBSRC)) $(patsubst %.cpp,$(BUILD)/imgui/%.o,$(IMGUISRC)) \
            $(patsubst %.cpp,$(BUILD)/%.o,$(APPSRC)) $(BUILD)/tx/DroidView.o $(BUILD)/tx/UrdfModel.o $(BUILD)/tx/ModelAnimator.o \
            $(BUILD)/tx/AppIcon.o
# Bluetooth LE backend (host/platform.mk): CoreBluetooth on macOS, BlueZ on Linux, none on Windows; "make BLE=0": none
OBJ      += $(BUILD)/bbr/host/$(BLE_OBJ)
CXXFLAGS += $(BLE_CXXFLAGS)
LDFLAGS  += $(BLE_LDFLAGS)
# Windows: a window program with the logo as its icon and a manifest (see Monaco Deck's Makefile)
ifeq ($(PLATFORM),windows)
OBJ      += $(BUILD)/icon.o
LDFLAGS  += -mwindows
endif

all: $(APP)$(EXE) $(PLUGINS) $(TOOLSBIN) models

# the droid models, for running from here (the program looks in models/ next to itself): BBRemotes' apps/models,
# linked (copied on Windows, where MSYS2's ln copies anyway)
models:
	@ln -s $(BBREMOTES)/apps/models models 2>/dev/null || cp -R $(MODELS) models

$(BUILD)/bbr/%.o: $(BBREMOTES)/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w -c $< -o $@

$(BUILD)/bbr/%.o: $(BBREMOTES)/%.mm Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -fobjc-arc -w -c $< -o $@

$(BUILD)/imgui/%.o: $(IMGUI)/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w -c $< -o $@

$(BUILD)/tx/%.o: $(TX)/src/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# the window icon: Monaco Deck's AppIcon.cpp with the Bavarian Builders logo
$(BUILD)/gen/logo_bb.inc: $(TX)/assets/bavarian_builders_logo.png
	@mkdir -p $(dir $@)
	@xxd -i < $< > $@
$(BUILD)/tx/AppIcon.o: $(BUILD)/gen/logo_bb.inc

# macOS: the app bundle, with the logo as icon, the droid plugins (next to the program, where it looks for them)
# and the models; rebuilt when one of them changes (the stamp: make can't have a target with a space in its name)
BBR_VERSION := $(shell awk '/define BBR_VERSION_(MAJOR|MINOR|PATCH) / {printf "%s%s", s, $$3; s="."}' $(LIB)/BBRConfig.h)
ifeq ($(PLATFORM),macos)
all: $(BUILD)/bundle.stamp
endif
app: $(BUILD)/bundle.stamp
$(BUILD)/bundle.stamp: $(APP) $(PLUGINS) $(BUNDLER) $(TX)/assets/bavarian_builders_logo.png $(wildcard $(MODELS)/*/*)
	@rm -rf $(BUILD)/models && mkdir -p $(BUILD)/models
	@for d in $(MODELS)/*; do if [ -f $$d/model.urdf ]; then cp -R $$d $(BUILD)/models/; fi; done   # (no trailing / : macOS cp would copy the contents)
	@rm -f $(BUILD)/models/*/*.py
	@rm -rf $(BUILD)/droids && mkdir -p $(BUILD)/droids && cp $(PLUGINS) $(BUILD)/droids/   # the plugins, not their .dSYM
	@$(BUNDLER) . "$(BUNDLE)" $(APP) org.bavarianbuilders.MonacoSimulator $(BBR_VERSION) $(TX)/assets/bavarian_builders_logo.png \
	    $(BUILD)/droids=MacOS/droids $(BUILD)/models=Resources/models
	@touch $@

$(BUILD)/src/%.o: src/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/core/%.o: core/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

droids/do.$(PLUGEXT): $(DOSRC) $(CORESRC) plugins/do/DOSim.h include/BBSimPlugin.h core/PluginSupport.h core/Terrain.h Makefile ../DODroid/include/DOAutotune.h
	@mkdir -p droids
	$(CXX) $(PLUGCXX) $(PLUGFLAGS) -Iplugins/do -I../DODroid/include $(DOSRC) -o $@

droids/bb8.$(PLUGEXT): $(BB8SRC) plugins/bb8/BB8Sim.h include/BBSimPlugin.h core/PluginSupport.h core/Terrain.h Makefile ../BB8Droid/include/BB8Autotune.h
	@mkdir -p droids
	$(CXX) $(PLUGCXX) $(PLUGFLAGS) -Iplugins/bb8 -I../BB8Droid/include $(BB8SRC) -o $@

droids/boxdroid.$(PLUGEXT): $(BOXSRC) plugins/boxdroid/BoxSim.h include/BBSimPlugin.h core/PluginSupport.h core/Terrain.h Makefile
	@mkdir -p droids
	$(CXX) $(PLUGCXX) $(PLUGFLAGS) -Iplugins/boxdroid $(BOXSRC) -o $@

# Batch tools: load the plugins, no BBRemotes, no SDL
bbr_simrun$(EXE): tools/simrun.cpp core/SimPlugin.cpp core/SimPlugin.h core/Course.cpp include/BBSimPlugin.h Makefile
	$(CXX) $(PLUGCXX) -o $@ tools/simrun.cpp core/SimPlugin.cpp core/Course.cpp -lpthread $(filter -ldl,$(LDFLAGS)) $(STATIC_LDFLAGS)

$(BUILD)/bb8_robustness$(EXE): tools/bb8_robustness.cpp core/SimPlugin.cpp core/SimPlugin.h include/BBSimPlugin.h Makefile
	@mkdir -p $(BUILD)
	$(CXX) $(PLUGCXX) -o $@ tools/bb8_robustness.cpp core/SimPlugin.cpp -lpthread $(filter -ldl,$(LDFLAGS)) $(STATIC_LDFLAGS)

$(APP)$(EXE): $(OBJ)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/icon.o: $(TX)/assets/bavarian_builders_logo.ico $(HOST)/windows.manifest
	@mkdir -p $(BUILD)
	@# language neutral, like the default manifest MinGW links in: ld then keeps ours instead of both
	@printf 'LANGUAGE 0, 0\n1 ICON "%s"\n1 24 "%s"\n' $^ > $(BUILD)/icon.rc   # 24: RT_MANIFEST
	$(WINDRES) $(BUILD)/icon.rc -O coff -o $@

$(BUILD)/dosim_check$(EXE): test/dosim_check.cpp plugins/do/DOSim.cpp plugins/do/DOSim.h core/Course.cpp
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -Icore -Iplugins/do -o $@ test/dosim_check.cpp plugins/do/DOSim.cpp core/Course.cpp

$(BUILD)/bb8sim_check$(EXE): test/bb8sim_check.cpp plugins/bb8/BB8Sim.cpp plugins/bb8/BB8Sim.h core/Course.cpp
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -Icore -Iplugins/bb8 -o $@ test/bb8sim_check.cpp plugins/bb8/BB8Sim.cpp core/Course.cpp

$(BUILD)/boxsim_check$(EXE): test/boxsim_check.cpp plugins/boxdroid/BoxSim.cpp plugins/boxdroid/BoxSim.h
	@mkdir -p $(BUILD)
	$(CXX) -std=gnu++17 -O2 -Wall -Wno-unused -Icore -Iplugins/boxdroid -o $@ test/boxsim_check.cpp plugins/boxdroid/BoxSim.cpp

check: all $(BUILD)/dosim_check$(EXE) $(BUILD)/bb8sim_check$(EXE) $(BUILD)/boxsim_check$(EXE)
	@./$(BUILD)/dosim_check test/expected.csv
	@./$(BUILD)/dosim_check --course test/expected_course.csv
	@./$(BUILD)/bb8sim_check flat test/expected_bb8.csv
	@./$(BUILD)/bb8sim_check autopos test/expected_bb8_autopos.csv
	@./$(BUILD)/bb8sim_check course test/expected_bb8_course.csv
	@./$(BUILD)/boxsim_check
	@# (tr: Windows writes CRLF line ends to a redirected stdout)
	@./$(BUILD)/bb8_robustness | tr -d '\r' > $(BUILD)/robustness.txt && diff $(BUILD)/robustness.txt test/expected_bb8_robustness.txt > $(BUILD)/robustness.diff \
	  && echo "bb8 robustness sweep: same as the browser simulation's" \
	  || (echo "bb8 robustness sweep FAILED (differs from test/expected_bb8_robustness.txt):"; cat $(BUILD)/robustness.diff; exit 1)
	@./bbr_simrun do --list > /dev/null && ./bbr_simrun bb8 --list > /dev/null && ./bbr_simrun boxdroid --list > /dev/null && echo "plugin parameter names: valid" || (echo "plugin parameter names FAILED (bbr_simrun <droid> --list)"; exit 1)
	@$(MAKE) -s -C $(TX) MonacoDeck$(EXE)
	@for droid in do bb8 boxdroid; do \
	  mkdir -p $(BUILD)/check && rm -f $(BUILD)/check/pairing_*; \
	  ./$(APP) --droid $$droid --headless --loopback --data-dir $(BUILD)/check --name SimCheck --password check-password --seconds 9 > $(BUILD)/sim.log 2>&1 & simpid=$$!; \
	  sleep 1; BBR_UDP_IF=127.0.0.1 $(TX)/MonacoDeck --headless --loopback --password check-password --pair SimCheck --seconds 6 > $(BUILD)/tx.log 2>&1; tx=$$?; \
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
	rm -rf $(BUILD) $(APP) $(APP).exe droids bbr_simrun bbr_simrun.exe "$(BUNDLE).app" models

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)

.PHONY: all app check reference clean
