// Parameters of the simulated droid, from its plugin, in three kinds:
//
//  - Firmware parameters (BBSIM_FIRMWARE): in the parameter registry, so a configurator (Monaco Deck's Parameters
//    tab, a remote) sees and changes them over Monaco as on the real droid, and "save" keeps them
//    (params_<droid>_<group>.par). Those the simulation doesn't model are there too, so the list matches the
//    droid, marked "(not simulated)".
//  - Physics (BBSIM_PHYSICS): masses, friction, motors -- private to the simulator, set in its window only, saved
//    in physics_<droid>.txt.
//  - Controls (BBSIM_CONTROL): the simulator's own settings (e.g. the drive mode), on the Drive tab.
#pragma once

#include <string>

class SimLink;

namespace simparams {

//! Registers the firmware parameters in ParameterRegistry::global() and loads saved values.
void registerDroidParameters(SimLink& link);
//! Back to the firmware defaults (not saved until save).
void resetDroidParameters(SimLink& link);
bool saveDroidParameters();

//! physics_<droid>.txt in the current directory
std::string physicsFile(SimLink& link);
bool loadPhysics(SimLink& link, const std::string& path);
bool savePhysics(SimLink& link, const std::string& path);
void resetPhysics(SimLink& link);

} // namespace simparams
