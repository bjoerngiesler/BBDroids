// Parameters of the simulated droid, in two kinds:
//
//  - Droid parameters: those of the D-O firmware (NewDODroid's DOParams), in the parameter registry, so a
//    configurator (the Transmitter's Parameters tab, a remote) sees and changes them over Monaco as on the real
//    droid, and "save" keeps them. Names as in the firmware; the few longer than the registry's 17 characters
//    are shortened (noted in their help text). Those the simulation doesn't model (servo offsets, aerials, ...)
//    are there too, so the list matches the droid, marked "(not simulated)".
//  - Physics: the model's masses, inertias, friction, motor and servo figures and a few firmware constants --
//    private to the simulator, set in its window only, saved in physics.txt.
#pragma once

#include "DOSim.h"
#include <string>

class SimLink;

namespace simparams {

//! Registers the droid parameters in ParameterRegistry::global(), saved as params_<group>.par in the current
//! directory, and loads saved values.
void registerDroidParameters(SimLink& link);
//! Back to the firmware defaults (not saved until save).
void resetDroidParameters();
bool saveDroidParameters();

struct PhysicsDef {
    const char* key;               // in physics.txt
    const char* label;
    double min, max, step;
    const char* unit;
    double dosim::Params::* field; // nullptr: a bool, see boolField
    bool dosim::Params::* boolField;
    const char* section;           // heading in the window
};
extern const PhysicsDef PHYSICS[];
extern const int NUM_PHYSICS;

bool loadPhysics(SimLink& link, const std::string& path);
bool savePhysics(SimLink& link, const std::string& path);
void resetPhysics(SimLink& link);

} // namespace simparams
