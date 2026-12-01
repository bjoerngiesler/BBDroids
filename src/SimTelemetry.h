// The simulated droid's extended telemetry channels (see BBRemotes' BBRTelemetry.h), in the convention of the D-O
// model (apps/models/DO/model.urdf) and ROS REP-103: x forward, y left, z up, angles counter-clockwise about the
// axis, radians, metres. A model's bbr:source bindings use these names.
#pragma once

class SimLink;

namespace simtelemetry {
//! Registers the channels in TelemetryRegistry::global()
void registerChannels(SimLink& link);
}
