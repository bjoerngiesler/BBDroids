// The simulated droid's extended telemetry channels (see BBRemotes' BBRTelemetry.h), as its plugin declares them.
// A model's bbr:source bindings use these names.
#pragma once

class SimLink;

namespace simtelemetry {
//! Registers the plugin's channels in TelemetryRegistry::global()
void registerChannels(SimLink& link);
}
