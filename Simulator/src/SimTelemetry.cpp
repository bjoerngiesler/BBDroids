#include "SimTelemetry.h"
#include "SimLink.h"
#include <LibBBRemotes.h>

using namespace bb::rmt;

void simtelemetry::registerChannels(SimLink& link) {
    const BBSimPlugin& api = link.plugin().api();
    TelemetryRegistry& reg = TelemetryRegistry::global();
    for(int i = 0; i < api.numChannels; i++) {
        const BBSimChannel& c = api.channels[i];
        reg.group(c.group).add(c.name, (TelemetryUnit)c.unit, c.scale, [&link, i] { return float(link.channel(i)); });
    }
}
