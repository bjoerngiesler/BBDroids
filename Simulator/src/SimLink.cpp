#include "SimLink.h"
#include <BBRSelfStorage.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

using namespace bb::rmt;

static double nowSeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

SimLink::SimLink(const simcore::SimPlugin& plugin): plugin_(plugin), sim_(plugin) {
    int n = plugin.api().numInputs;
    local_.assign(n, 0); remote_.assign(n, 0); inputValues_.assign(n, 0);
    channels_.assign(plugin.api().numChannels, 0);
}

bool SimLink::start(const SimOptions& options) {
    options_ = options;
    stop_ = false;
    thread_ = std::thread([this] { run(); });
    return true;
}

void SimLink::stop() {
    stop_ = true;
    if(thread_.joinable()) thread_.join();
}

void SimLink::setLocalInputs(const std::vector<double>& in) { std::lock_guard<std::mutex> l(mutex_); local_ = in; local_.resize(remote_.size()); }
void SimLink::setDriveOn(bool on) { std::lock_guard<std::mutex> l(mutex_); driveOn_ = on; sim_.setDriveOn(on); }
void SimLink::setPaused(bool p) { std::lock_guard<std::mutex> l(mutex_); paused_ = p; }
void SimLink::setTimeScale(double s) { std::lock_guard<std::mutex> l(mutex_); timeScale_ = s; }
void SimLink::setPairingKey(const bb::rmt::PairingKey& key) { std::lock_guard<std::mutex> l(mutex_); key_ = key; keyChanged_ = true; }
void SimLink::reset() { std::lock_guard<std::mutex> l(mutex_); resetReq_ = true; }
void SimLink::setCourse(bool on) {
    std::lock_guard<std::mutex> l(mutex_);
    if(on && !course_) course_.reset(new simcore::Course());
    if(!on) course_.reset();
    sim_.setTerrain(course_ ? gradient : nullptr, course_.get());
    resetReq_ = true;
}
void SimLink::gradient(void* ctx, double x, double z, double* gx, double* gz) {
    static_cast<simcore::Course*>(ctx)->gradientAt(x, z, *gx, *gz);
}
double SimLink::param(int i) { std::lock_guard<std::mutex> l(mutex_); return sim_.param(i); }
void SimLink::setParam(int i, double v) { std::lock_guard<std::mutex> l(mutex_); sim_.setParam(i, v); }
double SimLink::channel(int i) { std::lock_guard<std::mutex> l(mutex_); return i >= 0 && i < (int)channels_.size() ? channels_[i] : 0; }

SimSnapshot SimLink::snapshot() {
    std::lock_guard<std::mutex> l(mutex_);
    return snap_;
}

// Under the mutex. `full`: also the trail, the plot and the readouts (not on every step).
void SimLink::updateSnapshot(bool full) {
    const BBSimPlugin& api = plugin_.api();
    snap_.state = sim_.state();
    snap_.channels = channels_;
    snap_.driveOn = driveOn_;
    snap_.inputs = live_ ? remote_ : local_;
    snap_.paused = paused_; snap_.timeScale = timeScale_;
    snap_.paired = paired_;
    snap_.course = course_ != nullptr;
    if(course_) {
        snap_.groundHeight = course_->heightAt(snap_.state.x, snap_.state.z);
        snap_.seesawAngle = course_->seesaw.a;
        snap_.coneHit.resize(course_->cones.size());
        for(size_t i = 0; i < course_->cones.size(); i++) snap_.coneHit[i] = course_->cones[i].hit;
        snap_.conesHit = course_->conesHit();
    } else { snap_.groundHeight = 0; snap_.coneHit.clear(); snap_.conesHit = 0; }
    if(full) {
        snap_.trail.assign(trail_.begin(), trail_.end());
        snap_.plotT.clear();
        snap_.plot.assign(api.numPlot, {});
        for(const auto& r: plotRows_) {
            snap_.plotT.push_back(r[0]);
            for(int k = 0; k < api.numPlot; k++) snap_.plot[k].push_back(r[1 + k]);
        }
        snap_.readouts.clear();
        char buf[128];
        for(int i = 0; i < api.numReadouts; i++) {
            const char* label = "";
            buf[0] = 0;
            if(api.readout(sim_.raw(), i, &label, buf, sizeof buf)) snap_.readouts.push_back({label, buf});
        }
    }
}

void SimLink::run() {
    const BBSimPlugin& api = plugin_.api();
    MProtocol* protocol = createTransport(options_.transport, options_.name, false, [](const std::string& line) {
        ::printf("[bridge] %s\n", line.c_str());
    });
    if(protocol == nullptr) {
        std::lock_guard<std::mutex> l(mutex_);
        snap_.error = "Could not start the transport (see the terminal output)";
        return;
    }
    {
        std::lock_guard<std::mutex> l(mutex_);
        key_ = options_.pairingKey;
        keyChanged_ = false;
        protocol->setPairingKey(key_);
        snap_.hasKey = key_.valid;
        snap_.keyID = key_.valid ? key_.keyID() : 0;
    }
    protocol->setDroidType((DroidType)api.droidType);
    protocol->setModelName(api.modelName);
    Receiver* rx = protocol->createReceiver();
    // the plugin's inputs, with their default mixes, as its firmware registers them
    for(int i = 0; i < api.numInputs; i++) {
        const BBSimInput& in = api.inputs[i];
        if(in.axis == AXIS_INVALID) rx->addInput(in.name, inputValues_[i]);
        else {
            Interpolator ip = {in.interp[0], in.interp[1], in.interp[2], in.interp[3], in.interp[4]};
            rx->addInput(in.name, inputValues_[i], AxisMix(AxisID(in.axis), ip));
        }
        // Drive inputs only follow the remote once its stick was centered (after boot, a timeout or pairing)
        if(in.requiresNeutral) rx->setRequiresNeutralToArm(rx->inputWithName(in.name), true);
    }
    // Required for every receiver. The simulation itself falls back to the keyboard when packets stop (`live`).
    protocol->setCommTimeoutWatchdog(0.25, [](Protocol*, float s) { ::printf("Comm timeout (%.2f s without data)\n", s); });
    if(!options_.stateFile.empty()) useFileStorage(*protocol, options_.stateFile);
    protocol->restore();

    double lastPacket = -1;
    int packets = 0;
    rx->setDataFinishedCallback([&](const NodeAddr&, uint8_t) { lastPacket = nowSeconds(); packets++; });
    protocol->setPairingCallback([](Protocol*, const NodeDescription& n) {
        ::printf("Paired with \"%s\" at %s\n", std::string(n.name).c_str(), n.addr.toString().c_str());
    });
    protocol->setUnpairingCallback([](Protocol*, const NodeDescription& n) {
        ::printf("Unpaired from \"%s\"\n", std::string(n.name).c_str());
    });
    {
        std::lock_guard<std::mutex> l(mutex_);
        snap_.ready = true;
        snap_.transport = transportDescription(options_.transport, protocol);
    }
    ::printf("Simulated %s \"%s\" ready (%s)\n", api.title, options_.name.c_str(), transportDescription(options_.transport, protocol).c_str());

    double last = nowSeconds(), acc = 0, lastTelemetry = 0, lastFull = 0, rateStart = last;
    while(!stop_) {
        protocol->step();
        double now = nowSeconds(), dt = std::min(0.1, now - last);
        last = now;
        bool live = lastPacket > 0 && now - lastPacket < 0.5;

        std::vector<std::string> names;
        for(const auto& n: protocol->pairedNodes()) names.push_back(std::string(n.name));

        {   // under the lock
            std::lock_guard<std::mutex> l(mutex_);
            paired_ = names;
            if(keyChanged_) {
                keyChanged_ = false;
                protocol->setPairingKey(key_);
                snap_.hasKey = key_.valid;
                snap_.keyID = key_.valid ? key_.keyID() : 0;
            }
            if(resetReq_) {
                resetReq_ = false; sim_.reset(); sim_.setDriveOn(driveOn_); if(course_) course_->reset(); acc = 0;
                trail_.clear(); plotRows_.clear(); trailAcc_ = plotAcc_ = 0;
            }
            // Input: the remote while it sends, else the keyboard
            live_ = live;
            for(size_t i = 0; i < remote_.size(); i++) remote_[i] = inputValues_[i];
            sim_.setInputs(live ? remote_ : local_, live);
            if(!paused_) {
                acc += dt * timeScale_;
                long n = (long)floor(acc / 0.001);
                if(n > 0) {
                    sim_.advance(n * 0.001); acc -= n * 0.001;
                    BBSimState st = sim_.state();
                    if(course_) {   // the seesaw tips under the droid's weight; cones it touches fall over
                        course_->update(n * 0.001, st.x, st.z, st.mass);
                        course_->checkCones(st.x, st.z, st.contactRadius);
                    }
                    channels_ = sim_.channels();
                    trailAcc_ += n * 0.001; plotAcc_ += n * 0.001;
                    if(trail_.empty() || trailAcc_ >= 0.05) {
                        trailAcc_ = 0; trail_.push_back({(float)st.x, (float)st.z});
                        if(trail_.size() > 1200) trail_.pop_front();
                    }
                    if(plotAcc_ >= 0.02) {
                        plotAcc_ = 0;
                        std::vector<double> row = {st.t};
                        for(int k = 0; k < api.numPlot; k++) row.push_back(channels_[api.plot[k].channel] * api.plot[k].scale);
                        plotRows_.push_back(row);
                        while(!plotRows_.empty() && plotRows_.front()[0] < st.t - 10) plotRows_.pop_front();
                    }
                }
            }
            // base telemetry to the remote(s), 25 Hz as the droids send it
            if(now - lastTelemetry >= 0.04 && !names.empty()) {
                lastTelemetry = now - lastTelemetry < 0.08 ? lastTelemetry + 0.04 : now;   // a steady 25 Hz, no drift
                BBSimState st = sim_.state();
                Telemetry t{};
                t.batteryStatus = Telemetry::STATUS_NA;
                t.driveStatus = t.servoStatus = t.overallStatus = Telemetry::STATUS_OK;
                t.driveMode = (Telemetry::DriveMode)std::max(0, std::min(7, st.telMode));
                t.speed = st.telSpeed; t.imuPitch = st.telPitch; t.imuRoll = st.telRoll; t.imuHeading = st.telHeading;
                protocol->sendTelemetry(t);
            }
            if(now - rateStart >= 1) { snap_.packetRate = packets / (now - rateStart); packets = 0; rateStart = now; }
            snap_.remoteLive = live;
            bool full = now - lastFull >= 0.03;
            if(full) lastFull = now;
            updateSnapshot(full);
        }
        std::this_thread::sleep_for(std::chrono::microseconds(800)); // ~1 kHz, outside the lock
    }
}
