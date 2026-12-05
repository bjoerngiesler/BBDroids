#include "SimLink.h"
#include "../../../examples/SimBridge/src/SimBridgeCore.h"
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

bool SimLink::start(const SimOptions& options) {
    options_ = options;
    stop_ = false;
    thread_ = std::thread([this] { run(); });
    started_ = true;
    return true;
}

void SimLink::stop() {
    stop_ = true;
    if(thread_.joinable()) thread_.join();
}

void SimLink::setLocalInput(const dosim::Input& in) { std::lock_guard<std::mutex> l(mutex_); local_ = in; }
void SimLink::setDriveOn(bool on) { std::lock_guard<std::mutex> l(mutex_); driveOn_ = on; }
void SimLink::setPaused(bool p) { std::lock_guard<std::mutex> l(mutex_); paused_ = p; }
void SimLink::setTimeScale(double s) { std::lock_guard<std::mutex> l(mutex_); timeScale_ = s; }
void SimLink::setDriveMode(int m) { std::lock_guard<std::mutex> l(mutex_); sim_.p.driveMode = (dosim::ModeSetting)m; }
void SimLink::reset() { std::lock_guard<std::mutex> l(mutex_); resetReq_ = true; }
void SimLink::setCourse(bool on) {
    std::lock_guard<std::mutex> l(mutex_);
    if(on && !course_) course_.reset(new dosim::Course());
    if(!on) course_.reset();
    sim_.terrain = course_.get();
    resetReq_ = true;
}
int SimLink::driveModeSetting() { std::lock_guard<std::mutex> l(mutex_); return sim_.p.driveMode; }
double SimLink::param(double dosim::Params::* f) { std::lock_guard<std::mutex> l(mutex_); return sim_.p.*f; }
void SimLink::setParam(double dosim::Params::* f, double v) { std::lock_guard<std::mutex> l(mutex_); sim_.p.*f = v; sim_.applyParams(); }
bool SimLink::boolParam(bool dosim::Params::* f) { std::lock_guard<std::mutex> l(mutex_); return sim_.p.*f; }
void SimLink::setBoolParam(bool dosim::Params::* f, bool v) { std::lock_guard<std::mutex> l(mutex_); sim_.p.*f = v; }

SimSnapshot SimLink::snapshot() {
    std::lock_guard<std::mutex> l(mutex_);
    return snap_;
}

// Under the mutex. `full`: also the trail and the log (not on every step: they are long).
void SimLink::updateSnapshot(bool full) {
    const dosim::DOSim& s = sim_;
    snap_.t = s.t; snap_.wX = s.wX; snap_.wZ = s.wZ; snap_.psi = s.psi; snap_.th = s.q[1]; snap_.phi = s.q[2];
    snap_.xd = s.qd[0]; snap_.psiDot = s.psiDot; snap_.distL = s.distL; snap_.distR = s.distR;
    snap_.pitch = s.pitchDeg(); snap_.neckGoal = s.neckGoal;
    snap_.headPitch = s.headPitchAct; snap_.headHeading = s.headHeadingAct; snap_.headRoll = s.headRollAct;
    snap_.goalVel = s.goalVel; snap_.curVel = s.curVel; snap_.pwmL = s.pwmL; snap_.pwmR = s.pwmR;
    snap_.lateralAccel = s.lateralAccel(); snap_.lateralLimit = s.lateralLimit();
    snap_.mode = s.mode; snap_.input = s.input; snap_.wheelRadius = s.p.r;
    snap_.paused = paused_; snap_.timeScale = timeScale_; snap_.driveMode = s.p.driveMode;
    snap_.paired = paired_;
    snap_.course = course_ != nullptr;
    if(course_) {
        snap_.groundHeight = course_->heightAt(s.wX, s.wZ);
        snap_.seesawAngle = course_->seesaw.a;
        snap_.coneHit.resize(course_->cones.size());
        for(size_t i = 0; i < course_->cones.size(); i++) snap_.coneHit[i] = course_->cones[i].hit;
        snap_.conesHit = course_->conesHit();
    } else { snap_.groundHeight = 0; snap_.coneHit.clear(); snap_.conesHit = 0; }
    if(full) {
        snap_.trail.assign(s.trail.begin(), s.trail.end());
        snap_.log.clear();
        for(const auto& x: s.log) if(x.t >= s.t - 10) snap_.log.push_back(x);
    }
}

void SimLink::run() {
    MProtocol* protocol = createTransport(options_.transport, options_.name, false, [](const std::string& line) {
        ::printf("[bridge] %s\n", line.c_str());
    });
    if(protocol == nullptr) {
        std::lock_guard<std::mutex> l(mutex_);
        snap_.error = "Could not start the transport (see the terminal output)";
        return;
    }
    protocol->setDroidType(bb::rmt::DROID_TYPE_BALANCING_1AXIS);
    protocol->setModelName(options_.modelName);
    Receiver* rx = protocol->createReceiver();
    simbridge::setupInputs(rx);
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
    ::printf("Simulated droid \"%s\" ready (%s)\n", options_.name.c_str(), transportDescription(options_.transport, protocol).c_str());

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
            if(resetReq_) { resetReq_ = false; sim_.reset(); if(course_) course_->reset(); acc = 0; }
            // Input: the remote while it sends (as the browser simulation: head angles unscaled, +-1 = +-180
            // degrees), else the keyboard
            dosim::Input in = local_;
            if(live) {
                auto c1 = [](float v) { return std::max(-1.0f, std::min(1.0f, v)); };
                in.vel = c1(simbridge::inputValue("vel")); in.rot = c1(simbridge::inputValue("turn"));
                in.lean = c1(simbridge::inputValue("nod"));
                in.headP = c1(simbridge::inputValue("headP")) * 180; in.headH = c1(simbridge::inputValue("headH")) * 180;
                in.headR = c1(simbridge::inputValue("headR")) * 180;
            }
            in.driveOn = driveOn_;
            sim_.input = in;
            if(!paused_) {
                acc += dt * timeScale_;
                long n = (long)floor(acc / 0.001);
                if(n > 0) {
                    sim_.advance(n * 0.001); acc -= n * 0.001;
                    if(course_) {   // the seesaw tips under the droid's weight; cones it touches fall over
                        course_->update(n * 0.001, sim_.wX, sim_.wZ, sim_.p.mw + sim_.p.mc + sim_.p.mHead);
                        course_->checkCones(sim_.wX, sim_.wZ, 0.16);
                    }
                }
            }
            // telemetry to the remote(s), 25 Hz as NewDODroid (every 4th 100 Hz cycle) -- the browser simulation's values
            if(now - lastTelemetry >= 0.04 && !names.empty()) {
                lastTelemetry = now - lastTelemetry < 0.08 ? lastTelemetry + 0.04 : now;   // a steady 25 Hz, no drift
                int mode = !driveOn_ ? 0 : sim_.p.driveMode == dosim::SET_VEL ? 1 : sim_.p.driveMode == dosim::SET_AUTOPOS ? 2 : 3;
                double heading = fmod(fmod(sim_.psi * dosim::R2D, 360) + 360, 360);
                char line[160];
                snprintf(line, sizeof(line), "TEL speed=%.3f pitch=%.2f roll=0 heading=%.1f mode=%d", sim_.qd[0], sim_.pitchDeg(), heading, mode);
                Telemetry t;
                if(simbridge::parseTelemetry(line, t)) protocol->sendTelemetry(t);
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
