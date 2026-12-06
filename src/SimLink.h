// SimLink: the simulated droid -- a Monaco receiver with the plugin's inputs and default mixes, driving the
// plugin's simulation on its own thread. The thread advances the simulation in real time (1 ms physics steps),
// independent of how often the window draws, and sends telemetry back to the paired remote(s) at 25 Hz.
// The window reads snapshots and sets the keyboard input and the drive controls.
#pragma once

#include "SimPlugin.h"
#include "Course.h"
#include "Transport.h"
#include "BBRCrypto.h"

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct SimOptions {
    TransportOptions transport;
    std::string name;                // what remotes see when they search (BLE: 8 characters at most)
    std::string stateFile;           // pairing and mixes are kept here (empty: not kept)
    bb::rmt::PairingKey pairingKey;  // from the droid's password (invalid: none -- nothing can pair)
};

//! What the window shows, copied from the simulation thread
struct SimSnapshot {
    // link
    bool ready = false;
    std::string transport, error;
    std::vector<std::string> paired;
    bool remoteLive = false;         // control packets within the last 0.5 s: the remote drives
    float packetRate = 0;            // control packets per second
    bool hasKey = false;             // a password is set
    uint32_t keyID = 0;              // its fingerprint (what remotes see in the challenge)
    // simulation
    BBSimState state{};
    bool driveOn = true;
    std::vector<double> channels;    // the plugin's channels, in its order
    std::vector<std::pair<std::string, std::string>> readouts;
    std::vector<double> inputs;      // what drives the simulation now (remote or keyboard)
    std::vector<std::pair<float, float>> trail;          // (x, z) every 50 ms
    std::vector<std::vector<double>> plot;               // per plot series: t, values... (last 10 s, 50 Hz)
    std::vector<double> plotT;
    bool paused = false;
    double timeScale = 1;
    // obstacle course
    bool course = false;
    double groundHeight = 0;         // course surface under the droid
    double seesawAngle = 0;
    std::vector<bool> coneHit;
    int conesHit = 0;
};

class SimLink {
public:
    explicit SimLink(const simcore::SimPlugin& plugin);
    ~SimLink() { stop(); }
    bool start(const SimOptions& options);
    void stop();

    const simcore::SimPlugin& plugin() const { return plugin_; }
    //! Keyboard / on-screen input, used while no remote sends: one value per plugin input
    void setLocalInputs(const std::vector<double>& in);
    void setDriveOn(bool on);
    void setPaused(bool paused);
    void setTimeScale(double scale);
    void reset();
    //! Obstacle course on/off (resets the droid to the start)
    void setCourse(bool on);

    //! A new password's key: pairings from now on need it; existing pairings keep their link keys
    void setPairingKey(const bb::rmt::PairingKey& key);

    //! The plugin's parameters by index (thread-safe; a change takes effect at once)
    double param(int i);
    void setParam(int i, double v);

    SimSnapshot snapshot();
    //! The latest value of a channel (for the telemetry registry)
    double channel(int i);

private:
    void run();
    void updateSnapshot(bool full);
    static void gradient(void* ctx, double x, double z, double* gx, double* gz);

    const simcore::SimPlugin& plugin_;
    SimOptions options_;
    std::thread thread_;
    std::atomic<bool> stop_{false};

    std::mutex mutex_;               // guards everything below
    simcore::SimInstance sim_;
    std::unique_ptr<simcore::Course> course_;
    std::vector<double> local_, remote_;
    std::vector<float> inputValues_; // the receiver's inputs write here (simulation thread only)
    bool driveOn_ = true, paused_ = false, resetReq_ = false, live_ = false;
    double timeScale_ = 1;
    std::vector<double> channels_;
    std::deque<std::pair<float, float>> trail_;
    std::deque<std::vector<double>> plotRows_;   // t, series...
    double trailAcc_ = 0, plotAcc_ = 0;
    SimSnapshot snap_;
    std::vector<std::string> paired_;
    bb::rmt::PairingKey key_;
    bool keyChanged_ = false;
};
