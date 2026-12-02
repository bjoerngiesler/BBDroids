// SimLink: the simulated droid -- a Monaco receiver with D-O's inputs and default mixes (as NewDODroid and
// SimBridge) driving DOSim, on its own thread. The thread advances the simulation in real time (1 ms physics
// steps), independent of how often the window draws, and sends telemetry back to the paired remote(s) at 25 Hz (as NewDODroid).
// The window reads snapshots and sets the keyboard input and the drive controls.
#pragma once

#include "DOSim.h"
#include "Transport.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct SimOptions {
    TransportOptions transport;
    std::string name = "DOSim";      // what remotes see when they search (BLE: 8 characters at most)
    std::string stateFile;           // pairing and mixes are kept here (empty: not kept)
    std::string modelName = "DO";    // the model remotes are told to show (apps/models/<name>/model.urdf)
};

//! What the window shows, copied from the simulation thread
struct SimSnapshot {
    // link
    bool ready = false;
    std::string transport, error;
    std::vector<std::string> paired;
    bool remoteLive = false;         // control packets within the last 0.5 s: the remote drives
    float packetRate = 0;            // control packets per second
    // simulation
    double t = 0, wX = 0, wZ = 0, psi = 0, th = 0, phi = 0, xd = 0, psiDot = 0, distL = 0, distR = 0;
    double pitch = 0, neckGoal = 0, headPitch = 0, headHeading = 0, headRoll = 0;
    double goalVel = 0, curVel = 0, pwmL = 0, pwmR = 0, lateralAccel = 0, lateralLimit = 0;
    int mode = dosim::VEL;
    dosim::Input input;              // what drives the simulation now (remote or keyboard)
    double wheelRadius = 0.1155;
    std::vector<std::pair<float, float>> trail;
    std::vector<dosim::Sample> log;  // the last 10 s
    bool paused = false;
    double timeScale = 1;
    // obstacle course
    bool course = false;
    double groundHeight = 0;         // course surface under the droid
    double seesawAngle = 0;
    std::vector<bool> coneHit;
    int conesHit = 0;
    int driveMode = dosim::SET_AUTOPOS;
};

class SimLink {
public:
    ~SimLink() { stop(); }
    bool start(const SimOptions& options);
    void stop();

    //! Keyboard / on-screen input, used while no remote drives (vel, rot, lean in [-1, 1], head in degrees)
    void setLocalInput(const dosim::Input& in);
    void setDriveOn(bool on);
    void setPaused(bool paused);
    void setTimeScale(double scale);
    void setDriveMode(int setting);  // dosim::ModeSetting
    void reset();
    //! Obstacle course on/off (resets the droid to the start)
    void setCourse(bool on);
    int driveModeSetting();

    //! Parameters of the simulation (thread-safe; a change takes effect at once, the gains included)
    double param(double dosim::Params::* f);
    void setParam(double dosim::Params::* f, double v);
    bool boolParam(bool dosim::Params::* f);
    void setBoolParam(bool dosim::Params::* f, bool v);

    SimSnapshot snapshot();
    //! Reads from the simulation under the lock (for telemetry channels)
    template<class F> double read(F f) { std::lock_guard<std::mutex> l(mutex_); return f(sim_); }

private:
    void run();
    void updateSnapshot(bool full);

    SimOptions options_;
    std::thread thread_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> started_{false};

    std::mutex mutex_;               // guards everything below
    dosim::DOSim sim_;
    std::unique_ptr<dosim::Course> course_;
    dosim::Input local_;
    bool driveOn_ = true, paused_ = false, resetReq_ = false;
    double timeScale_ = 1;
    SimSnapshot snap_;
    std::vector<std::string> paired_;
};
