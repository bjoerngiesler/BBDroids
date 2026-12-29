#if !defined(MOUSE_H)
#define MOUSE_H

#include <LibBB.h>
#include <DFPlayerMini_Fast.h>
#include <LibBBRemotes.h>

using namespace bb;
using namespace bb::rmt;

/**
 * The mouse droid: a steering servo, a drive servo (or ESC) and a sound player, remote controlled with
 * BBRemotes. Also the example for adding BBRemotes to a droid of your own -- see initialize().
 */
class Mouse: public Subsystem {
public:
    static Mouse mouse;

    virtual Result initialize();
    virtual Result start(ConsoleStream *stream = NULL);
    virtual Result stop(ConsoleStream *stream = NULL);
    virtual Result step();
    virtual Result handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream);

    Result sendTelemetry();

protected:
    void playSound(int track);

    DFPlayerMini_Fast dfp;
    MESPProtocol protocol_;
    Receiver *receiver_ = nullptr;
    bool soundOK_ = false;

    // Inputs, written by the receiver. Speed: -1..1, forward positive. Turn rate: -1..1, left positive.
    // The library sets all inputs to their rest value (here 0) on link loss and E-stop.
    float speed_ = 0, turnRate_ = 0;

    // Parameters, tunable from a remote: servo deflection in degrees at full stick
    float maxSpeed_ = 90, maxSteer_ = 90;
    int volume_ = 25; // DFPlayer volume, 0..30

    float lastSteer_ = -1, lastDrive_ = -1; // for printing changes only
};

#endif // MOUSE_H
