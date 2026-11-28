#if !defined(STATUSWIDGETS_H)
#define STATUSWIDGETS_H

#include "UI/Widget.h"
#include <BBRTypes.h>

//! Link quality for one link (L, R, Droid): a letter and 4 bars. Fed with each received packet's sequence
//! number; works out losses from gaps and "no connection" from the packet age by itself.
//! 4 bars < 5% loss, 3 < 15%, 2 < 35%, else 1; 0 bars (and a red letter) when nothing came for NOCOMM_MS.
class SignalWidget: public Widget {
public:
    static const unsigned long NOCOMM_MS = 500;

    void setChar(char c) { c_ = c; setNeedsFullRedraw(); }
    //! modulo: the sequence number wraps around at this value (8 for Monaco packets).
    void packetReceived(uint8_t seqnum, int modulo = 8);
    //! Inactive (e.g. nothing paired): letter grey, no bars.
    void setActive(bool active) { if(active != active_) { active_ = active; setNeedsFullRedraw(); } }
    void setNoComm() { lastMs_ = 0; }

    virtual Result draw();

protected:
    int bars();
    char c_ = '?';
    bool active_ = true;
    bool haveLast_ = false;
    uint8_t lastSeqnum_ = 0;
    unsigned long lastMs_ = 0;
    float loss_ = 0;             // smoothed loss fraction
    int drawnBars_ = -1;
};

//! Battery: percentage text and a battery symbol filled green / yellow (<= 40%) / red (<= 15%).
//! Redraws only when the shown value (rounded to 5%) changes.
class BatteryWidget: public Widget {
public:
    void setLevel(float level);    // 0..1; NaN or negative shows as 0
    virtual Result draw();

protected:
    int percent_ = -1, drawnPercent_ = -2;
};

//! The current protocol as a small colored label: Monaco variants white on blue (ESP, XB, UDP, BLE), the
//! others in their own colors. Also covers types the remote never sends (SAT, DSSS), to make bugs visible.
class ProtocolIconWidget: public Widget {
public:
    void setType(bb::rmt::ProtocolType type) { if(type != type_) { type_ = type; setNeedsFullRedraw(); } }
    virtual Result draw();

protected:
    bb::rmt::ProtocolType type_ = bb::rmt::INVALID_PROTOCOL;
};

#endif // STATUSWIDGETS_H
