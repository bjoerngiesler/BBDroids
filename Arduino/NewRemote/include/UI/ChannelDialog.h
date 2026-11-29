#if !defined(CHANNELDIALOG_H)
#define CHANNELDIALOG_H

#include "UI/MultiWidget.h"
#include "UI/Label.h"
#include "UI/SpectrumWidget.h"
#include <LibBBRemotes.h>

//! Channel usage and channel change for one protocol (Node Network > Channel...).
//! On setup, the spectrum is measured (peak of a few scans) and shown (see SpectrumWidget); the channel selection starts active:
//! Left/Right and the encoder pick a channel, Confirm leaves the selection and moves on to "Go". Without an
//! active selection, Left/Right move between the channel, Go, Scan and Back; Confirm on the channel picks
//! again. Go asks, then moves this node and all paired nodes (Protocol::changeChannel()) and reports the
//! outcome. Scan measures again. Back closes the dialog.
class ChannelDialog: public MultiWidget {
public:
    ChannelDialog();

    //! `linkName` is shown in the title, e.g. "Droids". Measures right away (blocks for a moment).
    void setup(bb::rmt::Protocol* proto, const String& linkName);
    virtual void takeInputFocus();

protected:
    enum Row { ROW_CHANNEL = 0, ROW_GO, ROW_SCAN, ROW_BACK, NUM_ROWS };

    void reposition();
    void measure();
    void updateLabels();
    void move(int dir);
    void confirm();
    void encInput(float enc);
    void go();
    void changeTo(uint8_t channel);

    std::shared_ptr<Label> titleLabel_, valueLabel_, goLabel_, scanLabel_, backLabel_;
    std::shared_ptr<SpectrumWidget> spectrum_;
    bb::rmt::Protocol* proto_ = nullptr;
    String linkName_;
    bool haveMeasurement_ = false;
    bool selecting_ = true;
    int focused_ = ROW_CHANNEL;
    float currentEnc_ = 0;
};

#endif // CHANNELDIALOG_H
