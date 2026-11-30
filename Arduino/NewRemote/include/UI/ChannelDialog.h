#if !defined(CHANNELDIALOG_H)
#define CHANNELDIALOG_H

#include "UI/MultiWidget.h"
#include "UI/Label.h"
#include "UI/SpectrumWidget.h"
#include <LibBBRemotes.h>

//! Channel usage and channel change for one protocol (Node Network > Channel...).
//! On setup, the spectrum is measured (peak of a few scans) and shown (see SpectrumWidget); the channel selection starts active:
//! Left/Right and the encoder pick a channel, Confirm leaves the selection and moves on to "Go" -- so does Right
//! past the last channel (Left past the first: "Back"). Long press Left: back, as in the menus. Without an
//! active selection, Left/Right move between the channel, Go, Scan and Back; Confirm on the channel picks
//! again. Go asks, then moves this node and all paired nodes (Protocol::changeChannel()) and reports the
//! outcome. While the dialog is open, the spectrum is measured again and again (live view, peaks decay
//! slowly), pausing three times as long as a scan takes, at least a second; the middle button holds / resumes
//! it -- a scan blocks (XBee ~0.1 s, ESP-NOW ~1.3 s; an hourglass shows during slow ones), a button press
//! during it can get lost. Back closes it.
class ChannelDialog: public MultiWidget {
public:
    ChannelDialog();

    //! `linkName` is shown in the title, e.g. "Droids". Measures right away (blocks for a moment).
    void setup(bb::rmt::Protocol* proto, const String& linkName);
    virtual void takeInputFocus();
    virtual Result draw();

protected:
    enum Row { ROW_CHANNEL = 0, ROW_GO, ROW_SCAN, ROW_BACK, NUM_ROWS };

    void reposition();
    void measure();
    void liveScan();
    void merge(const bb::rmt::SpectrumMeasurement& m, bool decay);
    void updateLabels();
    void move(int dir);
    void stepSelection(int dir);
    void drawHourglass(bool show);   // bottom right, above Back, while a slow scan blocks the display
    void confirm();
    void encInput(float enc);
    void go();
    void changeTo(uint8_t channel);

    std::shared_ptr<Label> titleLabel_, valueLabel_, goLabel_, scanLabel_, backLabel_;
    std::shared_ptr<SpectrumWidget> spectrum_;
    bb::rmt::Protocol* proto_ = nullptr;
    String linkName_;
    bool haveMeasurement_ = false;
    bool live_ = true;
    unsigned long lastScanMs_ = 0, scanDurationMs_ = 0;
    bb::rmt::SpectrumMeasurement shown_;   // what the widget shows: peaks of the scans, decaying
    bool selecting_ = true;
    int focused_ = ROW_CHANNEL;
    float currentEnc_ = 0;
};

#endif // CHANNELDIALOG_H
