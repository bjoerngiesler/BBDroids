#if !defined(SPECTRUMWIDGET_H)
#define SPECTRUMWIDGET_H

#include "UI/Widget.h"
#include <BBRTypes.h>
#include <vector>

//! How busy each radio channel is, frequency running top to bottom: one row per channel with its number
//! (every few rows, as space allows), a marker for the channel we are on, and a horizontal bar -- green,
//! yellow, red with the level. Channels without a measurement show a grey dash. The selected channel has a
//! frame (yellow while it is being chosen). Only rows that change are redrawn.
class SpectrumWidget: public Widget {
public:
    //! The rows, in ascending order. Clears the measurement.
    void setChannels(const std::vector<uint8_t>& channels);
    void setMeasurement(const bb::rmt::SpectrumMeasurement& m);
    void clearMeasurement();
    void setCurrentChannel(uint8_t ch);
    void setSelectedChannel(uint8_t ch);
    uint8_t selectedChannel() const { return selected_; }
    //! Move the selection by `steps` rows, stopping at the ends. False if it was at the end already.
    bool moveSelection(int steps);
    //! Selection is being chosen (yellow frame) or just shown (highlight color).
    void setSelecting(bool selecting);

    //! Measured value for a channel, false if there is none.
    bool valueFor(uint8_t ch, float& value) const;
    bb::rmt::SpectrumMeasurement::Unit unit() const { return unit_; }
    //! "-92dBm", "12%", or "n/a".
    String valueString(uint8_t ch) const;

    virtual Result draw();
    virtual void setNeedsFullRedraw(bool needs = true);

    static const uint8_t LABEL_W = 12, MARKER_W = 4;

protected:
    struct Row { uint8_t ch; bool measured; float value; bool dirty; };
    int rowIndex(uint8_t ch) const;
    void markDirty(uint8_t ch);
    float level(float value) const;   // 0..1
    int pitch() const;
    int barLength(float value) const;   // in pixels, as drawn
    void drawRow(int i);
    void drawLabels();

    std::vector<Row> rows_;
    bb::rmt::SpectrumMeasurement::Unit unit_ = bb::rmt::SpectrumMeasurement::UNIT_DBM;
    uint8_t current_ = 0, selected_ = 0;
    bool selecting_ = false;
};

#endif // SPECTRUMWIDGET_H
