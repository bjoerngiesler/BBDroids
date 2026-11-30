#include "UI/SpectrumWidget.h"
#include "UI/Display.h"
#include <math.h>

using bb::rmt::SpectrumMeasurement;

void SpectrumWidget::setChannels(const std::vector<uint8_t>& channels) {
    rows_.clear();
    for(uint8_t c: channels) rows_.push_back({c, false, 0, true});
    setNeedsFullRedraw();
}

void SpectrumWidget::setMeasurement(const SpectrumMeasurement& m) {
    // Rows are only redrawn if their bar changes on screen -- the live view updates every few seconds.
    bool unitChanged = m.unit != unit_;
    unit_ = m.unit;
    for(auto& r: rows_) {
        bool found = false;
        for(auto& c: m.channels) {
            if(c.channel != r.ch) continue;
            found = true;
            if(unitChanged || !r.measured || barLength(c.value) != barLength(r.value)) r.dirty = true;
            r.measured = true;
            r.value = c.value;
        }
        if(!found && r.measured) { r.measured = false; r.dirty = true; }
    }
    setNeedsContentsRedraw();
}

int SpectrumWidget::barLength(float value) const {
    int len = lroundf(level(value) * (width_ - LABEL_W - MARKER_W - 2));
    return len < 1 ? 1 : len;
}

void SpectrumWidget::clearMeasurement() {
    for(auto& r: rows_) { r.measured = false; r.dirty = true; }
    setNeedsContentsRedraw();
}

void SpectrumWidget::setCurrentChannel(uint8_t ch) {
    if(ch == current_) return;
    markDirty(current_);
    current_ = ch;
    markDirty(current_);
    setNeedsFullRedraw();   // its label is drawn brighter
}

void SpectrumWidget::setSelectedChannel(uint8_t ch) {
    if(ch == selected_) return;
    markDirty(selected_);
    selected_ = ch;
    markDirty(selected_);
}

bool SpectrumWidget::moveSelection(int steps) {
    if(rows_.empty()) return false;
    int i = rowIndex(selected_), from = i;
    if(i < 0) i = 0;
    i += steps;
    if(i < 0) i = 0;
    if(i >= int(rows_.size())) i = rows_.size() - 1;
    setSelectedChannel(rows_[i].ch);
    return i != from;
}

void SpectrumWidget::setSelecting(bool selecting) {
    if(selecting == selecting_) return;
    selecting_ = selecting;
    markDirty(selected_);
}

bool SpectrumWidget::valueFor(uint8_t ch, float& value) const {
    int i = rowIndex(ch);
    if(i < 0 || !rows_[i].measured) return false;
    value = rows_[i].value;
    return true;
}

String SpectrumWidget::valueString(uint8_t ch) const {
    float v;
    if(!valueFor(ch, v)) return "n/a";
    if(unit_ == SpectrumMeasurement::UNIT_DBM) return String(int(lroundf(v))) + "dBm";
    return String(int(lroundf(v))) + "%";
}

int SpectrumWidget::rowIndex(uint8_t ch) const {
    for(size_t i=0; i<rows_.size(); i++) if(rows_[i].ch == ch) return i;
    return -1;
}

void SpectrumWidget::markDirty(uint8_t ch) {
    int i = rowIndex(ch);
    if(i < 0) return;
    rows_[i].dirty = true;
    setNeedsContentsRedraw();
}

void SpectrumWidget::setNeedsFullRedraw(bool needs) {
    Widget::setNeedsFullRedraw(needs);
    if(needs) for(auto& r: rows_) r.dirty = true;
}

float SpectrumWidget::level(float value) const {
    float l;
    // XBee energy detect: about -100 dBm on a quiet channel, -40 dBm is very busy. Airtime: share of time in use.
    if(unit_ == SpectrumMeasurement::UNIT_DBM) l = (value + 100.0f) / 60.0f;
    else l = value / 100.0f;
    if(l < 0) l = 0;
    if(l > 1) l = 1;
    return l;
}

int SpectrumWidget::pitch() const {
    if(rows_.empty()) return 1;
    int p = height_ / rows_.size();
    if(p > 8) p = 8;
    return p < 3 ? 3 : p;
}

// Channel numbers in the left column: every k-th row so that the 10 px font doesn't overlap, always the current one.
void SpectrumWidget::drawLabels() {
    int p = pitch();
    int every = (Display::CHAR_HEIGHT + p - 1) / p;
    int lastLabelBottom = -100;
    Display::display.rect(x_, y_, x_ + LABEL_W - 1, y_ + height_ - 1, bgCol_, true);
    for(size_t i=0; i<rows_.size(); i++) {
        bool isCurrent = rows_[i].ch == current_;
        int ty = y_ + i*p + p/2 - Display::CHAR_HEIGHT/2;
        if(ty < y_) ty = y_;
        if(ty + Display::CHAR_HEIGHT > y_ + height_) ty = y_ + height_ - Display::CHAR_HEIGHT;
        if(!isCurrent && (i % every != 0)) continue;
        if(ty < lastLabelBottom) {
            if(!isCurrent) continue;
        }
        Display::display.text(x_, ty, isCurrent ? Display::WHITE : Display::GREY, String(rows_[i].ch));
        lastLabelBottom = ty + Display::CHAR_HEIGHT;
    }
}

void SpectrumWidget::drawRow(int i) {
    const Row& r = rows_[i];
    int p = pitch();
    int y1 = y_ + i*p, y2 = y1 + p - 2;   // one pixel gap between rows
    int mx = x_ + LABEL_W, bx1 = mx + MARKER_W, bx2 = x_ + width_ - 1;

    Display::display.rect(mx, y1, bx2, y2, bgCol_, true);

    // current channel: a small white arrow pointing at its bar
    if(r.ch == current_) {
        int cy = (y1 + y2) / 2;
        Display::display.vline(mx, y1, y2 - y1 + 1, Display::WHITE);
        Display::display.vline(mx + 1, cy - 1 < y1 ? y1 : cy - 1, 3 > y2 - y1 + 1 ? y2 - y1 + 1 : 3, Display::WHITE);
    }

    if(r.measured) {
        float l = level(r.value);
        int len = barLength(r.value);   // at least 1: a quiet channel still shows that it was measured
        uint8_t col = l < 0.4f ? Display::GREEN : (l < 0.7f ? Display::YELLOW : Display::RED);
        Display::display.rect(bx1 + 1, y1 + 1, bx1 + len, y2 - 1 < y1 + 1 ? y1 + 1 : y2 - 1, col, true);
    } else {
        Display::display.hline(bx1 + 1, (y1 + y2) / 2, 3, Display::GREY);
    }

    if(r.ch == selected_) Display::display.rect(bx1, y1, bx2, y2, selecting_ ? Display::YELLOW : hlCol_, false);
}

Result SpectrumWidget::draw() {
    if(needsFullRedraw_) {
        Display::display.rect(x_, y_, x_ + width_ - 1, y_ + height_ - 1, bgCol_, true);
        drawLabels();
        needsFullRedraw_ = false;
        needsContentsRedraw_ = true;
    }
    if(!needsContentsRedraw_) return RES_OK;
    for(size_t i=0; i<rows_.size(); i++) {
        if(!rows_[i].dirty) continue;
        drawRow(i);
        rows_[i].dirty = false;
    }
    needsContentsRedraw_ = false;
    return RES_OK;
}
