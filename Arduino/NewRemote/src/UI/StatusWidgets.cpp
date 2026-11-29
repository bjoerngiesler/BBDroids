#include "UI/StatusWidgets.h"
#include "UI/Display.h"
#include <math.h>

void SignalWidget::packetReceived(uint8_t seqnum, int modulo) {
    int missed = 0;
    if(haveLast_ && modulo > 0) {
        int diff = (int(seqnum) - int(lastSeqnum_) + modulo) % modulo;
        if(diff > 1) missed = diff - 1;
    }
    // exponential smoothing over roughly the last 20 packets
    float lossNow = float(missed) / float(missed + 1);
    loss_ = 0.95f * loss_ + 0.05f * lossNow;
    lastSeqnum_ = seqnum;
    haveLast_ = true;
    lastMs_ = millis();
}

int SignalWidget::bars() {
    if(!active_ || lastMs_ == 0 || millis() - lastMs_ > NOCOMM_MS) return 0;
    if(loss_ < 0.05f) return 4;
    if(loss_ < 0.15f) return 3;
    if(loss_ < 0.35f) return 2;
    return 1;
}

Result SignalWidget::draw() {
    int b = bars();
    if(!needsFullRedraw_ && b == drawnBars_) return RES_OK;

    if(needsFullRedraw_) {
        Display::display.rect(x_, y_, x_ + width_ - 1, y_ + height_ - 1, Display::BLACK, true);
        needsFullRedraw_ = false;
    }
    uint8_t letterCol = !active_ ? Display::GREY : (b == 0 ? Display::LIGHTRED1 : Display::WHITE);
    Display::display.text(x_, y_ + 1, letterCol, String(c_));

    uint8_t col = b >= 3 ? Display::GREEN : (b == 2 ? Display::YELLOW : Display::RED);
    int bottom = y_ + height_ - 2;
    for(int i=0; i<4; i++) {
        int bh = 2 + i*2, bx = x_ + Display::CHAR_WIDTH + 2 + i*4;
        Display::display.rect(bx, bottom - bh, bx + 2, bottom, i < b ? col : Display::GREY, true);
    }
    drawnBars_ = b;
    return RES_OK;
}

void BatteryWidget::setLevel(float level) {
    if(!(level > 0)) level = 0;          // also catches NaN
    if(level > 1) level = 1;
    // 5% steps with hysteresis: ADC noise around a step boundary made it redraw (several ms over the UART) all the time
    if(percent_ >= 0 && fabsf(level * 100 - percent_) < 4) return;
    percent_ = int(roundf(level * 20)) * 5;
}

Result BatteryWidget::draw() {
    if(!needsFullRedraw_ && percent_ == drawnPercent_) return RES_OK;
    if(needsFullRedraw_) {
        // our part of the top bar's separator line (the title label draws the rest)
        Display::display.hline(x_, y_ + height_, width_, frameCol_);
        needsFullRedraw_ = false;
    }

    // layout from the right: nub (2px), body 19x7, gap, "100%"
    int bx2 = x_ + width_ - 4, bx1 = bx2 - 18;
    int by1 = y_ + (height_ - 7)/2, by2 = by1 + 6;
    Display::display.rect(x_, y_, x_ + width_ - 1, y_ + height_ - 1, Display::BLACK, true);

    String txt = String(percent_ < 0 ? 0 : percent_) + "%";
    int tx = bx1 - 3 - txt.length() * Display::CHAR_WIDTH;
    Display::display.text(tx, y_, Display::WHITE, txt);

    Display::display.rect(bx1, by1, bx2, by2, Display::WHITE, false);
    Display::display.rect(bx2 + 1, by1 + 2, bx2 + 2, by2 - 2, Display::WHITE, true);
    uint8_t col = percent_ > 40 ? Display::GREEN : (percent_ > 15 ? Display::YELLOW : Display::RED);
    int fillW = (bx2 - bx1 - 3) * (percent_ < 0 ? 0 : percent_) / 100;
    if(fillW > 0) Display::display.rect(bx1 + 2, by1 + 2, bx1 + 2 + fillW, by2 - 2, col, true);

    drawnPercent_ = percent_;
    return RES_OK;
}

Result ProtocolIconWidget::draw() {
    if(!needsFullRedraw_) return RES_OK;
    needsFullRedraw_ = needsContentsRedraw_ = false;

    using namespace bb::rmt;
    const char* label = "--";
    uint8_t bg = Display::BLACK, fg = Display::GREY, frame = Display::GREY;
    const uint8_t MONACO_BG = Display::DARKBLUE;
    switch(type_) {
    case MONACO_ESPNOW:  label = "ESP"; bg = MONACO_BG; fg = Display::WHITE; frame = Display::LIGHTBLUE2; break;
    case MONACO_XBEE:    label = "XB";  bg = MONACO_BG; fg = Display::WHITE; frame = Display::LIGHTBLUE2; break;
    case MONACO_UDP:     label = "UDP"; bg = MONACO_BG; fg = Display::WHITE; frame = Display::LIGHTBLUE2; break;
    case MONACO_BLE:     label = "BLE"; bg = MONACO_BG; fg = Display::WHITE; frame = Display::LIGHTBLUE2; break;
    case SPHERO_BLE:     label = "SPH"; bg = Display::GREY; fg = Display::WHITE; frame = Display::LIGHTGREY; break;
    case DROIDDEPOT_BLE: label = "DD";  bg = Display::DARKRED; fg = Display::WHITE; frame = Display::LIGHTRED1; break;
    case MONACO_SAT:     label = "SAT"; bg = Display::DARKYELLOW; fg = Display::BLACK; frame = Display::YELLOW; break;
    case SPEKTRUM_DSSS:  label = "DSM"; bg = Display::DARKYELLOW; fg = Display::BLACK; frame = Display::YELLOW; break;
    default: break;
    }

    int x2 = x_ + width_ - 1, y2 = y_ + height_ - 1;
    Display::display.rect(x_, y_, x2, y2, bg, true);
    Display::display.rect(x_, y_, x2, y2, frame, false);
    int tx = x_ + (width_ - int(strlen(label)) * Display::CHAR_WIDTH) / 2;
    Display::display.text(tx, y_ + 1, fg, label);
    return RES_OK;
}
