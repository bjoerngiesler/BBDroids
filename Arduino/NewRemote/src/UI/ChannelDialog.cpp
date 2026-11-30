#include "UI/ChannelDialog.h"
#include "UI/UI.h"
#include "RemoteSubsys.h"

using namespace bb::rmt;

static const float ENC_STEP = 10.0;
static const int SCANS = 3;   // per measurement, peak hold
// Live view: the pause after a scan is three times its duration (XBee ~0.1 s, ESP-NOW ~1.3 s), at least this.
static const unsigned long LIVE_MIN_INTERVAL_MS = 1000;
static const unsigned long SLOW_SCAN_MS = 300;   // scans longer than this show an hourglass while they run
static const int HOURGLASS_W = 6, HOURGLASS_H = 9;
static const float DECAY_DB = 3.0f, DECAY_PERCENT = 0.7f;   // per live scan, so old peaks fade

static const char* shortTypeName(ProtocolType t) {
    switch(t) {
    case MONACO_XBEE:   return "XB";
    case MONACO_ESPNOW: return "ESP";
    case MONACO_UDP:    return "UDP";
    case MONACO_BLE:    return "BLE";
    default:            return "?";
    }
}

ChannelDialog::ChannelDialog() {
    titleLabel_ = make_shared<Label>();
    valueLabel_ = make_shared<Label>();
    goLabel_ = make_shared<Label>();
    scanLabel_ = make_shared<Label>();
    backLabel_ = make_shared<Label>();
    spectrum_ = make_shared<SpectrumWidget>();

    titleLabel_->setClipsText();
    valueLabel_->setClipsText();
    for(auto& l: {goLabel_, scanLabel_, backLabel_}) { l->setAutosize(); l->setDrawsFrame(); }
    goLabel_->setTitle("Go");
    scanLabel_->setTitle("Hold");
    backLabel_->setTitle("Back");

    addWidget(titleLabel_);
    addWidget(spectrum_);
    addWidget(valueLabel_);
    addWidget(goLabel_);
    addWidget(scanLabel_);
    addWidget(backLabel_);

    setDrawsFrame();
    setFillsBackground();
    reposition();
}

void ChannelDialog::reposition() {
    int rowH = Display::CHAR_HEIGHT + 2;
    setPosition(Display::MAIN_X, Display::MAIN_Y);
    setSize(Display::MAIN_WIDTH - 1, Display::MAIN_HEIGHT - 1);

    titleLabel_->setPosition(x() + 2, y() + 2);
    titleLabel_->setSize(width() - 4, rowH);

    int by = y() + height() - goLabel_->height() - 2;
    goLabel_->setPosition(x() + 2, by);
    backLabel_->setPosition(x() + width() - backLabel_->width() - 2, by);
    scanLabel_->setPosition((goLabel_->x() + goLabel_->width() + backLabel_->x() - scanLabel_->width()) / 2, by);

    int vy = by - rowH - 1;
    valueLabel_->setPosition(x() + 2, vy);
    valueLabel_->setSize(width() - 4 - HOURGLASS_W - 2, rowH);   // room for the hourglass on the right

    int sy = y() + 2 + rowH + 1;
    spectrum_->setPosition(x() + 2, sy);
    spectrum_->setSize(width() - 4, vy - 2 - sy);
}

void ChannelDialog::setup(Protocol* proto, const String& linkName) {
    proto_ = proto;
    linkName_ = linkName;
    spectrum_->setChannels(proto->availableChannels());
    spectrum_->setCurrentChannel(proto->currentChannel());
    spectrum_->setSelectedChannel(proto->currentChannel());
    selecting_ = true;
    focused_ = ROW_CHANNEL;
    currentEnc_ = 0;
    live_ = true;
    measure();
}

void ChannelDialog::measure() {
    haveMeasurement_ = false;
    if(proto_ == nullptr) return;
    if(proto_->supportsSpectrumMeasurement()) {
        UI::ui.showMessage("Measuring...");
        // A scan is a snapshot (XBee: ~60 ms per channel) and catches bursty traffic such as Wi-Fi only by
        // chance -- show the busiest of a few scans per channel (both units: higher = busier).
        shown_ = SpectrumMeasurement();
        unsigned long start = millis();
        for(int i=0; i<SCANS; i++) {
            bb::Runloop::runloop.excuseOverrun();
            SpectrumMeasurement m;
            if(proto_->measureSpectrum(m)) merge(m, false);
        }
        scanDurationMs_ = (millis() - start) / SCANS;
        if(haveMeasurement_) spectrum_->setMeasurement(shown_);
        else spectrum_->clearMeasurement();
        bb::Runloop::runloop.excuseOverrun();
    }
    lastScanMs_ = millis();
    spectrum_->setCurrentChannel(proto_->currentChannel());
    setNeedsFullRedraw();   // the message covered us
    updateLabels();
}

// Peak hold: a channel shows the busier of the new scan and its old value; with `decay`, the old value fades
// first (both units: higher = busier), so a burst stays visible for a few scans and then goes away.
void ChannelDialog::merge(const SpectrumMeasurement& m, bool decay) {
    if(!haveMeasurement_ || shown_.unit != m.unit) { shown_ = m; haveMeasurement_ = true; return; }
    for(auto& c: m.channels) {
        bool found = false;
        for(auto& s: shown_.channels) {
            if(s.channel != c.channel) continue;
            found = true;
            float old = s.value;
            if(decay) old = (m.unit == SpectrumMeasurement::UNIT_DBM) ? old - DECAY_DB : old * DECAY_PERCENT;
            s.value = c.value > old ? c.value : old;
        }
        if(!found) shown_.channels.push_back(c);
    }
}

// One scan without the "Measuring..." message; only changed rows are redrawn.
void ChannelDialog::liveScan() {
    lastScanMs_ = millis();
    if(proto_ == nullptr || !proto_->supportsSpectrumMeasurement()) return;
    // A slow scan (ESP-NOW ~1.3 s) freezes the display: show an hourglass meanwhile.
    bool slow = scanDurationMs_ > SLOW_SCAN_MS;
    if(slow) drawHourglass(true);
    bb::Runloop::runloop.excuseOverrun();
    SpectrumMeasurement m;
    if(proto_->measureSpectrum(m)) {
        merge(m, true);
        spectrum_->setMeasurement(shown_);
    }
    bb::Runloop::runloop.excuseOverrun();
    scanDurationMs_ = millis() - lastScanMs_;
    lastScanMs_ = millis();   // the pause counts from the end of the (blocking) scan
    if(slow) drawHourglass(false);
    spectrum_->setCurrentChannel(proto_->currentChannel());
    updateLabels();
}

void ChannelDialog::drawHourglass(bool show) {
    int hx = x() + width() - 2 - HOURGLASS_W, hy = valueLabel_->y() + (valueLabel_->height() - HOURGLASS_H) / 2;
    Display::display.rect(hx, hy, hx + HOURGLASS_W - 1, hy + HOURGLASS_H - 1, Display::BLACK, true);
    if(!show) return;
    uint8_t c = Display::YELLOW;
    int x2 = hx + HOURGLASS_W - 1, y2 = hy + HOURGLASS_H - 1, my = hy + HOURGLASS_H / 2;
    Display::display.hline(hx, hy, HOURGLASS_W, c);                  // top and bottom caps
    Display::display.hline(hx, y2, HOURGLASS_W, c);
    Display::display.line(hx + 1, hy + 1, x2 - 2, my, c);             // glass: two funnels meeting in the middle
    Display::display.line(x2 - 1, hy + 1, hx + 2, my, c);
    Display::display.line(hx + 2, my, hx + 1, y2 - 1, c);
    Display::display.line(x2 - 2, my, x2 - 1, y2 - 1, c);
    Display::display.hline(hx + 1, y2 - 1, HOURGLASS_W - 2, c);       // sand at the bottom
}

Result ChannelDialog::draw() {
    unsigned long pause = 3 * scanDurationMs_ > LIVE_MIN_INTERVAL_MS ? 3 * scanDurationMs_ : LIVE_MIN_INTERVAL_MS;
    if(live_ && millis() - lastScanMs_ > pause) liveScan();
    return MultiWidget::draw();
}

void ChannelDialog::updateLabels() {
    String title = linkName_ + " " + shortTypeName(proto_ != nullptr ? proto_->protocolType() : INVALID_PROTOCOL);
    if(proto_ != nullptr) title += " ch" + String(proto_->currentChannel());
    if(!haveMeasurement_) title += " ?";   // no measurement: bars are missing
    titleLabel_->setTitle(title);

    uint8_t sel = spectrum_->selectedChannel();
    String ch = String(sel);
    valueLabel_->setTitle((selecting_ ? "[" + ch + "]" : "Ch" + ch) + " " + spectrum_->valueString(sel));
    valueLabel_->setHighlighted(focused_ == ROW_CHANNEL && !selecting_);
    spectrum_->setSelecting(selecting_);
    scanLabel_->setTitle(live_ ? "Hold" : "Live");   // what pressing it does
    goLabel_->setHighlighted(focused_ == ROW_GO);
    scanLabel_->setHighlighted(focused_ == ROW_SCAN);
    backLabel_->setHighlighted(focused_ == ROW_BACK);
}

void ChannelDialog::takeInputFocus() {
    Input::inst.clearCallbacks();
    Input::inst.setLeftShortPressCallback([this]() { if(selecting_) stepSelection(-1); else move(-1); });
    Input::inst.setRightShortPressCallback([this]() { if(selecting_) stepSelection(1); else move(1); });
    Input::inst.setLeftLongPressCallback([]() { UI::ui.hideDialog(); });   // back, as in the menus
    Input::inst.setConfirmShortPressCallback([this]() { confirm(); });
    Input::inst.setEncTurnCallback([this](float enc) { encInput(enc); });
}

// Left/Right while picking a channel; past the ends, the selection is left -- to Go below, to Back above.
void ChannelDialog::stepSelection(int dir) {
    if(!spectrum_->moveSelection(dir)) {
        selecting_ = false;
        focused_ = dir > 0 ? ROW_GO : ROW_BACK;
        currentEnc_ = 0;
    }
    updateLabels();
}

void ChannelDialog::move(int dir) {
    focused_ = (focused_ + dir + NUM_ROWS) % NUM_ROWS;
    updateLabels();
}

void ChannelDialog::encInput(float enc) {
    if(!selecting_) return;
    currentEnc_ += enc;
    int steps = 0;
    while(currentEnc_ > ENC_STEP) { steps++; currentEnc_ -= ENC_STEP; }
    while(currentEnc_ < -ENC_STEP) { steps--; currentEnc_ += ENC_STEP; }
    if(steps != 0) { spectrum_->moveSelection(steps); updateLabels(); }
}

void ChannelDialog::confirm() {
    switch(focused_) {
    case ROW_CHANNEL:
        selecting_ = !selecting_;
        if(!selecting_) focused_ = ROW_GO;   // picked a channel: next step is usually Go
        currentEnc_ = 0;
        updateLabels();
        break;
    case ROW_GO:
        go();
        break;
    case ROW_SCAN:
        live_ = !live_;
        if(live_) liveScan();
        updateLabels();
        break;
    default:
        UI::ui.hideDialog();
        break;
    }
}

void ChannelDialog::go() {
    if(proto_ == nullptr) return;
    uint8_t target = spectrum_->selectedChannel();
    if(target == proto_->currentChannel()) {
        UI::ui.showMessage("Already on ch" + String(target), 1500);
        setNeedsFullRedraw();
        return;
    }
    size_t n = proto_->pairedNodes().size();
    String question = "Move " + (n == 0 ? String("this remote") : (n == 1 ? String("1 node") : String(n) + " nodes")) +
                      " to ch" + String(target) + "?";
    // The confirm dialog hides itself (and us) before calling back; we show ourselves again afterwards.
    UI::ui.showConfirmDialog(question, "Yes", "No", [this, target](bool yes) {
        if(yes) changeTo(target);
        UI::ui.showDialog(this);
    });
}

void ChannelDialog::changeTo(uint8_t channel) {
    UI::ui.showMessage("Changing to ch" + String(channel) + "...");
    bool ok = RemoteSubsys::inst.changeChannel(proto_, channel);
    uint8_t now = proto_->currentChannel();

    if(ok) {
        UI::ui.showMessage("Now on ch" + String(now), 2000, Display::LIGHTGREEN1);
    } else if(now == channel) {
        // everyone arrived, but not every node confirmed the commit -- those fall back by themselves
        UI::ui.showMessage("On ch" + String(now) + ", not all confirmed", 3000, Display::YELLOW);
    } else {
        UI::ui.showMessage("Failed, still ch" + String(now), 3000, Display::LIGHTRED1);
    }

    spectrum_->setCurrentChannel(now);
    spectrum_->setSelectedChannel(now);
    focused_ = ROW_BACK;
    selecting_ = false;
    setNeedsFullRedraw();
    updateLabels();
}
