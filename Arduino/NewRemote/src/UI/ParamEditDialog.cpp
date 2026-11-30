#include "UI/ParamEditDialog.h"
#include "UI/UI.h"
#include <math.h>

using bb::rmt::Parameter;

static const float ENC_STEP = 10.0;

ParamEditDialog::ParamEditDialog() {
    titleLabel_ = make_shared<Label>();
    valueLabel_ = make_shared<Label>();
    rangeLabel_ = make_shared<Label>();
    okLabel_ = make_shared<Label>();
    cancelLabel_ = make_shared<Label>();

    titleLabel_->setClipsText();
    valueLabel_->setClipsText();
    rangeLabel_->setClipsText();
    rangeLabel_->setForegroundColor(Display::LIGHTGREY);
    okLabel_->setAutosize();
    okLabel_->setTitle("OK");
    okLabel_->setDrawsFrame();
    cancelLabel_->setAutosize();
    cancelLabel_->setTitle("Cancel");
    cancelLabel_->setDrawsFrame();

    addWidget(titleLabel_);
    addWidget(valueLabel_);
    addWidget(rangeLabel_);
    addWidget(okLabel_);
    addWidget(cancelLabel_);

    setDrawsFrame();
    setFillsBackground();
    reposition();
}

void ParamEditDialog::setup(const String& title, Parameter::Type type, double value,
                            bool hasMin, double min, bool hasMax, double max, double step) {
    type_ = type;
    value_ = value;
    hasMin_ = hasMin; min_ = min;
    hasMax_ = hasMax; max_ = max;
    if(step <= 0) {
        if(type == Parameter::TYPE_FLOAT) step = (hasMin && hasMax && max > min) ? (max - min) / 100.0 : 0.1;
        else step = 1;
    }
    step_ = step;
    editing_ = false;
    focused_ = ROW_VALUE;
    currentEnc_ = 0;

    titleLabel_->setTitle(title);
    if(type == Parameter::TYPE_BOOL) rangeLabel_->setTitle("On / Off");
    else if(hasMin || hasMax) rangeLabel_->setTitle("[" + (hasMin ? formatValue(min) : String("")) + ".." +
                                                    (hasMax ? formatValue(max) : String("")) + "]");
    else rangeLabel_->setTitle("unbounded");
    updateLabels();
}

void ParamEditDialog::reposition() {
    int rowH = Display::CHAR_HEIGHT + 2;
    setSize(Display::MAIN_WIDTH - 4, 3*rowH + okLabel_->height() + 10);
    centerOnMain();

    int y = this->y() + 2;
    for(auto& l: {titleLabel_, valueLabel_, rangeLabel_}) {
        l->setPosition(x() + 2, y);
        l->setSize(width() - 4, rowH);
        y += rowH;
    }
    okLabel_->setPosition(x() + 2, this->y() + height() - okLabel_->height() - 2);
    cancelLabel_->setPosition(x() + width() - cancelLabel_->width() - 2, okLabel_->y());
}

String ParamEditDialog::formatValue(double v) {
    char buf[24];
    switch(type_) {
    case Parameter::TYPE_BOOL: return v != 0 ? "On" : "Off";
    case Parameter::TYPE_FLOAT: snprintf(buf, sizeof(buf), "%g", v); return buf;
    default: snprintf(buf, sizeof(buf), "%ld", (long)lround(v)); return buf;
    }
}

void ParamEditDialog::updateLabels() {
    String v = formatValue(value_);
    valueLabel_->setTitle(editing_ ? "[" + v + "]" : v);
    valueLabel_->setHighlighted(focused_ == ROW_VALUE);
    valueLabel_->setHighlightColor(editing_ ? Display::YELLOW : Display::LIGHTBLUE2);   // focused row draws in the highlight color
    okLabel_->setHighlighted(focused_ == ROW_OK);
    cancelLabel_->setHighlighted(focused_ == ROW_CANCEL);
}

void ParamEditDialog::takeInputFocus() {
    Input::inst.clearCallbacks();
    Input::inst.setLeftShortPressCallback([this]() { if(editing_) change(-1); else move(-1); });
    Input::inst.setRightShortPressCallback([this]() { if(editing_) change(1); else move(1); });
    // long press Left: ten steps while editing, otherwise back as in the menus
    Input::inst.setLeftLongPressCallback([this]() { if(editing_) change(-10); else UI::ui.hideDialog(); });
    Input::inst.setRightLongPressCallback([this]() { if(editing_) change(10); });
    Input::inst.setConfirmShortPressCallback([this]() { confirm(); });
    Input::inst.setEncTurnCallback([this](float enc) { encInput(enc); });
}

void ParamEditDialog::move(int dir) {
    focused_ = (focused_ + dir + NUM_ROWS) % NUM_ROWS;
    updateLabels();
}

void ParamEditDialog::change(int steps) {
    if(type_ == Parameter::TYPE_BOOL) {
        value_ = (value_ != 0) ? 0 : 1;
    } else {
        value_ += steps * step_;
        if(type_ == Parameter::TYPE_INT) value_ = lround(value_);
        if(hasMin_ && value_ < min_) value_ = min_;
        if(hasMax_ && value_ > max_) value_ = max_;
    }
    updateLabels();
}

void ParamEditDialog::encInput(float enc) {
    if(!editing_) return;
    currentEnc_ += enc;
    int steps = 0;
    while(currentEnc_ > ENC_STEP) { steps++; currentEnc_ -= ENC_STEP; }
    while(currentEnc_ < -ENC_STEP) { steps--; currentEnc_ += ENC_STEP; }
    if(steps != 0) change(steps);
}

void ParamEditDialog::confirm() {
    switch(focused_) {
    case ROW_VALUE:
        editing_ = !editing_;
        currentEnc_ = 0;
        updateLabels();
        break;
    case ROW_OK: {
        auto cb = okCB_;
        double v = value_;
        UI::ui.hideDialog();
        if(cb) cb(v);
        break;
    }
    default:
        UI::ui.hideDialog();
        break;
    }
}
