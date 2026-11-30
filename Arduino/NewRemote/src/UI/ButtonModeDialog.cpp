#include "UI/ButtonModeDialog.h"
#include "UI/UI.h"

ButtonModeDialog::ButtonModeDialog() {
    titleLabel_ = make_shared<Label>();
    incRotLabel_ = make_shared<Label>();
    incPosLabel_ = make_shared<Label>();
    immediateLabel_ = make_shared<Label>();
    toggleLabel_ = make_shared<Label>();
    okLabel_ = make_shared<Label>();
    cancelLabel_ = make_shared<Label>();

    for(auto& l: {incRotLabel_, incPosLabel_, immediateLabel_, toggleLabel_}) {
        l->setJustification(Label::LEFT_JUSTIFIED, Label::VER_CENTERED);
    }
    okLabel_->setAutosize();
    okLabel_->setTitle("OK");
    okLabel_->setDrawsFrame();
    cancelLabel_->setAutosize();
    cancelLabel_->setTitle("Cancel");
    cancelLabel_->setDrawsFrame();

    addWidget(titleLabel_);
    addWidget(incRotLabel_);
    addWidget(incPosLabel_);
    addWidget(immediateLabel_);
    addWidget(toggleLabel_);
    addWidget(okLabel_);
    addWidget(cancelLabel_);

    setDrawsFrame();
    setFillsBackground();
    reposition();
    updateLabels();
}

void ButtonModeDialog::setup(const String& title, RemoteSubsys::ButtonFunction function, Input::ButtonMode mode) {
    titleLabel_->setTitle(title);
    function_ = function;
    mode_ = mode;
    focused_ = ROW_INCROT;
    updateLabels();
}

void ButtonModeDialog::reposition() {
    int rowH = Display::CHAR_HEIGHT + 2;
    setSize(Display::MAIN_WIDTH - 4, 5*rowH + okLabel_->height() + 10);
    centerOnMain();

    int y = this->y() + 2;
    for(auto& l: {titleLabel_, incRotLabel_, incPosLabel_, immediateLabel_, toggleLabel_}) {
        l->setPosition(x() + 2, y);
        l->setSize(width() - 4, rowH);
        y += rowH;
    }
    okLabel_->setPosition(x() + 2, this->y() + height() - okLabel_->height() - 2);
    cancelLabel_->setPosition(x() + width() - cancelLabel_->width() - 2, okLabel_->y());
}

Label* ButtonModeDialog::rowLabel(int row) {
    switch(row) {
    case ROW_INCROT: return incRotLabel_.get();
    case ROW_INCPOS: return incPosLabel_.get();
    case ROW_IMMEDIATE: return immediateLabel_.get();
    case ROW_TOGGLE: return toggleLabel_.get();
    case ROW_OK: return okLabel_.get();
    default: return cancelLabel_.get();
    }
}

// Checkbox and radio state are shown as text prefixes; the focused row is highlighted.
void ButtonModeDialog::updateLabels() {
    incRotLabel_->setTitle(String(function_ == RemoteSubsys::FUNCTION_INC_ROT ? "[x]" : "[ ]") + " Inc.Rot");
    incPosLabel_->setTitle(String(function_ == RemoteSubsys::FUNCTION_INC_POS ? "[x]" : "[ ]") + " Inc.Pos");
    immediateLabel_->setTitle(String(mode_ == Input::BUTTON_MODE_IMMEDIATE ? "(*)" : "( )") + " Immed.");
    toggleLabel_->setTitle(String(mode_ == Input::BUTTON_MODE_TOGGLE ? "(*)" : "( )") + " Toggle");
    for(int r=0; r<NUM_ROWS; r++) rowLabel(r)->setHighlighted(r == focused_);
}

void ButtonModeDialog::takeInputFocus() {
    Input::inst.clearCallbacks();
    Input::inst.setLeftShortPressCallback([this]() { move(-1); });
    Input::inst.setRightShortPressCallback([this]() { move(1); });
    Input::inst.setConfirmShortPressCallback([this]() { confirm(); });
    Input::inst.setLeftLongPressCallback([]() { UI::ui.hideDialog(); });   // back, as in the menus
}

void ButtonModeDialog::move(int dir) {
    focused_ = (focused_ + dir + NUM_ROWS) % NUM_ROWS;
    updateLabels();
}

void ButtonModeDialog::confirm() {
    switch(focused_) {
    case ROW_INCROT:   // the two functions exclude each other: checking one unchecks the other
        function_ = function_ == RemoteSubsys::FUNCTION_INC_ROT ? RemoteSubsys::FUNCTION_NONE : RemoteSubsys::FUNCTION_INC_ROT;
        updateLabels(); break;
    case ROW_INCPOS:
        function_ = function_ == RemoteSubsys::FUNCTION_INC_POS ? RemoteSubsys::FUNCTION_NONE : RemoteSubsys::FUNCTION_INC_POS;
        updateLabels(); break;
    case ROW_IMMEDIATE: mode_ = Input::BUTTON_MODE_IMMEDIATE; updateLabels(); break;
    case ROW_TOGGLE: mode_ = Input::BUTTON_MODE_TOGGLE; updateLabels(); break;
    case ROW_OK: {
        auto cb = okCB_;
        RemoteSubsys::ButtonFunction f = function_;
        Input::ButtonMode m = mode_;
        UI::ui.hideDialog();
        if(cb) cb(f, m);
        break;
    }
    default:
        UI::ui.hideDialog();
        break;
    }
}
