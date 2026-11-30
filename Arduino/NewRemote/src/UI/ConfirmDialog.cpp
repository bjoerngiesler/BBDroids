#include "UI/ConfirmDialog.h"
#include "UI/UI.h"

ConfirmDialog::ConfirmDialog() {
    questionLabel_ = make_shared<Label>();
    questionLabel_->setAutosize();
    questionLabel_->setLinebreak();
    yesLabel_ = make_shared<Label>();
    yesLabel_->setAutosize();
    yesLabel_->setDrawsFrame();
    noLabel_ = make_shared<Label>();
    noLabel_->setAutosize();
    noLabel_->setDrawsFrame();

    addWidget(questionLabel_);
    addWidget(yesLabel_);
    addWidget(noLabel_);

    setQuestion("Sure?");
    setAnswers("Yes", "No");

    setDrawsFrame();
    setFillsBackground();
}

void ConfirmDialog::setQuestion(const String& question) {
    questionLabel_->setTitle(question);
    reposition();
}

void ConfirmDialog::setAnswers(const String& yes, const String& no) {
    yesLabel_->setTitle(yes);
    noLabel_->setTitle(no);
    reposition();
}

void ConfirmDialog::reposition() {
    int w = Display::MAIN_WIDTH - 4;
    int h = questionLabel_->height() + yesLabel_->height() + 8;
    setSize(w, h);
    centerOnMain();

    questionLabel_->setPosition(x() + (width() - questionLabel_->width())/2, y() + 2);
    yesLabel_->setPosition(x() + 2, y() + height() - yesLabel_->height() - 2);
    noLabel_->setPosition(x() + width() - noLabel_->width() - 2, yesLabel_->y());
}

void ConfirmDialog::takeInputFocus() {
    yesFocused_ = false;
    yesLabel_->setHighlighted(false);
    noLabel_->setHighlighted(true);

    Input::inst.clearCallbacks();
    Input::inst.setLeftShortPressCallback([this]() { toggle(); });
    Input::inst.setRightShortPressCallback([this]() { toggle(); });
    Input::inst.setConfirmShortPressCallback([this]() { answer(yesFocused_); });
    Input::inst.setLeftLongPressCallback([this]() { answer(false); });   // back, as in the menus
}

void ConfirmDialog::toggle() {
    yesFocused_ = !yesFocused_;
    yesLabel_->setHighlighted(yesFocused_);
    noLabel_->setHighlighted(!yesFocused_);
}

void ConfirmDialog::answer(bool yes) {
    auto cb = cb_;
    UI::ui.hideDialog();
    if(cb) cb(yes);
}
