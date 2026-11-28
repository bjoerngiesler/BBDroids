#if !defined(CONFIRMDIALOG_H)
#define CONFIRMDIALOG_H

#include "UI/MultiWidget.h"
#include "UI/Label.h"

using namespace std;

//! Yes/No question. Left/Right switch between the two answers (No is preselected), Confirm picks one.
//! The dialog hides itself before calling the callback, so the callback may switch the main widget.
class ConfirmDialog: public MultiWidget {
public:
    ConfirmDialog();

    void setQuestion(const String& question);
    void setAnswers(const String& yes, const String& no);
    void setCallback(std::function<void(bool yes)> cb) { cb_ = cb; }

    virtual void takeInputFocus();

protected:
    void reposition();
    void toggle();
    void answer(bool yes);

    shared_ptr<Label> questionLabel_, yesLabel_, noLabel_;
    bool yesFocused_ = false;
    std::function<void(bool)> cb_ = nullptr;
};

#endif // CONFIRMDIALOG_H
