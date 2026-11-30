#if !defined(BUTTONMODEDIALOG_H)
#define BUTTONMODEDIALOG_H

#include "UI/MultiWidget.h"
#include "UI/Label.h"
#include "Input.h"
#include "RemoteSubsys.h"

using namespace std;

//! Edit one button's function: incremental rotation or translation (two checkboxes, at most one checked),
//! mode immediate/toggle (radio).
//! Left/Right move through the rows and OK/Cancel, Confirm toggles / selects / closes.
//! The dialog hides itself before calling the OK callback.
class ButtonModeDialog: public MultiWidget {
public:
    ButtonModeDialog();

    void setup(const String& title, RemoteSubsys::ButtonFunction function, Input::ButtonMode mode);
    void setOKCallback(std::function<void(RemoteSubsys::ButtonFunction function, Input::ButtonMode mode)> cb) { okCB_ = cb; }

    virtual void takeInputFocus();

protected:
    enum Row { ROW_INCROT = 0, ROW_INCPOS, ROW_IMMEDIATE, ROW_TOGGLE, ROW_OK, ROW_CANCEL, NUM_ROWS };

    void reposition();
    void updateLabels();
    void move(int dir);
    void confirm();
    Label* rowLabel(int row);

    shared_ptr<Label> titleLabel_, incRotLabel_, incPosLabel_, immediateLabel_, toggleLabel_, okLabel_, cancelLabel_;
    RemoteSubsys::ButtonFunction function_ = RemoteSubsys::FUNCTION_NONE;
    Input::ButtonMode mode_ = Input::BUTTON_MODE_IMMEDIATE;
    int focused_ = ROW_INCROT;
    std::function<void(RemoteSubsys::ButtonFunction, Input::ButtonMode)> okCB_ = nullptr;
};

#endif // BUTTONMODEDIALOG_H
