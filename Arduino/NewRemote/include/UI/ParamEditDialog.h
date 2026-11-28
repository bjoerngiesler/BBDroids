#if !defined(PARAMEDITDIALOG_H)
#define PARAMEDITDIALOG_H

#include "UI/MultiWidget.h"
#include "UI/Label.h"
#include <BBRParameters.h>

using namespace std;

//! Edit a numeric or bool parameter (e.g. of another node): title, value, bounds, OK / Cancel.
//! Left/Right move between value, OK and Cancel. Confirm on the value enters edit mode (value shown in brackets):
//! Left/Right change it by one step, long press by ten steps, the encoder by one step per detent; bools toggle.
//! Confirm leaves edit mode. The dialog hides itself before calling the OK callback.
class ParamEditDialog: public MultiWidget {
public:
    ParamEditDialog();

    //! step <= 0 picks a default: 1 for ints, a hundredth of the range (or 0.1 if unbounded) for floats.
    void setup(const String& title, bb::rmt::Parameter::Type type, double value,
               bool hasMin, double min, bool hasMax, double max, double step);
    void setOKCallback(std::function<void(double value)> cb) { okCB_ = cb; }

    virtual void takeInputFocus();

protected:
    enum Row { ROW_VALUE = 0, ROW_OK, ROW_CANCEL, NUM_ROWS };

    void reposition();
    void updateLabels();
    void move(int dir);
    void confirm();
    void change(int steps);
    void encInput(float enc);
    String formatValue(double v);

    shared_ptr<Label> titleLabel_, valueLabel_, rangeLabel_, okLabel_, cancelLabel_;
    bb::rmt::Parameter::Type type_ = bb::rmt::Parameter::TYPE_INT;
    double value_ = 0, min_ = 0, max_ = 0, step_ = 1;
    bool hasMin_ = false, hasMax_ = false;
    bool editing_ = false;
    int focused_ = ROW_VALUE;
    float currentEnc_ = 0;
    std::function<void(double)> okCB_ = nullptr;
};

#endif // PARAMEDITDIALOG_H
