#if !defined(BUTTONVISWIDGET_H)
#define BUTTONVISWIDGET_H

#include "UI/Widget.h"

//! One remote button on the main screen: frame in the accent color, red fill while pressed (or latched), and
//! centered either its number or, if it does incremental rotation, a mini horizon symbol.
class ButtonVisWidget: public Widget {
public:
    void setNumber(uint8_t n) { if(n != number_) { number_ = n; setNeedsFullRedraw(); } }
    void setPressed(bool p) { if(p != pressed_) { pressed_ = p; setNeedsFullRedraw(); } }
    void setIncrementalRot(bool r) { if(r != incrRot_) { incrRot_ = r; setNeedsFullRedraw(); } }
    void setAccentColor(uint8_t c) { if(c != accent_) { accent_ = c; setNeedsFullRedraw(); } }

    virtual Result draw();

protected:
    uint8_t number_ = 1;
    bool pressed_ = false, incrRot_ = false;
    uint8_t accent_ = Display::LIGHTBLUE2;
};

#endif // BUTTONVISWIDGET_H
