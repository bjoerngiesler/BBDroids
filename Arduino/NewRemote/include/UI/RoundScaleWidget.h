#if !defined(ROUNDSCALEWIDGET_H)
#define ROUNDSCALEWIDGET_H

#include "UI/Widget.h"
#include "Input.h"

class RoundScaleWidget: public Widget {
public:
    RoundScaleWidget();

    virtual Result draw();

    virtual void setAngle(float angle, bool radians = false);
    virtual void setStartEndAngle(float start, float end);
    virtual void setValue(float value);
    virtual void setMinMaxValue(float min, float max);
    virtual void setInfinite();

protected:
    //! Center and needle end point (inside the outline) for an angle in radians.
    void geometry(float angle, int& cx, int& cy, int& ex, int& ey);

    float angle_, oldAngle_;
    int drawnEX_ = -1, drawnEY_ = -1;   // needle end as drawn; -1: none. Redraw only when it moves a pixel.
    bool infinite_;
    float start_, end_;
    float min_, max_;
};

#endif // ROUNDSCALEWIDGET_H