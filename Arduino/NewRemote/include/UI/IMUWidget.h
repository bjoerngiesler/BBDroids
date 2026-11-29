#if !defined(IMUWIDGET_H)
#define IMUWIDGET_H

#include "UI/Widget.h"

class IMUWidget: public Widget {
public:
    IMUWidget();

    virtual Result draw();
    virtual void setRPH(float r, float p, float h);
    virtual void setAccel(float x, float y, float z);
    virtual void setShowsText(bool shows=true);
    virtual void setShowsAccel(bool shows=true);
protected:
    float roll_, pitch_, heading_, accelX_, accelY_, accelZ_;
    uint8_t horizX1Old_, horizY1Old_, horizX2Old_, horizY2Old_;
    uint8_t headingX1Old_, headingY1Old_, headingX2Old_, headingY2Old_;
    uint8_t axOld_, ayOld_, azOld_;
    // What is on screen. drawnValid_ false: nothing drawn since the last full redraw (nothing to erase).
    // Redraw only when a line end or the text actually changes -- not on every IMU sample.
    bool drawnValid_ = false, headingDrawn_ = false;
    
    static const uint8_t BUFLEN=16;
    char buf_[BUFLEN];
    bool showsText_;

    bool showsAccel_;
};

#endif // RWIDGET_H