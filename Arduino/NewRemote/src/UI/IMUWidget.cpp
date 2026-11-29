#include "UI/IMUWidget.h"

using namespace bb;

IMUWidget::IMUWidget() {
    accelX_ = accelY_ = accelZ_ = 0;
    roll_ = pitch_ = heading_ = 0;
    showsText_ = false;
    showsAccel_ = false;
    snprintf(buf_, BUFLEN, "R? P? H?");
}

Result IMUWidget::draw() {
    int diam, x, y;

    if(height_ < width_/2) {
        diam = height_;
        x = diam/2;
    } else {
        diam = width_;
        x = diam/2;
    }
    
    float rad = diam/2;
    y = rad;

    x += x_;
    y += y_;

    if(needsFullRedraw_) {
        if(drawsShadow_) drawShadowCircle(x, y, rad);
        Display::display.circle(x, y, rad, bgCol_, true);
        Display::display.circle(x, y, rad, fgCol_, false);
        needsFullRedraw_ = false;
        needsContentsRedraw_ = true;
        drawnValid_ = false;          // background is clean, nothing to erase
    }

    if(!needsContentsRedraw_) return RES_OK;
    needsContentsRedraw_ = false;

    float r = rad-3;

    // --- compute what should be on screen ---

    // horizon line: y = ax+b, intersected with the circle r^2 = x^2+y^2
    float a = tan(DEG_TO_RAD*heading_);
    float b = -sin(DEG_TO_RAD*pitch_) * r;
    float p = (2*a*b)/(1+a*a);
    float q = (b*b-r*r)/(1+a*a);
    float xinters1 = -1*(p/2)-sqrt((p*p)/4-q);
    float xinters2 = -1*(p/2)+sqrt((p*p)/4-q);
    float yinters1 = a*xinters1+b;
    float yinters2 = a*xinters2+b;

    uint8_t horizX1 = x + xinters1, horizY1 = y + yinters1;
    uint8_t horizX2 = x + xinters2, horizY2 = y + yinters2;

    // heading marker: perpendicular to the horizon
    float headingposx = sin(DEG_TO_RAD*roll_)*cos(DEG_TO_RAD*heading_)*r;
    float headingposy = a*headingposx + b;
    float ainv = -1/a;
    float binv = headingposy - ainv*headingposx;
    p = (2*ainv*binv)/(1+ainv*ainv);
    q = (binv*binv-r*r)/(1+ainv*ainv);
    xinters1 = -1*(p/2)-sqrt((p*p)/4-q);
    xinters2 = -1*(p/2)+sqrt((p*p)/4-q);
    yinters1 = ainv*xinters1 + binv;
    yinters2 = ainv*xinters2 + binv;

    bool headingOK = !isnan(xinters1) && !isnan(xinters2);
    uint8_t headingX1 = 0, headingY1 = 0, headingX2 = 0, headingY2 = 0;
    if(headingOK) {
        if(yinters2 > yinters1) {
            headingX1 = x + xinters2;
            headingY1 = y + yinters2;
        } else {
            headingX1 = x + xinters1;
            headingY1 = y + yinters1;
        }
        headingX2 = x + headingposx;
        headingY2 = y + headingposy;
    }

    int axisX = x, axisY = y-rad/3;
    int axisMax = rad/2;
    uint8_t ax = constrain(accelX_, -1.0, 1.0)*axisMax + axisX;
    uint8_t ay = constrain(accelY_, -1.0, 1.0)*axisMax + axisY;
    uint8_t az = (constrain(accelZ_, -1.0, 1.0)/1.414)*axisMax;

    char newBuf[BUFLEN];
    snprintf(newBuf, BUFLEN, "R%d P%d H%d", int(roll_), int(pitch_), int(heading_));

    // --- nothing visible changed? then don't touch the display ---
    bool horizSame = horizX1 == horizX1Old_ && horizY1 == horizY1Old_ && horizX2 == horizX2Old_ && horizY2 == horizY2Old_;
    bool headingSame = headingOK == headingDrawn_ &&
        (!headingOK || (headingX1 == headingX1Old_ && headingY1 == headingY1Old_ &&
                        headingX2 == headingX2Old_ && headingY2 == headingY2Old_));
    bool accelSame = !showsAccel_ || (ax == axOld_ && ay == ayOld_ && az == azOld_);
    bool textSame = !showsText_ || strcmp(newBuf, buf_) == 0;
    if(drawnValid_ && horizSame && headingSame && accelSame && textSame) return RES_OK;

    // --- erase what was drawn ---
    int textx = x - (strlen(buf_) * Display::CHAR_WIDTH)/2;
    int texty = y - Display::CHAR_HEIGHT/2;
    if(drawnValid_) {
        if(showsText_) Display::display.text(textx, texty, bgCol_, buf_);
        if(headingDrawn_) Display::display.line(headingX1Old_, headingY1Old_, headingX2Old_, headingY2Old_, bgCol_);
        Display::display.line(horizX1Old_, horizY1Old_, horizX2Old_, horizY2Old_, bgCol_);
        if(showsAccel_) {
            Display::display.line(axisX, axisY, axOld_, axisY, bgCol_);
            Display::display.line(axisX, axisY, axisX, ayOld_, bgCol_);
            Display::display.line(axisX, axisY, azOld_+axisX, axisY-azOld_, bgCol_);
        }
        Display::display.circle(x, y, rad, fgCol_, false);   // erasing may have touched the outline
    }

    // --- draw ---
    Display::display.line(horizX1, horizY1, horizX2, horizY2, cursorCol_);
    horizX1Old_ = horizX1; horizY1Old_ = horizY1;
    horizX2Old_ = horizX2; horizY2Old_ = horizY2;

    if(headingOK) {
        Display::display.line(headingX1, headingY1, headingX2, headingY2, cursorCol_);
        headingX1Old_ = headingX1; headingY1Old_ = headingY1;
        headingX2Old_ = headingX2; headingY2Old_ = headingY2;
    }
    headingDrawn_ = headingOK;

    if(showsAccel_) {
        Display::display.line(axisX, axisY, ax, axisY, Display::LIGHTRED2);
        Display::display.line(axisX, axisY, axisX, ay, Display::LIGHTGREEN2);
        Display::display.line(axisX, axisY, az+axisX, axisY-az, Display::LIGHTBLUE2);
        axOld_ = ax;
        ayOld_ = ay;
        azOld_ = az;
    }

    if(showsText_) {
        strcpy(buf_, newBuf);
        textx = x - (strlen(buf_) * Display::CHAR_WIDTH)/2;
        Display::display.text(textx, texty, fgCol_, buf_);
    }
    drawnValid_ = true;

    return RES_OK;
}   

void IMUWidget::setRPH(float r, float p, float h) {
    // yeah yeah, these are drawn swapped. So sue me.
    roll_ = p;
    pitch_ = r;
    heading_ = h;

    setNeedsContentsRedraw();
}

void IMUWidget::setAccel(float x, float y, float z) {
    accelX_ = x;
    accelY_ = y;
    accelZ_ = z;
    //Console::console.printfBroadcast("Ax:%f Ay:%f Az:%f\n", accelX_, accelY_, accelZ_);
    setNeedsContentsRedraw();
}

void IMUWidget::setShowsText(bool shows) {
    showsText_ = shows;
    if(showsText_ == false) setNeedsFullRedraw(); // so that we paint over any residual text
    setNeedsContentsRedraw();
}

void IMUWidget::setShowsAccel(bool shows) {
    if(showsAccel_ && !shows) setNeedsFullRedraw();   // its lines are only erased while it shows them
    showsAccel_ = shows;
    setNeedsContentsRedraw();
}
