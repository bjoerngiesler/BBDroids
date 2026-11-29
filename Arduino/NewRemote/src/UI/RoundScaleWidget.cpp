#include "UI/RoundScaleWidget.h"

RoundScaleWidget::RoundScaleWidget() {
    angle_ = oldAngle_ = 0;
    start_ = 0;
    end_ = 360;
    min_ = 0; max_ = infinityf();
    infinite_ = true;
}

void RoundScaleWidget::geometry(float angle, int& cx, int& cy, int& ex, int& ey) {
    int radius = (width_ > height_) ? height_ / 2 : width_ / 2;
    cx = width_ / 2 + x_;
    cy = height_ / 2 + y_;
    // make sure we don't destroy the outline
    if(radius > 5) radius -= 1;
    if(radius > 3) radius -= 1;
    ex = cx + radius*cos(angle);
    ey = cy + radius*sin(angle);
}

Result RoundScaleWidget::draw() {
    int x, y, radius;
    if(width_ > height_) {
        radius = height_ / 2;
    } else {
        radius = width_ / 2;
    }
    x = width_ / 2 + x_;
    y = height_ / 2 + y_;

    if(needsFullRedraw_) {
        if(drawsShadow_) drawShadowCircle(x, y, radius);
        Display::display.circle(x, y, radius, bgCol_, true);
        Display::display.circle(x, y, radius, frameCol_, false);
        needsFullRedraw_ = false;
        needsContentsRedraw_ = true;
        drawnEX_ = drawnEY_ = -1;    // background is clean
    }

    if(!needsContentsRedraw_) return RES_OK;

    int cx, cy, ex, ey;
    if(drawnEX_ >= 0) Display::display.line(x, y, drawnEX_, drawnEY_, bgCol_);
    if(!infinite_) {
        geometry(start_, cx, cy, ex, ey);
        Display::display.line(cx, cy, ex, ey, markingCol_);
        geometry(end_, cx, cy, ex, ey);
        Display::display.line(cx, cy, ex, ey, markingCol_);
    }
    geometry(angle_, cx, cy, ex, ey);
    Display::display.line(cx, cy, ex, ey, cursorCol_);
    drawnEX_ = ex; drawnEY_ = ey;
    oldAngle_ = angle_;
    needsContentsRedraw_ = false;

    return RES_OK;
}

void RoundScaleWidget::setAngle(float angle, bool radians) {
    if(radians) angle_ = angle;
    else angle_ = DEG_TO_RAD*angle;
    int cx, cy, ex, ey;
    geometry(angle_, cx, cy, ex, ey);
    if(ex != drawnEX_ || ey != drawnEY_) setNeedsContentsRedraw();
}

void RoundScaleWidget::setStartEndAngle(float start, float end) {
    start_ = DEG_TO_RAD*start; end_ = DEG_TO_RAD*end; 
    infinite_ = false;
    setNeedsContentsRedraw();
}

void RoundScaleWidget::setValue(float value) {
    value = constrain(value, min_, max_);
    float angle = start_ + (value-min_)/(max_-min_) * (end_-start_);
    setAngle(angle, true);
}

void RoundScaleWidget::setMinMaxValue(float min, float max) {
    min_ = min; max_ = max;
}

    
void RoundScaleWidget::setInfinite() {
    infinite_ = true;
    setNeedsContentsRedraw();
}

