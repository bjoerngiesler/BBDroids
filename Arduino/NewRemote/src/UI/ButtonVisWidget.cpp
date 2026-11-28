#include "UI/ButtonVisWidget.h"
#include "UI/Theme.h"
#include <math.h>

Result ButtonVisWidget::draw() {
    if(!needsFullRedraw_) return RES_OK;
    needsFullRedraw_ = needsContentsRedraw_ = false;

    int x2 = x_ + width_ - 1, y2 = y_ + height_ - 1;
    uint8_t fg = pressed_ ? Display::WHITE : accent_;

    if(drawsShadow_) drawShadowRect(x_, y_, x2, y2);
    Display::display.rect(x_, y_, x2, y2, pressed_ ? Theme::RED_ACTIVE : Display::BLACK, true);
    Display::display.rect(x_, y_, x2, y2, pressed_ ? Display::LIGHTRED1 : accent_, false);

    if(incrRot_) {
        // button does incremental rotation: full-size mini horizon (circle, tilted line, 90 degree marker down)
        int r = (min(width_, height_) - 5) / 2;
        int cx = x_ + width_/2, cy = y_ + height_/2;
        Display::display.circle(cx, cy, r, fg, false);
        int dxl = r - 1, dyl = max(1, r/3);
        Display::display.line(cx - dxl, cy + dyl, cx + dxl, cy - dyl, fg);
        float len = sqrtf(dxl*dxl + dyl*dyl);
        Display::display.line(cx, cy, cx + int(roundf(dyl/len*(r-1))), cy + int(roundf(dxl/len*(r-1))), fg);
    } else {
        // otherwise its number, regular font, centered
        int n = number_ < 1 ? 1 : (number_ > 4 ? 4 : number_);
        Display::display.text(x_ + (width_ - Display::CHAR_WIDTH)/2 + 1, y_ + (height_ - Display::CHAR_HEIGHT)/2 + 1,
                              pressed_ ? Display::WHITE : fg, String(n));
    }
    return RES_OK;
}
