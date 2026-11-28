#if !defined(THEME_H)
#define THEME_H

#include "UI/Display.h"

//! Color scheme of the main screen: an accent color (frames, lines) and a dim variant (grid lines).
//! Meant to follow the receiving droid (green for D-O, orange for BB-8, blue for R2, ...) once stationDetail
//! defines the droid type; until then everything uses NEUTRAL.
struct Theme {
    uint8_t accent, dim;

    static constexpr uint8_t RED_ACTIVE = Display::RED;     // pressed / latched / active, all themes

    static const Theme NEUTRAL, DO, BB8, R2;
    static const Theme& current() { return *current_; }
    static void setCurrent(const Theme& t) { current_ = &t; }

private:
    static const Theme* current_;
};

#endif // THEME_H
