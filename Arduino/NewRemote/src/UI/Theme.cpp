#include "UI/Theme.h"

const Theme Theme::NEUTRAL = { Display::LIGHTBLUE2, Display::DARKBLUE };
const Theme Theme::DO      = { Display::LIGHTGREEN1, Display::DIMGREEN };
const Theme Theme::BB8     = { TWOBITRGB_TO_COLOR(3, 2, 0), Display::DIMYELLOW };
const Theme Theme::R2      = { Display::LIGHTBLUE1, Display::DIMBLUE };
const Theme* Theme::current_ = &Theme::NEUTRAL;
