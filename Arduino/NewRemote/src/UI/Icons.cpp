#include "UI/Icons.h"
#include "UI/Display.h"

const Icon Icons::MIX = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    // two input blocks
    Display::display.rect(x, y, x+5, y+4, fg, false);
    Display::display.rect(x+10, y, x+15, y+4, fg, false);
    // routing into the mix operation
    Display::display.line(x+2, y+5, x+2, y+8, fg);
    Display::display.line(x+13, y+5, x+13, y+8, fg);
    Display::display.line(x+2, y+8, x+13, y+8, fg);
    Display::display.line(x+7, y+8, x+7, y+9, fg);
    // mix operation and output
    Display::display.circle(x+7, y+12, 2, fg, false);
    Display::display.line(x+7, y+15, x+7, y+17, fg);
}};

const Icon Icons::REMOTE_CONFIG = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    // three slider tracks, knobs at different positions
    Display::display.line(x, y+2, x+15, y+2, fg);
    Display::display.line(x, y+8, x+15, y+8, fg);
    Display::display.line(x, y+14, x+15, y+14, fg);
    Display::display.rect(x+3, y, x+6, y+4, fg, true);
    Display::display.rect(x+10, y+6, x+13, y+10, fg, true);
    Display::display.rect(x+6, y+12, x+9, y+16, fg, true);
}};

const Icon Icons::NETWORK = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    // links first, then the nodes on top
    Display::display.line(x+8, y+3, x+3, y+14, fg);
    Display::display.line(x+8, y+3, x+12, y+14, fg);
    Display::display.line(x+3, y+14, x+12, y+14, fg);
    Display::display.circle(x+8, y+3, 3, fg, true);
    Display::display.circle(x+3, y+14, 3, fg, true);
    Display::display.circle(x+12, y+14, 3, fg, true);
}};

const Icon Icons::PROTOCOLS = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    // three stacked layers, top one filled
    Display::display.rect(x, y, x+15, y+4, fg, true);
    Display::display.rect(x, y+6, x+15, y+10, fg, false);
    Display::display.rect(x, y+12, x+15, y+16, fg, false);
}};

const Icon Icons::VARIABLES = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    Display::display.rect(x, y, x+15, y+17, fg, false);
    Display::display.text(x+2, y+4, fg, "x=");
}};

// Lower 11 rows (y+7..y+17): the mode glyph.
static void drawPushButton(int x, int y, uint8_t fg) {
    Display::display.rect(x+4, y+9, x+11, y+12, fg, true);      // cap
    Display::display.rect(x+1, y+13, x+14, y+17, fg, false);    // housing
}

static void drawSwitch(int x, int y, uint8_t fg) {
    Display::display.rect(x, y+10, x+15, y+16, fg, false);      // track
    Display::display.circle(x+12, y+13, 2, fg, true);           // knob, on
}

// Upper 7 rows (y..y+6): double-headed arrow -- moving.
static void drawTranslation(int x, int y, uint8_t fg) {
    Display::display.line(x+1, y+3, x+14, y+3, fg);
    Display::display.line(x+1, y+3, x+4, y+0, fg);
    Display::display.line(x+1, y+3, x+4, y+6, fg);
    Display::display.line(x+14, y+3, x+11, y+0, fg);
    Display::display.line(x+14, y+3, x+11, y+6, fg);
}

// Upper 7 rows (y..y+6): clockwise rotation arrow.
static void drawRotation(int x, int y, uint8_t fg) {
    Display::display.circle(x+7, y+3, 3, fg, false);
    Display::display.line(x+10, y+3, x+8, y+1, fg);             // arrowhead on the right side, pointing down
    Display::display.line(x+10, y+3, x+12, y+1, fg);
}

const Icon Icons::BTN_IMMEDIATE = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawPushButton(x, y, fg); }};
const Icon Icons::BTN_TOGGLE = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawSwitch(x, y, fg); }};
const Icon Icons::BTN_IMMEDIATE_ROT = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawRotation(x, y, fg); drawPushButton(x, y, fg); }};
const Icon Icons::BTN_TOGGLE_ROT = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawRotation(x, y, fg); drawSwitch(x, y, fg); }};
const Icon Icons::BTN_IMMEDIATE_POS = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawTranslation(x, y, fg); drawPushButton(x, y, fg); }};
const Icon Icons::BTN_TOGGLE_POS = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) { drawTranslation(x, y, fg); drawSwitch(x, y, fg); }};

const Icon* Icons::buttonIcon(bool toggle, bool incrementalRot, bool incrementalPos) {
    if(toggle) return incrementalRot ? &BTN_TOGGLE_ROT : (incrementalPos ? &BTN_TOGGLE_POS : &BTN_TOGGLE);
    return incrementalRot ? &BTN_IMMEDIATE_ROT : (incrementalPos ? &BTN_IMMEDIATE_POS : &BTN_IMMEDIATE);
}

const Icon Icons::BACK = { 16, 18, [](int x, int y, uint8_t fg, uint8_t bg) {
    // 2px thick shaft and arrowhead, tip at the left, vertically centered
    Display::display.line(x+2, y+8, x+15, y+8, fg);
    Display::display.line(x+2, y+9, x+15, y+9, fg);
    Display::display.line(x+2, y+8, x+8, y+2, fg);
    Display::display.line(x+3, y+8, x+9, y+2, fg);
    Display::display.line(x+2, y+9, x+8, y+15, fg);
    Display::display.line(x+3, y+9, x+9, y+15, fg);
}};
