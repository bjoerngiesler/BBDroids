#include "UI/RemoteVisWidget.h"

// Layout for the left remote, relative to the widget origin (top of the main area). The right remote mirrors
// it horizontally: the side buttons sit on the chassis side where the physical buttons are.
// x, y, width, height of what is actually drawn (frames inclusive).
struct Box { int x, y, w, h; };
// All buttons 19x19. Top row: Buttons 4 and 3, aligned with the joystick's left and right edges. Below: joystick
// and horizon circle on the left; the side column (Button 2, Pot 1, Pot 2, Button 1) centered on one vertical line,
// spread evenly from the joystick's top edge to the horizon circle's bottom edge, 8px apart.
static const int BTN_SIZE = 19;
static const int TOP_Y = 3;
static const int BODY_Y = TOP_Y + BTN_SIZE + 3;           // joystick and side column start here
static const int COL_X = 58, COL_STEP = BTN_SIZE + 8;
static const Box BTN_BOX[4] = {
    {COL_X, BODY_Y + 3*COL_STEP, BTN_SIZE, BTN_SIZE},   // Button 1, side, lower
    {COL_X, BODY_Y,              BTN_SIZE, BTN_SIZE},   // Button 2, side, upper
    {30,    TOP_Y,               22,       BTN_SIZE},   // Button 3, top, right-aligned with the joystick
    { 4,    TOP_Y,               22,       BTN_SIZE},   // Button 4, top, left-aligned with the joystick
};
static const Box JOY_BOX  = { 4, BODY_Y,      48, 48};
static const Box IMU_BOX  = { 4, BODY_Y + 53, 47, 47};
static const Box POT1_BOX = {COL_X, BODY_Y + 1*COL_STEP, BTN_SIZE, BTN_SIZE};
static const Box POT2_BOX = {COL_X, BODY_Y + 2*COL_STEP, BTN_SIZE, BTN_SIZE};
static const int VIS_W = 80, VIS_H = 132;

using namespace bb::rmt;

RemoteVisWidget::RemoteVisWidget() {
    for(int i=0; i<4; i++) {
        mainBtns_[i] = make_shared<ButtonVisWidget>();
        mainBtns_[i]->setNumber(i+1);
        mainBtns_[i]->setDrawsShadow();
    }

    crosshair_ = make_shared<CrosshairWidget>();
    crosshair_->setSize(JOY_BOX.w - 1, JOY_BOX.h - 1);       // CrosshairWidget's frame is inclusive of x+w
    crosshair_->setDrawsShadow();
    imu_ = make_shared<IMUWidget>();
    imu_->setSize(IMU_BOX.w - 1, IMU_BOX.h - 1);             // circle diameter = width, drawn inclusive
    imu_->setDrawsShadow();

    pot1_ = make_shared<RoundScaleWidget>();
    pot1_->setSize(POT1_BOX.w - 1, POT1_BOX.h - 1);
    pot2_ = make_shared<RoundScaleWidget>();
    pot2_->setSize(POT2_BOX.w - 1, POT2_BOX.h - 1);
    for(auto& p: {pot1_, pot2_}) {
        p->setStartEndAngle(0, 360);                         // both marks at 0: a single zero line
        p->setMarkingColor(Display::GREY);
        p->setCursorColor(Display::WHITE);
        p->setDrawsShadow();
    }

    bgCol_ = Display::BLACK;
    potSelected_ = POT1_SELECTED;
    setTheme(Theme::current());
    setRepresentsLeftRemote(false);
}

void RemoteVisWidget::setTheme(const Theme& theme) {
    theme_ = &theme;
    for(auto& b: mainBtns_) b->setAccentColor(theme.accent);
    crosshair_->setFrameColor(theme.accent);
    crosshair_->setMarkingColor(theme.dim);
    imu_->setForegroundColor(incrRotActive_ ? Theme::RED_ACTIVE : theme.accent);
    imu_->setCursorColor(theme.accent);
    (potSelected_ == POT1_SELECTED ? pot1_ : pot2_)->setFrameColor(theme.accent);
    (potSelected_ == POT1_SELECTED ? pot2_ : pot1_)->setFrameColor(Display::LIGHTGREY);
    setNeedsFullRedraw();
}

// While incremental rotation is active, the horizon circle's frame is red, like the button doing it.
void RemoteVisWidget::setIncrementalRotActive(bool active) {
    if(active == incrRotActive_) return;
    incrRotActive_ = active;
    imu_->setForegroundColor(active ? Theme::RED_ACTIVE : theme_->accent);
    imu_->setNeedsFullRedraw();
}

void RemoteVisWidget::setRepresentsLeftRemote(bool left) {
    left_ = left;

    clearWidgets();
    for(auto& b: mainBtns_) addWidget(b);
    addWidget(crosshair_);
    addWidget(imu_);
    addWidget(pot1_);
    addWidget(pot2_);

    moveWidgetsAround();
}

void RemoteVisWidget::setPosition(int x, int y) {
    Widget::setPosition(x, y);
    moveWidgetsAround();
}

void RemoteVisWidget::moveWidgetsAround() {
    auto place = [this](Widget* w, const Box& b) {
        int x = left_ ? b.x : VIS_W - b.x - b.w;
        w->setPosition(x_ + x, y_ + b.y);
    };
    for(int i=0; i<4; i++) {
        mainBtns_[i]->setSize(BTN_BOX[i].w, BTN_BOX[i].h);
        place(mainBtns_[i].get(), BTN_BOX[i]);
    }
    place(crosshair_.get(), JOY_BOX);
    place(imu_.get(), IMU_BOX);
    place(pot1_.get(), POT1_BOX);
    place(pot2_.get(), POT2_BOX);

    setNeedsFullRedraw();
}

Result RemoteVisWidget::draw() {
    if(needsFullRedraw_) {
        Display::display.rect(x_, y_, x_ + VIS_W - 1, y_ + VIS_H - 1, Display::BLACK, true);
        needsFullRedraw_ = false;
    }

    return MultiWidget::draw();
}

void RemoteVisWidget::takeInputFocus() {
    if(left_) {
        Input::inst.setEncTurnCallback([this](float enc) { this->encTurn(enc); });
        Input::inst.setLeftPressCallback([this]{ this->selectPot2();});
        Input::inst.setLeftReleaseCallback([this]{ this->selectPot1();});
    } else {
        Input::inst.setEncTurnCallback(nullptr);
    }
}

void RemoteVisWidget::encTurn(float enc) {
    if(left_) {
        if(potSelected_ == POT1_SELECTED) {
            Input::inst.pot1 += enc/360;
            if(Input::inst.pot1 > 1.0) Input::inst.pot1 = 1.0;
            if(Input::inst.pot1 < 0) Input::inst.pot1 = 0;
        } else {
            Input::inst.pot2 += enc/360;
            if(Input::inst.pot2 > 1.0) Input::inst.pot2 = 1.0;
            if(Input::inst.pot2 < 0) Input::inst.pot2 = 0;
        }
    }
}

void RemoteVisWidget::selectPot1() {
    pot1_->setFrameColor(theme_->accent);
    pot2_->setFrameColor(Display::LIGHTGREY);
    potSelected_ = POT1_SELECTED;
}

void RemoteVisWidget::selectPot2() {
    pot2_->setFrameColor(theme_->accent);
    pot1_->setFrameColor(Display::LIGHTGREY);
    potSelected_ = POT2_SELECTED;
}

Result RemoteVisWidget::visualizeFromInput() {
    crosshair_->setHorVer(Input::inst.joyH, Input::inst.joyV);
    crosshair_->setCursorColor((EPSILON(Input::inst.joyH) && EPSILON(Input::inst.joyV)) ? Display::WHITE : theme_->accent);

    imu_->setRPH(Input::inst.rotR, Input::inst.rotP, Input::inst.rotH);
    imu_->setAccel(Input::inst.aX, Input::inst.aY, Input::inst.aZ);
    pot1_->setAngle(Input::inst.pot1*360.0);
    pot2_->setAngle(Input::inst.pot2*360.0);

    Input::Button incr = Input::inst.incrementalRot();
    for(int i=0; i<4; i++) {
        // state after the button mode: latched toggles stay red
        mainBtns_[i]->setPressed(Input::inst.effectiveButtonState((Input::Button)i));
        mainBtns_[i]->setIncrementalRot(incr == (Input::Button)i);
    }
    setIncrementalRotActive(incr <= Input::BUTTON_JOY && Input::inst.effectiveButtonState(incr));

    crosshair_->setBackgroundColor(Input::inst.effectiveButtonState(Input::BUTTON_JOY) ? Theme::RED_ACTIVE : Display::BLACK);

    return RES_OK;
}

// The other remote: what it transmits. Which of its buttons does incremental rotation isn't in the packet.
Result RemoteVisWidget::visualizeFromControlPacket(const bb::rmt::MControlPacket& packet) {
    float h = packet.getAxis(0, UNIT_UNITY_CENTERED), v = packet.getAxis(1, UNIT_UNITY_CENTERED);
    crosshair_->setHorVer(h, v);
    crosshair_->setCursorColor((EPSILON(packet.getAxis(0)) && EPSILON(packet.getAxis(1))) ? Display::WHITE : theme_->accent);

    imu_->setRPH(packet.getAxis(2, UNIT_DEGREES_CENTERED),
                 packet.getAxis(3, UNIT_DEGREES_CENTERED),
                 packet.getAxis(4, UNIT_DEGREES));
    imu_->setAccel(packet.getAxis(5, UNIT_UNITY_CENTERED),
                   packet.getAxis(6, UNIT_UNITY_CENTERED),
                   packet.getAxis(7, UNIT_UNITY_CENTERED));

    pot1_->setAngle(packet.getAxis(8, UNIT_DEGREES));
    pot2_->setAngle(packet.getAxis(9, UNIT_DEGREES));

    for(int i=0; i<4; i++) mainBtns_[i]->setPressed(packet.getAxis(11+i, UNIT_UNITY) > 0);
    crosshair_->setBackgroundColor(packet.getAxis(15, UNIT_UNITY) > 0 ? Theme::RED_ACTIVE : Display::BLACK);

    return RES_OK;
}
