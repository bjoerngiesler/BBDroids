#include "UI/Menu.h"
#include "UI/UI.h"
#include "UI/Icons.h"

Menu::Menu() {
  cursor_ = 0;
  top_ = 0;
  x_ = Display::MAIN_X;
  y_ = Display::MAIN_Y;
  width_ = Display::MAIN_WIDTH;
  height_ = Display::MAIN_HEIGHT;
  setFillsBackground();

  backEntry_ = make_shared<Button>();
  backEntry_->setTitle("Back");
  backEntry_->setName("Back");
  backEntry_->setIcon(&Icons::BACK);
  backEntry_->setAction([this](Widget* w){this->back(w);});
  backEntry_->setBackgroundColor(fgCol_);
  backEntry_->setForegroundColor(bgCol_);
  backEntry_->setPosition(0, (widgets_.size()-top_)*Display::CHAR_HEIGHT + y_);
  backEntry_->setClipsText();

  scrollBar_ = make_shared<PercentageBar>();
  scrollBar_->setName("ScrollBar");
  scrollBar_->setPosition(x_ + width_ - SCROLLBAR_WIDTH, y_);
  scrollBar_->setSize(SCROLLBAR_WIDTH, height_);
  scrollBar_->setOrientation(PercentageBar::VERTICAL);
  scrollBar_->setBackgroundColor(bgCol_);
  scrollBar_->setForegroundColor(Display::LIGHTGREY);
}

std::shared_ptr<Button> Menu::addEntry(const String& title, std::function<void(Widget*)> cb, bool backAfterCB, const Icon* icon) {
  shared_ptr<Button> entry = make_shared<Button>();
  entry->setIcon(icon);   // before adding, so the row gets the icon's height
  entry->setName(title);
  entry->setTitle(title);
  if(backAfterCB) {
    entry->setAction([this,cb](Widget*w){cb(w); this->back();});
  } else {
    entry->setAction(cb);
  }
  addEntry(entry);
  return entry;
}

std::shared_ptr<Menu> Menu::addSubmenu(const String& title, std::function<void(Menu*)> enterCB, std::function<void(Menu*)> leaveCB, const Icon* icon) {
  shared_ptr<Menu> menu = make_shared<Menu>();
  menu->setName(title);
  menu->setParent(this);
  menu->setEnterCallback(enterCB);
  menu->setLeaveCallback(leaveCB);
  shared_ptr<MenuButton> entry = make_shared<MenuButton>();
  entry->setTitle(title);
  entry->setName(title + "MB");
  entry->setMenu(menu);
  entry->setIcon(icon);
  addEntry(entry);
  return menu;
}

void Menu::addEntry(const shared_ptr<Button>& entry) {
  entry->setFillsBackground();

  if(widgets_.size() == 0) { // this is the one under the cursor
    uint16_t col = entry->backgroundColor();
    entry->setBackgroundColor(entry->foregroundColor());
    entry->setForegroundColor(col);
    backEntry_->setBackgroundColor(bgCol_);
    backEntry_->setForegroundColor(fgCol_);
    backEntry_->setSelected(false);
    entry->setSelected(true);
    cursor_ = 0;
  }

  entry->setJustification(Label::LEFT_JUSTIFIED, Label::VER_CENTERED);
  entry->setClipsText();

  addWidget(entry);
  moveWidgets();
}

Widget* Menu::entry(unsigned int i) {
  if(i < widgets_.size()) return widgets_[i].get();
  return backEntry_.get();
}

int Menu::totalHeight() {
  int h = 0;
  for(unsigned int i=0; i<numEntries(); i++) h += entry(i)->preferredHeight();
  return h;
}

Result Menu::draw() {
  if(needsFullRedraw_) {
    scrollBar_->setNeedsFullRedraw();
    backEntry_->setNeedsFullRedraw();
    for(auto& w: widgets_) {
      w->setNeedsFullRedraw();
    }
    Display::display.rect(x_, y_, x_+width_, y_+height_, bgCol_, true);
    needsFullRedraw_ = false;
  }
  // Entries have different heights; draw those that fit completely, starting at top_.
  int bottom = y_ + height_;
  for(unsigned int i=top_; i<numEntries(); i++) {
    Widget* e = entry(i);
    if(e->y() + e->height() > bottom) break;
    e->draw();
  }

  if(totalHeight() > height_) {
    scrollBar_->draw();
  }

  return RES_OK;
}

void Menu::enter() {
  if(enterCB_) enterCB_(this);
  
  moveWidgets();
  UI::ui.setMainWidget(this);
  UI::ui.setTopTitle(name_);
  for(auto w: widgets_) w->setNeedsFullRedraw();
  backEntry_->setNeedsFullRedraw();
  takeInputFocus();
}

void Menu::back(Widget* w) {
  if(backCB_) { backCB_(); return; }
  if(parent_ != nullptr) parent_->enter();
  else UI::ui.showMain();
}

void Menu::clear() {
  for(auto w: widgets_) {
    removeWidget(w);
  }
  MultiWidget::clearWidgets();
  cursor_ = top_ = 0;
}

void Menu::setCursor(int cursor) {
  if(cursor < 0) cursor = widgets_.size();
  if(cursor > widgets_.size()) cursor = 0;  

  if(cursor == cursor_ || cursor < 0 || cursor > widgets_.size()) return;

  if(cursor_ < widgets_.size()) {
    uint16_t col = widgets_[cursor_]->backgroundColor();
    widgets_[cursor_]->setBackgroundColor(widgets_[cursor_]->foregroundColor());
    widgets_[cursor_]->setForegroundColor(col);
  } else if(cursor_ == widgets_.size()) {
    uint16_t col = backEntry_->backgroundColor();
    backEntry_->setBackgroundColor(backEntry_->foregroundColor());
    backEntry_->setForegroundColor(col);
  }
  entry(cursor_)->setSelected(false);

  // Scroll so the new cursor entry is completely visible.
  int oldTop = top_;
  if(cursor < top_) {
    top_ = cursor;
  } else {
    while(top_ < cursor) {
      int h = 0;
      for(int i=top_; i<=cursor; i++) h += entry(i)->preferredHeight();
      if(h <= height_) break;
      top_++;
    }
  }
  if(top_ != oldTop) {
    moveWidgets();
    setNeedsFullRedraw();
  }
  cursor_ = cursor;
  entry(cursor_)->setSelected(true);

  if(cursor_ < widgets_.size()) {
    uint16_t col = widgets_[cursor_]->backgroundColor();
    widgets_[cursor_]->setBackgroundColor(widgets_[cursor_]->foregroundColor());
    widgets_[cursor_]->setForegroundColor(col);
  } else if(cursor_ == widgets_.size()) {
    uint16_t col = backEntry_->backgroundColor();
    backEntry_->setBackgroundColor(backEntry_->foregroundColor());
    backEntry_->setForegroundColor(col);
  }
}

void Menu::encTurn(float enc) {
  currentEnc_ += enc;
  while(currentEnc_ > 50.0) {
    down();
    currentEnc_ -= 50.0;
  }
  while(currentEnc_ < -50.0) {
    up();
    currentEnc_ += 50.0;
  }
}

void Menu::select() {
  if(cursor_ < widgets_.size()) widgets_[cursor_]->triggerAction();
  else if(cursor_ == widgets_.size()) backEntry_->triggerAction();
}

void Menu::takeInputFocus() {
  // We become visible (entered, back from a submenu or dialog): restart the selected entry's scroll animation,
  // so it waits the initial delay again instead of continuing where it was when we were hidden.
  if(cursor_ >= 0 && (unsigned)cursor_ < numEntries()) {
    entry(cursor_)->setSelected(false);
    entry(cursor_)->setSelected(true);
  }

  Input::inst.clearCallbacks();
  Input::inst.setLeftShortPressCallback([this]{this->up();});
  Input::inst.setRightShortPressCallback([this]{this->down();});
  Input::inst.setLeftLongPressCallback([this]{this->back();});
  Input::inst.setRightLongPressCallback([this]{this->select();});
  Input::inst.setConfirmShortPressCallback([this]{this->select();});
  Input::inst.setEncTurnCallback([this](float enc) {this->encTurn(enc);});
}

void Menu::setPosition(int x, int y) {
  Widget::setPosition(x, y);
  moveWidgets();
}


void Menu::setSize(uint8_t w, uint8_t h) {
  Widget::setSize(w, h);
  moveWidgets();
}

void Menu::resetCursor() { 
  setCursor(0);
}

void Menu::moveWidgets() {
  // Entries above top_ are placed above the menu (and not drawn).
  int y = y_;
  for(int i=0; i<top_; i++) y -= entry(i)->preferredHeight();

  int total = totalHeight();
  scrollBar_->setPosition(x_ + width_ - SCROLLBAR_WIDTH, y_);
  scrollBar_->setSize(SCROLLBAR_WIDTH, height_);
  scrollBar_->setPercentage(total > 0 ? float(height_) / total : 1.0f);
  scrollBar_->setStart(total > 0 ? float(y_ - y) / total : 0.0f);

  int w = width_;
  if(total > height_) {
    w = w - SCROLLBAR_WIDTH-2;
  }
  for(unsigned int i=0; i<numEntries(); i++) {
    Widget* e = entry(i);
    e->setSize(w, e->preferredHeight());
    e->setPosition(x_, y);
    y += e->height();
  }
}

