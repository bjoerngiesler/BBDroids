#include "UI/Label.h"

std::vector<String> Label::splitLines(const String& str, unsigned int maxwidth) {
    std::vector<String> retval;
    unsigned int first=0, current=0, lastwsp=0;
    if(str.length() == 0) return retval;

    while(current < str.length()) {
        // found a newline? Push line, increase and continue
        if(str[current] == '\n') {
            retval.push_back(str.substring(first, current));
            first = current+1;
        } 
        
        // found a space? mark its location, increase and continue
        else if(str[current] == ' ') {
            lastwsp = current;
        }

        // string too long? Split at the location of last whitespace, or 
        else if(current-first >= maxwidth) {
            if(lastwsp > first) {
                retval.push_back(str.substring(first, lastwsp));
                first = lastwsp + 1;
                lastwsp = first;
            } else {
                retval.push_back(str.substring(first, current));
                first = current;
            }
        }

        current++;
    }

    if((current-first)>0) {
        retval.push_back(str.substring(first, current));
    }

    return retval;
}

Label::Label() {
    title_ = "(null)";
    hor_ = HOR_CENTERED;
    ver_ = VER_CENTERED;
    autoscroll_ = true;
    linebreak_ = false;
    leftwait_ = 1.0; pixelwait_ = 0.3; rightwait_ = 1.0;
    fillsBg_ = true;
    frameType_ = FRAME_NONE;
    xdelta_ = 0;
    autosize_ = false;
    linebreak_ = false;
}

Result Label::draw() {
    if(needsFullRedraw_ || needsContentsRedraw_) {
        if(fillsBg_) {
            Display::display.rect(x_, y_, x_+width_, y_+height_, bgCol_, true);
        }
        if(frameType_ == FRAME_ALL) {
            Display::display.rect(x_, y_, x_+width_, y_+height_, frameCol_, false);
        } else {
            if(frameType_ & FRAME_BOTTOM) Display::display.hline(x_, y_+height_, width_, frameCol_);
            if(frameType_ & FRAME_TOP) Display::display.hline(x_, y_, width_, frameCol_);
            if(frameType_ & FRAME_LEFT) Display::display.vline(x_, y_, height_, frameCol_);
            if(frameType_ & FRAME_RIGHT) Display::display.vline(x_+width_, y_, height_, frameCol_);
        }
        if(icon_ != nullptr) {
            int iy = y_ + (height_ - icon_->height + 1)/2;
            icon_->draw(x_ + 1, iy, highlighted_ ? hlCol_ : fgCol_, bgCol_);
        }
        needsFullRedraw_ = false;
        needsContentsRedraw_ = true;
    }

    if(scrolls()) stepScroll();

    if(!needsContentsRedraw_) return RES_OK;

    int x=0, y=0;
    int iconW = textOffsetX();
    int availWidth = width_ - iconW;
    if(frameType_ & FRAME_LEFT) availWidth-=1;
    if(frameType_ & FRAME_RIGHT) availWidth-=1;

    // Scrolling text overwrites itself, so clear the text area (never the icon) first.
    bool scrolling = scrolls();
    if(scrolling) {
        Display::display.rect(x_ + iconW + 1, y_ + 1, x_ + width_ - 1, y_ + height_ - 1, bgCol_, true);
    }

    switch(ver_) {
    case TOP_JUSTIFIED:
        if(frameType_&FRAME_TOP) y++;
        break;
    case VER_CENTERED:
        y = rint(float(height_ - lines_.size()*Display::CHAR_HEIGHT)/2.0f);
        break;
    case BOTTOM_JUSTIFIED:
    default:
        y = height_ - lines_.size()*Display::CHAR_HEIGHT;
        if(frameType_&FRAME_BOTTOM) y--;
        break;
    }

    for(unsigned int i=0; i<lines_.size(); i++) {
        if(lines_[i].length() == 0) { 
            y += Display::CHAR_HEIGHT;
            continue;
        }
        if(y + Display::CHAR_HEIGHT > height_) continue;

        String line = (scrolling || (clipsText_ && lines_[i].length() > visibleChars())) ? visibleText(lines_[i]) : lines_[i];
        unsigned int pixelwidth = line.length() * Display::CHAR_WIDTH;
        switch(hor_) {
        case LEFT_JUSTIFIED:
            if(frameType_&FRAME_LEFT) x++;
            break;
        case HOR_CENTERED:
            x = rint(float(availWidth-pixelwidth)/2.0f);
            break;
        case RIGHT_JUSTIFIED:
        default:
            x = width_-pixelwidth;
            if(frameType_&FRAME_RIGHT) x--;
            break;
        }

        if(x < 0) x = 0;
        Display::display.text(x_+iconW+x+1, y_+y+1, highlighted_ ? hlCol_ : fgCol_, line);
        y += Display::CHAR_HEIGHT;
    }

    needsContentsRedraw_ = false;

    return RES_OK;
}

void Label::setTitle(const String& title) {
    if(title_ == title) return;
    
    title_ = title;

    if(linebreak_) {
        if(autosize_) lines_ = Label::splitLines(title, (Display::DISPLAY_WIDTH-4)/Display::CHAR_WIDTH);
        else lines_ = Label::splitLines(title, width_/Display::CHAR_WIDTH);
    } else {
        lines_.clear();
        lines_.push_back(title_);
    }

    if(autosize_) {
        unsigned int maxLineLen = 0;
        for(auto& str: lines_) {
            if(str.length() > maxLineLen) maxLineLen = str.length();
        }

        unsigned int width = maxLineLen*Display::CHAR_WIDTH+4;
        if(width > Display::DISPLAY_WIDTH) width = Display::DISPLAY_WIDTH;
        unsigned int height = lines_.size()*Display::CHAR_HEIGHT+4;
        if(height > Display::DISPLAY_HEIGHT) height = Display::DISPLAY_HEIGHT;
        setSize(width, height);
    }

    needsFullRedraw_ = true;
}

void Label::setJustification(Label::HorizontalJustification hor, Label::VerticalJustification ver) {
    hor_ = hor; ver_ = ver;
    needsContentsRedraw_ = true;
}

void Label::setAutoscroll(bool autoscroll) {
    autoscroll_ = autoscroll;
    needsContentsRedraw_ = true;
}

void Label::setAutoscrollTiming(float leftwait, float charwait, float rightwait) {
    leftwait_ = leftwait; 
    pixelwait_ = charwait; 
    rightwait_ = rightwait;
}

void Label::setScrollMode(ScrollMode mode) {
    scrollMode_ = mode;
    scrollOffset_ = 0;
    scrollDir_ = 1;
    setNeedsFullRedraw();
}

void Label::setIcon(const Icon* icon) {
    icon_ = icon;
    setNeedsFullRedraw();
}

void Label::setSelected(bool yesno) {
    if(selected_ == yesno) return;
    selected_ = yesno;
    // Restart from the beginning, after the initial wait.
    scrollOffset_ = 0;
    scrollDir_ = 1;
    nextScrollMillis_ = millis() + (unsigned long)(initialwait_ * 1000);
    setNeedsFullRedraw();
}

uint8_t Label::preferredHeight() {
    int h = lines_.size() * Display::CHAR_HEIGHT;
    if(h < Display::CHAR_HEIGHT) h = Display::CHAR_HEIGHT;
    if(icon_ != nullptr && icon_->height + 2 > h) h = icon_->height + 2;
    return h;
}

int Label::textOffsetX() {
    return icon_ != nullptr ? icon_->width + 3 : 0;
}

unsigned int Label::visibleChars() {
    int w = width_ - textOffsetX() - 2;
    if(w < 0) return 0;
    return w / Display::CHAR_WIDTH;
}

bool Label::scrolls() {
    return autoscroll_ && selected_ && scrollMode_ != SCROLL_NONE && lines_.size() == 1 &&
           lines_[0].length() > visibleChars();
}

// Gap between end and start of the text in the wrapping modes.
static const char* SCROLL_GAP = "   ";

void Label::stepScroll() {
    unsigned long now = millis();
    if(now < nextScrollMillis_) return;

    unsigned long wait = (unsigned long)(pixelwait_ * 1000);
    int len = lines_[0].length();

    switch(scrollMode_) {
    case SCROLL_PENDULUM: {
        int maxOffset = len - visibleChars();
        scrollOffset_ += scrollDir_;
        if(scrollOffset_ >= maxOffset) { scrollOffset_ = maxOffset; scrollDir_ = -1; wait = (unsigned long)(rightwait_ * 1000); }
        else if(scrollOffset_ <= 0) { scrollOffset_ = 0; scrollDir_ = 1; wait = (unsigned long)(leftwait_ * 1000); }
        break;
    }
    case SCROLL_LEFT:
    case SCROLL_RIGHT: {
        int period = len + strlen(SCROLL_GAP);
        scrollOffset_ += (scrollMode_ == SCROLL_LEFT) ? 1 : -1;
        scrollOffset_ = (scrollOffset_ % period + period) % period;
        if(scrollOffset_ == 0) wait = (unsigned long)(leftwait_ * 1000);
        break;
    }
    default:
        return;
    }

    nextScrollMillis_ = now + wait;
    needsContentsRedraw_ = true;
}

// The part of line that is visible at the current scroll offset (or just the start, if not scrolling).
String Label::visibleText(const String& line) {
    unsigned int n = visibleChars();
    if(!scrolls()) return line.substring(0, n);
    if(scrollMode_ == SCROLL_PENDULUM) return line.substring(scrollOffset_, scrollOffset_ + n);
    String wrapped = line + SCROLL_GAP + line;
    return wrapped.substring(scrollOffset_, scrollOffset_ + n);
}