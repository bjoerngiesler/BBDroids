#if !defined(WIDGET_H)
#define WIDGET_H

#include "UI/Display.h"

class Widget {
public:
    Widget();
    virtual ~Widget();

    virtual Result draw();

    virtual void setPosition(int x, int y);
    virtual void setSize(uint8_t w, uint8_t h);
    virtual void centerOnDisplay();
    virtual void centerOnMain();

    virtual uint8_t width() { return width_; }
    virtual uint8_t height() { return height_; }
    virtual int x() { return x_; }
    virtual int y() { return y_; }

    // Whether or not the widget should fill its background. False by default for most non-graphing widgets.
    virtual void setFillsBackground(bool fills = true) { fillsBg_ = fills; needsFullRedraw_ = true; }
    virtual void setDrawsFrame(bool draws = true) { drawsFrame_ = draws; needsFullRedraw_ = true;}

    virtual void setNeedsFullRedraw(bool needs = true);
    virtual void setNeedsContentsRedraw(bool needs = true);

    virtual void setBackgroundColor(uint8_t background);
    uint8_t backgroundColor() { return bgCol_; }
    virtual void setForegroundColor(uint8_t foreground);
    uint8_t foregroundColor() { return fgCol_; }
    virtual void setCursorColor(uint8_t cursor);
    uint8_t cursorColor() { return cursorCol_; }
    virtual void setMarkingColor(uint8_t marking);
    uint8_t markingColor() { return markingCol_; }
    virtual void setFrameColor(uint8_t frame);
    uint8_t frameColor() { return frameCol_; }
    virtual void setHighlightColor(uint8_t highlight);
    uint8_t highlightColor() { return hlCol_; }

    virtual void takeInputFocus();

    virtual void setAction(std::function<void(Widget*)> cb);
    virtual std::function<void(Widget*)> action();
    virtual void triggerAction();

    enum CursorHint {
        CURSOR_NONE  = 0,
        CURSOR_LEFT  = 0x01,
        CURSOR_RIGHT = 0x02
    };

    virtual void setName(const String& name);
    virtual const String& name() { return name_; }

    virtual CursorHint cursorHint() { return CURSOR_NONE; }

    //! Highlighted widgets draw their fg in hlCol_ instead of fgCol_
    virtual void setHighlighted(bool yesno=true); 
    virtual bool isHighlighted() { return highlighted_; }

    //! Selected = under the cursor, e.g. in a menu. Independent of highlighted. Labels scroll overlong text while selected.
    virtual void setSelected(bool yesno=true) { selected_ = yesno; }
    virtual bool isSelected() { return selected_; }

    //! Height the widget would like in a list (e.g. a menu row). Labels with an icon may want more than one line.
    virtual uint8_t preferredHeight() { return height_; }

    //! Draw a 1px grey shadow to the bottom right, outside the widget's frame. Widgets that support it draw it
    //! on full redraw; the parent must clear that area too.
    virtual void setDrawsShadow(bool yesno=true) { drawsShadow_ = yesno; setNeedsFullRedraw(); }

    void setTag(int tag) { tag_ = tag; }
    int tag() { return tag_; }

protected:
    bool needsFullRedraw_, needsContentsRedraw_;
    int x_, y_;
    uint8_t width_, height_;
    uint8_t bgCol_, fgCol_, frameCol_, cursorCol_, markingCol_, hlCol_;
    bool fillsBg_, drawsFrame_;
    String name_;
    std::function<void(Widget*)> action_;
    bool highlighted_;
    bool selected_ = false;
    bool drawsShadow_ = false;
    static const uint8_t SHADOW_COLOR;
    //! Shadow for a frame with inclusive corners (x1,y1)-(x2,y2): one line below, one to the right, offset by 1.
    void drawShadowRect(int x1, int y1, int x2, int y2);
    //! Shadow for a circle: the same circle offset by (1,1). Draw before the circle's fill.
    void drawShadowCircle(int x, int y, int r);
    int tag_;
};

#endif // RWIDGET_H