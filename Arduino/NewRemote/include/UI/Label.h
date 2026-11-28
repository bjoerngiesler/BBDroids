#if !defined(LABEL_H)
#define LABEL_H

#include "UI/Widget.h"
#include <functional>

//! Icon shown at the left of a Label. Drawn with display primitives (lines, rects, circles), not as a bitmap:
//! the display is driven over UART, and a bitmap would cost one command per pixel.
//! draw() gets the top left corner and the colors to use; it must stay within width x height.
struct Icon {
    uint8_t width, height;
    std::function<void(int x, int y, uint8_t fg, uint8_t bg)> draw;
};

class Label: public Widget {
public:
    Label();

    //! How a single-line title that doesn't fit is animated while the label is selected.
    enum ScrollMode {
        SCROLL_NONE,       //!< Just cut off.
        SCROLL_PENDULUM,   //!< Scroll to the end, wait, scroll back to the start, wait. Default.
        SCROLL_LEFT,       //!< Text moves left and wraps around.
        SCROLL_RIGHT       //!< Text moves right and wraps around.
    };

    enum HorizontalJustification {
        LEFT_JUSTIFIED,
        HOR_CENTERED,
        RIGHT_JUSTIFIED
    };
    enum VerticalJustification {
        TOP_JUSTIFIED,
        VER_CENTERED,
        BOTTOM_JUSTIFIED
    };

    enum FrameType {
        FRAME_NONE = 0x0,
        FRAME_BOTTOM = 0x1,
        FRAME_LEFT = 0x2,
        FRAME_RIGHT = 0x4,
        FRAME_TOP = 0x8,
        FRAME_ALL = 0xf
    };

    virtual Result draw();

    virtual void setTitle(const String& title);
    virtual const String& title() { return title_; }
    void setJustification(HorizontalJustification hor, VerticalJustification ver);
    void setAutoscroll(bool autoscroll = true);
    //! Times in seconds: wait at the start, per character step, wait at the end (pendulum only).
    void setAutoscrollTiming(float leftwait, float charwait, float rightwait);
    //! Wait in seconds after the label becomes selected before scrolling starts. Default 2 s.
    void setAutoscrollInitialWait(float initialwait) { initialwait_ = initialwait; }
    void setScrollMode(ScrollMode mode);
    ScrollMode scrollMode() { return scrollMode_; }

    //! Icon at the left; it does not scroll. nullptr removes it. The icon must outlive the label (use a static).
    void setIcon(const Icon* icon);
    //! Cut single-line text that doesn't fit (instead of drawing past the right edge). Scrolling while selected
    //! works either way. Off by default, so labels without a proper width keep drawing their full text.
    void setClipsText(bool clips=true) { clipsText_ = clips; setNeedsFullRedraw(); }
    const Icon* icon() { return icon_; }

    virtual void setSelected(bool yesno=true);
    virtual uint8_t preferredHeight();
    void setLinebreak(bool lb=true) { linebreak_ = lb; }
    void setAutosize(bool as=true) { autosize_ = as; }

    virtual void setDrawsFrame(bool yesno = true) { setFrameType(FRAME_ALL); }
    virtual void setFrameType(FrameType type) { frameType_ = type; setNeedsFullRedraw(); }

    //! Split str into lines, with a maximum line width of maxwidth (in characters)
    static std::vector<String> splitLines(const String& str, unsigned int maxwidth);

protected:
    HorizontalJustification hor_;
    VerticalJustification ver_;
    String title_;
    std::vector<String> lines_;
    bool autoscroll_;
    bool linebreak_;
    bool autosize_;
    float leftwait_, pixelwait_, rightwait_;   // pixelwait_ is per character step
    float initialwait_ = 2.0;
    int8_t xdelta_;

    ScrollMode scrollMode_ = SCROLL_PENDULUM;
    const Icon* icon_ = nullptr;
    bool clipsText_ = false;
    int scrollOffset_ = 0;       // first visible character (in the wrapped string for LEFT/RIGHT)
    int scrollDir_ = 1;          // pendulum direction
    unsigned long nextScrollMillis_ = 0;

    int textOffsetX();                       // pixels reserved for the icon
    unsigned int visibleChars();
    bool scrolls();                          // true if the title needs scrolling right now
    void stepScroll();
    String visibleText(const String& line);
    FrameType frameType_;
};

#endif