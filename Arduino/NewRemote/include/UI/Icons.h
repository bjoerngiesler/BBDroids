#if !defined(ICONS_H)
#define ICONS_H

#include "UI/Label.h"

//! Icons for Labels and menu entries. All drawn with display primitives, see `Icon`.
namespace Icons {
    //! Stylized mix block diagram (two inputs routed into a mix operation, one output). 16x18, double text height.
    extern const Icon MIX;
    //! Three sliders with knobs: settings. 16x18.
    extern const Icon REMOTE_CONFIG;
    //! Three nodes connected in a triangle. 16x18.
    extern const Icon NETWORK;
    //! Stack of three layers: protocol stack. 16x18.
    extern const Icon PROTOCOLS;
    //! "x=" in a box: variables. 16x18.
    extern const Icon VARIABLES;
    //! Bold arrow pointing left: the "Back" entry of every menu. 16x18.
    extern const Icon BACK;

    //! Button modes, 16x18. Lower part: push button (immediate) or switch (toggle). The _ROT variants add a
    //! rotation arrow at the top, for the button that does incremental rotation.
    extern const Icon BTN_IMMEDIATE, BTN_TOGGLE, BTN_IMMEDIATE_ROT, BTN_TOGGLE_ROT, BTN_IMMEDIATE_POS, BTN_TOGGLE_POS;
    const Icon* buttonIcon(bool toggle, bool incrementalRot, bool incrementalPos = false);
};

#endif // ICONS_H
