#if !defined(UI_H)
#define UI_H

#include <LibBBRemotes.h>

#include "Menu.h"

#include "UI/DroidVisWidget.h"
#include "UI/Widget.h"
#include "UI/Menu.h"
#include "UI/MessageWidget.h"
#include "UI/GraphsWidget.h"
#include "UI/CrosshairWidget.h"
#include "UI/Label.h"
#include "UI/IMUWidget.h"
#include "UI/RemoteVisWidget.h"
#include "UI/RotaWidget.h"
#include "UI/StatusWidgets.h"
#include "UI/Theme.h"
#include "UI/Dialog.h"
#include "UI/Button.h"
#include "UI/MixCurveDialog.h"
#include "UI/MixDiagramWidget.h"
#include "UI/ConfirmDialog.h"
#include "UI/ButtonModeDialog.h"
#include "UI/ParamEditDialog.h"
#include "UI/ChannelDialog.h"

using namespace bb;
using namespace bb::rmt;
using namespace std;

class UI {
public:
    static UI ui;

    void start();

    void setMainWidget(Widget* widget);

    void populateRemoteConfigMenu(Menu* menu);
    void populateNetworkMenu(Menu* menu);
    void populateProtocolsMenu(Menu* menu);
    void populateButtonModeMenu(Menu* menu);
    void populateButtonList(Menu* menu, bool right);
    void populateVariablesMenu(Menu* menu);
    void populateNodeVariablesMenu(Menu* menu, Protocol* proto, const NodeDescription& n);
    void populateVariableGroupMenu(Menu* menu, Protocol* proto, const NodeDescription& n, uint8_t group);
    void editRemoteVariable(Menu* groupMenu, Protocol* proto, const NodeDescription& n, uint8_t group, uint8_t index);
    void populateNodeMenu(Menu* menu, const NodeDescription& n);
    void populatePairDroidMenu(Menu* menu);
    void populatePairRemoteMenu(Menu* menu);
    void populateMappingMenu(Menu* menu);
    void populateMappingMenu(Menu* menu, const NodeDescription& n);

    void showMenu(const shared_ptr<Menu>& menu);
    void showMain();

    void setNeedsMenuRebuild(bool yesno = true) { needsMenuRebuild_ = yesno; }
    void populateMenus();
    void drawGUI(int part = -1);   //!< part 0..3: a quarter of the screen, -1: all
    void drawScreensaver();

    void setTopTitle(const String& title);

    // Other callbacks
    void setIncrRotButtonCB(Input::Button button, bool left);
    void saveCurrentConfigAsCB(Dialog* dialog);

    void showMessage(const String& str, unsigned int delayms=0, uint8_t color=Display::WHITE);
    void showDialog(Widget* dialog);
    //! Flag everything on screen (bars, seqnum boxes, dialog, main widget) for a full redraw. Use after drawing
    //! something that may cover more than the main area, like a long message.
    void setNeedsFullRedrawAll();
    //! Show the mix curve dialog for inter. onOK is called with the edited curve; Cancel does nothing.
    void showMixCurveDialog(const Interpolator& inter, std::function<void(const Interpolator&)> onOK);
    //! Ask a yes/no question; cb gets the answer after the dialog has closed.
    void showChannelDialog(bb::rmt::Protocol* proto, const String& linkName);
    void showConfirmDialog(const String& question, const String& yes, const String& no, std::function<void(bool)> cb);
    void hideDialog();
    
    void editSharedParameter(const char* group, const char* name, const String& title);
    void showLEDBrightnessDialog();
    void showJoyDeadbandDialog();
    void showSendRepeatsDialog();
    void showCalibration(bb::PacketSource source);
    void hideCalibration(bb::PacketSource source);

    void setSeqnumState(bb::PacketSource source, bool active);
    void setNoComm(bb::PacketSource source, bool nocomm);

    shared_ptr<RemoteVisWidget> leftRemoteVis() { return remoteVisL_; }
    shared_ptr<RemoteVisWidget> rightRemoteVis() { return remoteVisR_; }

    void updateLeftSeqnum(uint8_t seqnum);
    void updateRightSeqnum(uint8_t seqnum);
    //! Packets received from / missed on the right remote link since the last reset of the counters.
    struct LinkStats { unsigned long received = 0, missed = 0, sinceMs = 0; };
    LinkStats rightLinkStats(bool reset);
    void visualizeFromTelemetry(Protocol* proto, const NodeAddr& addr, uint8_t seqnum, const Telemetry& telem);

    void toggleLockFaceButtons();

protected:
    UI();

    shared_ptr<Menu> main_;
    //MenuItem config_;

    shared_ptr<Button> testBtn_;
    shared_ptr<Menu> mainMenu_, configMenu_, pairMenu_, pairDroidMenu_, pairRemoteMenu_;
    shared_ptr<Menu>leftRemoteMenu_, rightRemoteMenu_, bothRemotesMenu_, droidMenu_;
    shared_ptr<Menu>lRIncrRotMenu_, rRIncrRotMenu_;
    shared_ptr<MessageWidget> message_;
    shared_ptr<Dialog> valueDialog_;
    shared_ptr<MixCurveDialog> mixCurveDialog_;
    shared_ptr<MixDiagramWidget> mixDiagram_;
    shared_ptr<ConfirmDialog> confirmDialog_;
    shared_ptr<ButtonModeDialog> buttonModeDialog_;
    shared_ptr<ParamEditDialog> paramEditDialog_;
    shared_ptr<ChannelDialog> channelDialog_;
    
    bool dialogActive_;
    Widget *dialog_;

    shared_ptr<Label> topLabel_, bottomLabel_, lockedLabel_;
    shared_ptr<ProtocolIconWidget> protocolIcon_;   // bottom bar, first slot
    shared_ptr<SignalWidget> rightSignal_, droidSignal_;
    shared_ptr<BatteryWidget> battery_;
    LinkStats rightStats_;
    shared_ptr<RotaWidget> mainVis_;
    shared_ptr<RemoteVisWidget> remoteVisL_, remoteVisR_;
    shared_ptr<DroidVisWidget> droidVis_;
    shared_ptr<Widget> titleWidget;

    Widget* mainWidget_;
    shared_ptr<Label> ledBrightnessLabel_, deadbandPercentLabel_, sendRepeatsLabel_;

    bool needsMenuRebuild_, needsScreensaverRedraw_;

    uint8_t lastRightSeqnum_, lastDroidSeqnum_;
    NodeAddr lastDroidAddr_;                        // telemetry seqnums only compare within one sender
    unsigned long missedRight_ = 0, lastMissedReportMs_ = 0;
    void reportMissed();                            // summary of missed right-remote packets, at most every 10 s
};

#endif // UI_H