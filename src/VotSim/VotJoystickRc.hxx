// VotJoystickRc.hxx -- USB HID joystick -> CRSF RC -> iNav SITL serial RX (TCP).
//
// Reads a Linux joystick (/dev/input/jsN), maps its axes/buttons to 16 RC
// channels, packs them into CRSF RC_CHANNELS_PACKED frames and streams them over
// a TCP connection to an iNav SITL serial RX port (default 127.0.0.1:5761 =
// SITL UART2).  This replaces FlightGear's own joystick handling for flying the
// aircraft -- when enabled, disable FG joysticks with
//   --prop:/sim/input/no-joystick-input=true
// so FG does not also drive /controls.
//
// Enabled by /sim/vot/rc/enabled (bool, default false).
//
// Threading: a joystick thread reads raw axes/buttons; a CRSF sender thread
// owns the TCP socket and emits frames at a fixed rate.  update() runs on the FG
// main thread and is the only place the property tree is touched: it reads the
// channel configuration, converts raw joystick state into channel microseconds
// (including toggle/cycle edge handling), publishes them and hands them to the
// sender thread.
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_VOTJOYSTICKRC_HXX
#define VOTSIM_VOTJOYSTICKRC_HXX

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include <simgear/props/props.hxx>
#include <simgear/structure/subsystem_mgr.hxx>

namespace votsim {

class VotJoystickRc : public SGSubsystem
{
public:
    VotJoystickRc();
    ~VotJoystickRc() override;

    void init() override;
    void shutdown() override;
    void update(double dt) override;

    static const char* staticSubsystemClassId() { return "vot-joystick-rc"; }

    static const int kNumChannels = 16;
    static const int kMaxAxes = 64;
    static const int kMaxButtons = 128;

    // Channel source kind (public so free helpers in the .cxx can name it).
    enum class SourceType { Fixed, Axis, Button, Button3, Cycle };

private:
    struct ChannelConfig {
        SourceType type = SourceType::Fixed;
        int index = 0;        ///< axis or primary button index
        int index2 = -1;      ///< secondary button index (Button3)
        bool invert = false;
        bool toggle = false;  ///< Button: toggle instead of momentary
        int minUs = 1000;
        int maxUs = 2000;
        int centerUs = 1500;
        double expo = 0.0;     ///< 0..1
        double deadband = 0.0; ///< 0..1 fraction of axis range
        int fixedUs = 1500;    ///< Fixed output / Cycle low..high uses min/center/max
        int cyclePositions = 3;
    };

    void loadConfig();
    void joystickThread();
    void senderThread();
    bool openJoystick();
    void closeJoystick();

    int  computeChannelUs(int ch, const std::array<int, kMaxAxes>& axes,
                          const std::array<uint8_t, kMaxButtons>& buttons);
    double mapAxis(const ChannelConfig& c, int raw) const;

    bool ensureTcpConnected();
    void closeTcp();

    bool _active = false;

    // configuration
    std::string _device = "/dev/input/js0";
    std::string _host = "127.0.0.1";
    int _port = 5761;
    int _rateHz = 100;
    bool _failsafeWhenNoJoystick = true;
    bool _sendCrsf = true;

    std::array<ChannelConfig, kNumChannels> _channels;

    // runtime state for toggle / cycle (main thread only)
    std::array<bool, kNumChannels> _toggleState{};
    std::array<int, kNumChannels> _cycleState{};
    std::array<bool, kNumChannels> _prevPressed{};

    // raw joystick state (joystick thread writes, main thread reads)
    std::mutex _jsMutex;
    std::array<int, kMaxAxes> _axes{};
    std::array<uint8_t, kMaxButtons> _buttons{};
    bool _jsPresent = false;
    int _jsFd = -1;
    int _numAxes = 0;
    int _numButtons = 0;

    // channel output in microseconds (main thread writes, sender thread reads)
    std::mutex _chMutex;
    std::array<uint16_t, kNumChannels> _chUs;
    bool _haveJoystick = false;

    std::thread _jsThread;
    std::thread _sendThread;
    std::atomic<bool> _running{false};

    int _tcpFd = -1;
    std::atomic<bool> _tcpConnected{false};
    double _lastConnectAttempt = 0.0;

    // published property nodes
    SGPropertyNode_ptr _root;
    SGPropertyNode_ptr _chNodes[kNumChannels];
    SGPropertyNode_ptr _ovrNodes[kNumChannels];
    SGPropertyNode_ptr _connectedNode;
    SGPropertyNode_ptr _jsPresentNode;
};

} // namespace votsim

#endif // VOTSIM_VOTJOYSTICKRC_HXX
