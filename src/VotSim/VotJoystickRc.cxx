// VotJoystickRc.cxx -- see VotJoystickRc.hxx
//
// This file is in the Public Domain, and comes with no warranty.

#include "VotJoystickRc.hxx"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <linux/joystick.h>

#include <simgear/debug/logstream.hxx>

#include <Main/fg_props.hxx>

using namespace votsim;

namespace {

const uint8_t CRSF_ADDR = 0xC8;              // broadcast / flight-controller sync
const uint8_t CRSF_FRAMETYPE_RC_PACKED = 0x16;

inline double nowSeconds()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// CRC8 DVB-S2, polynomial 0xD5.
inline uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a)
{
    crc ^= a;
    for (int i = 0; i < 8; ++i) {
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

// 1000..2000us -> CRSF ticks 172..1811:  ticks = (us-1500)*8/5 + 992
// floor() so 988us->172, 2012us->1811, 1500us->992 (exact CRSF<->us roundtrip).
inline int usToTicks(int us)
{
    long t = (long)std::floor((us - 1500) * 8.0 / 5.0 + 992.0);
    if (t < 172) t = 172;
    if (t > 1811) t = 1811;
    return (int)t;
}

// Pack 16 x 11-bit channel values (CRSF ticks) little-endian (LSB-first) into
// 22 bytes, matching iNav's crsfPayloadRcChannelsPacked_t bitfield layout.
void packChannels(const uint16_t ticks[16], uint8_t payload[22])
{
    std::memset(payload, 0, 22);
    uint32_t bitBuf = 0;
    int bitCount = 0;
    int outIdx = 0;
    for (int i = 0; i < 16; ++i) {
        bitBuf |= (uint32_t)(ticks[i] & 0x7FF) << bitCount;
        bitCount += 11;
        while (bitCount >= 8) {
            payload[outIdx++] = (uint8_t)(bitBuf & 0xFF);
            bitBuf >>= 8;
            bitCount -= 8;
        }
    }
    // 16*11 = 176 bits = 22 bytes exactly.
}

// Build the full 26-byte CRSF RC_CHANNELS_PACKED frame.
int buildCrsfFrame(const uint16_t usValues[16], uint8_t frame[26])
{
    uint16_t ticks[16];
    for (int i = 0; i < 16; ++i) ticks[i] = (uint16_t)usToTicks(usValues[i]);

    frame[0] = CRSF_ADDR;
    frame[1] = 24;  // length = type(1) + payload(22) + crc(1)
    frame[2] = CRSF_FRAMETYPE_RC_PACKED;
    packChannels(ticks, frame + 3);

    uint8_t crc = crc8_dvb_s2(0, frame[2]);
    for (int i = 0; i < 22; ++i) crc = crc8_dvb_s2(crc, frame[3 + i]);
    frame[25] = crc;
    return 26;
}

VotJoystickRc::SourceType parseType(const std::string& s, VotJoystickRc::SourceType dflt)
{
    if (s == "axis")    return VotJoystickRc::SourceType::Axis;
    if (s == "button")  return VotJoystickRc::SourceType::Button;
    if (s == "button3") return VotJoystickRc::SourceType::Button3;
    if (s == "cycle")   return VotJoystickRc::SourceType::Cycle;
    if (s == "fixed")   return VotJoystickRc::SourceType::Fixed;
    return dflt;
}

} // namespace

// SourceType is a private member type; parseType above references it via the
// enclosing class, which is legal since it is defined after the class.

VotJoystickRc::VotJoystickRc()
{
    _chUs.fill(1500);
    _axes.fill(0);
    _buttons.fill(0);
}

VotJoystickRc::~VotJoystickRc()
{
    shutdown();
}

void VotJoystickRc::init()
{
    _root = fgGetNode("/sim/vot/rc", true);

    SGPropertyNode* enabledNode = _root->getNode("enabled", true);
    if (!enabledNode->hasValue()) enabledNode->setBoolValue(false);
    _active = enabledNode->getBoolValue();

    _connectedNode = _root->getNode("connected", true);
    _jsPresentNode = _root->getNode("joystick-present", true);
    _connectedNode->setBoolValue(false);
    _jsPresentNode->setBoolValue(false);

    for (int i = 0; i < kNumChannels; ++i) {
        _chNodes[i] = _root->getChild("ch", i + 1, true); // ch[1..16]
        _chNodes[i]->setIntValue(_channels[i].centerUs);
        // Runtime channel assignment: 0 = use the configured joystick source,
        // 900..2100 = pin the channel to that value. Settable live (telnet
        // `set /sim/vot/rc/override/ch[7] 2000`) so bench scripts can fly the
        // arm/targeting switches without moving the physical radio.
        _ovrNodes[i] = _root->getChild("override", 0, true)->getChild("ch", i + 1, true);
        if (!_ovrNodes[i]->hasValue()) _ovrNodes[i]->setIntValue(0);
    }

    if (!_active) {
        SG_LOG(SG_INPUT, SG_INFO, "VotJoystickRc: disabled (/sim/vot/rc/enabled=false)");
        return;
    }

    _device = _root->getStringValue("device", "/dev/input/js0");
    _host = _root->getStringValue("host", "127.0.0.1");
    _port = _root->getIntValue("port", 5761);
    _rateHz = _root->getIntValue("rate-hz", 100);
    if (_rateHz < 1) _rateHz = 1;
    _failsafeWhenNoJoystick = _root->getBoolValue("failsafe-when-no-joystick", true);
    // BF bench: RC rides the VotBfBridge rc_packet; the CRSF TCP sender would
    // collide with BF's MSP listener on the same port, so it can be disabled
    // while channel publishing (used by the BF bridge) stays on.
    _sendCrsf = _root->getBoolValue("send-crsf", true);

    loadConfig();

    _running = true;
    _jsThread = std::thread(&VotJoystickRc::joystickThread, this);
    _sendThread = std::thread(&VotJoystickRc::senderThread, this);

    SG_LOG(SG_INPUT, SG_INFO,
           "VotJoystickRc: enabled, device=" << _device
           << " CRSF->" << _host << ":" << _port << " @ " << _rateHz << " Hz");
}

void VotJoystickRc::shutdown()
{
    _running = false;
    if (_jsThread.joinable()) _jsThread.join();
    if (_sendThread.joinable()) _sendThread.join();
    closeJoystick();
    closeTcp();
    _active = false;
}

void VotJoystickRc::loadConfig()
{
    // Built-in defaults (AETR order). Channel index here is 0-based: slot i == ch(i+1).
    struct Def { SourceType type; int index; bool invert; bool toggle; };
    const Def defs[kNumChannels] = {
        {SourceType::Axis,    0, false, false}, // ch1 roll
        {SourceType::Axis,    1, true,  false}, // ch2 pitch (inverted: pull=high)
        {SourceType::Axis,    2, false, false}, // ch3 throttle
        {SourceType::Axis,    3, false, false}, // ch4 yaw
        {SourceType::Button,  0, false, true},  // ch5 arm (toggle)
        {SourceType::Cycle,   1, false, false}, // ch6 flight mode (cycle 1000/1500/2000)
        {SourceType::Cycle,   2, false, false}, // ch7 targeting (3-pos cycle)
        {SourceType::Cycle,   3, false, false}, // ch8 zoom (3-pos cycle)
        {SourceType::Fixed,   0, false, false}, // ch9
        {SourceType::Fixed,   0, false, false}, // ch10
        {SourceType::Fixed,   0, false, false}, // ch11
        {SourceType::Fixed,   0, false, false}, // ch12
        {SourceType::Fixed,   0, false, false}, // ch13
        {SourceType::Fixed,   0, false, false}, // ch14
        {SourceType::Fixed,   0, false, false}, // ch15 camera tilt (1500)
        {SourceType::Fixed,   0, false, false}, // ch16
    };

    const char* typeNames[] = {"fixed", "axis", "button", "button3", "cycle"};

    for (int i = 0; i < kNumChannels; ++i) {
        SGPropertyNode* c = _root->getChild("channel", i, true);
        ChannelConfig cfg;
        cfg.type = parseType(c->getStringValue("type", typeNames[(int)defs[i].type]),
                             defs[i].type);
        cfg.index = c->getIntValue("index", defs[i].index);
        cfg.index2 = c->getIntValue("index2", -1);
        cfg.invert = c->getBoolValue("invert", defs[i].invert);
        cfg.toggle = c->getBoolValue("toggle", defs[i].toggle);
        cfg.minUs = c->getIntValue("min", 1000);
        cfg.maxUs = c->getIntValue("max", 2000);
        cfg.centerUs = c->getIntValue("center", 1500);
        cfg.expo = c->getDoubleValue("expo", 0.0);
        cfg.deadband = c->getDoubleValue("deadband", 0.0);
        cfg.fixedUs = c->getIntValue("fixed-us", 1500);
        cfg.cyclePositions = c->getIntValue("cycle-positions", 3);
        _channels[i] = cfg;
    }

    // Arm defaults low (disarmed); cycle defaults to position 0 (low).
    for (int i = 0; i < kNumChannels; ++i) {
        _toggleState[i] = false;
        _cycleState[i] = 0;
        _prevPressed[i] = false;
    }
}

bool VotJoystickRc::openJoystick()
{
    int fd = ::open(_device.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) return false;

    char name[256] = "unknown";
    unsigned char axes = 0, buttons = 0;
    ioctl(fd, JSIOCGNAME(sizeof(name)), name);
    ioctl(fd, JSIOCGAXES, &axes);
    ioctl(fd, JSIOCGBUTTONS, &buttons);

    SG_LOG(SG_INPUT, SG_INFO,
           "VotJoystickRc: opened '" << name << "' (" << (int)axes
           << " axes, " << (int)buttons << " buttons) on " << _device);

    std::lock_guard<std::mutex> lk(_jsMutex);
    _jsFd = fd;
    _numAxes = axes;
    _numButtons = buttons;
    _jsPresent = true;
    return true;
}

void VotJoystickRc::closeJoystick()
{
    std::lock_guard<std::mutex> lk(_jsMutex);
    if (_jsFd >= 0) ::close(_jsFd);
    _jsFd = -1;
    _jsPresent = false;
}

void VotJoystickRc::joystickThread()
{
    double lastOpenAttempt = 0.0;
    while (_running.load()) {
        int fd;
        {
            std::lock_guard<std::mutex> lk(_jsMutex);
            fd = _jsFd;
        }

        if (fd < 0) {
            double now = nowSeconds();
            if (now - lastOpenAttempt >= 1.0) {
                lastOpenAttempt = now;
                openJoystick();
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            continue;
        }

        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        int pr = ::poll(&pfd, 1, 100);
        if (pr <= 0) continue; // timeout or EINTR

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            SG_LOG(SG_INPUT, SG_WARN, "VotJoystickRc: joystick disconnected, will retry");
            closeJoystick();
            continue;
        }

        struct js_event ev;
        bool deviceGone = false;
        while (true) {
            ssize_t n = ::read(fd, &ev, sizeof(ev));
            if (n == (ssize_t)sizeof(ev)) {
                int type = ev.type & ~JS_EVENT_INIT;
                std::lock_guard<std::mutex> lk(_jsMutex);
                if (type == JS_EVENT_AXIS && ev.number < kMaxAxes) {
                    _axes[ev.number] = ev.value;
                } else if (type == JS_EVENT_BUTTON && ev.number < kMaxButtons) {
                    _buttons[ev.number] = ev.value ? 1 : 0;
                }
            } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                break; // no more events for now
            } else {
                deviceGone = true; // ENODEV on unplug, or EOF
                break;
            }
        }
        if (deviceGone) {
            SG_LOG(SG_INPUT, SG_WARN, "VotJoystickRc: joystick read error, reopening");
            closeJoystick();
        }
    }
}

double VotJoystickRc::mapAxis(const ChannelConfig& c, int raw) const
{
    double a = raw / 32767.0;
    if (a > 1.0) a = 1.0;
    if (a < -1.0) a = -1.0;
    if (c.invert) a = -a;

    // deadband around center
    if (c.deadband > 0.0 && c.deadband < 1.0) {
        if (std::fabs(a) <= c.deadband) {
            a = 0.0;
        } else {
            double s = (a > 0) ? 1.0 : -1.0;
            a = s * (std::fabs(a) - c.deadband) / (1.0 - c.deadband);
        }
    }

    // expo
    if (c.expo > 0.0) {
        a = (1.0 - c.expo) * a + c.expo * a * a * a;
    }
    return a; // -1..1
}

int VotJoystickRc::computeChannelUs(int ch,
                                    const std::array<int, kMaxAxes>& axes,
                                    const std::array<uint8_t, kMaxButtons>& buttons)
{
    const ChannelConfig& c = _channels[ch];
    switch (c.type) {
    case SourceType::Fixed:
        return c.fixedUs;

    case SourceType::Axis: {
        int raw = (c.index >= 0 && c.index < kMaxAxes) ? axes[c.index] : 0;
        double a = mapAxis(c, raw);
        int us;
        if (a >= 0) us = (int)std::lround(c.centerUs + a * (c.maxUs - c.centerUs));
        else        us = (int)std::lround(c.centerUs + a * (c.centerUs - c.minUs));
        return std::max(c.minUs, std::min(c.maxUs, us));
    }

    case SourceType::Button: {
        bool pressed = (c.index >= 0 && c.index < kMaxButtons) && buttons[c.index];
        if (c.toggle) {
            if (pressed && !_prevPressed[ch]) _toggleState[ch] = !_toggleState[ch];
            _prevPressed[ch] = pressed;
            bool on = _toggleState[ch];
            if (c.invert) on = !on;
            return on ? c.maxUs : c.minUs;
        } else {
            bool on = pressed;
            if (c.invert) on = !on;
            return on ? c.maxUs : c.minUs;
        }
    }

    case SourceType::Button3: {
        bool hi = (c.index >= 0 && c.index < kMaxButtons) && buttons[c.index];
        bool lo = (c.index2 >= 0 && c.index2 < kMaxButtons) && buttons[c.index2];
        if (hi) return c.invert ? c.minUs : c.maxUs;
        if (lo) return c.invert ? c.maxUs : c.minUs;
        return c.centerUs;
    }

    case SourceType::Cycle: {
        bool pressed = (c.index >= 0 && c.index < kMaxButtons) && buttons[c.index];
        if (pressed && !_prevPressed[ch]) {
            int n = std::max(2, c.cyclePositions);
            _cycleState[ch] = (_cycleState[ch] + 1) % n;
        }
        _prevPressed[ch] = pressed;
        int n = std::max(2, c.cyclePositions);
        if (n == 2) return _cycleState[ch] ? c.maxUs : c.minUs;
        // map 0..n-1 linearly across min..max
        double frac = (double)_cycleState[ch] / (double)(n - 1);
        return (int)std::lround(c.minUs + frac * (c.maxUs - c.minUs));
    }
    }
    return c.centerUs;
}

void VotJoystickRc::update(double)
{
    if (!_active) return;

    std::array<int, kMaxAxes> axes;
    std::array<uint8_t, kMaxButtons> buttons;
    bool present;
    {
        std::lock_guard<std::mutex> lk(_jsMutex);
        axes = _axes;
        buttons = _buttons;
        present = _jsPresent;
    }

    std::array<uint16_t, kNumChannels> us;
    for (int i = 0; i < kNumChannels; ++i) {
        us[i] = (uint16_t)computeChannelUs(i, axes, buttons);
        const int ovr = _ovrNodes[i]->getIntValue();
        if (ovr >= 900 && ovr <= 2100) us[i] = (uint16_t)ovr;
        _chNodes[i]->setIntValue(us[i]);
    }

    {
        std::lock_guard<std::mutex> lk(_chMutex);
        _chUs = us;
        _haveJoystick = present;
    }

    _jsPresentNode->setBoolValue(present);
    _connectedNode->setBoolValue(_tcpConnected.load());
}

bool VotJoystickRc::ensureTcpConnected()
{
    if (_tcpFd >= 0 && _tcpConnected.load()) return true;

    double now = nowSeconds();
    if (now - _lastConnectAttempt < 1.0) return false;
    _lastConnectAttempt = now;

    closeTcp();

    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)_port);
    if (::inet_pton(AF_INET, _host.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        return false;
    }

    if (::connect(fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        ::close(fd);
        return false;
    }

    int one = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    // non-blocking so a stalled FC read buffer never blocks the sender thread
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK);

    _tcpFd = fd;
    _tcpConnected = true;
    SG_LOG(SG_INPUT, SG_INFO,
           "VotJoystickRc: connected CRSF stream to " << _host << ":" << _port);
    return true;
}

void VotJoystickRc::closeTcp()
{
    if (_tcpFd >= 0) ::close(_tcpFd);
    _tcpFd = -1;
    _tcpConnected = false;
}

void VotJoystickRc::senderThread()
{
    using namespace std::chrono;
    const double period = 1.0 / (double)std::max(1, _rateHz);
    uint8_t scratch[512];

    while (_running.load()) {
        auto cycleStart = steady_clock::now();

        if (!_sendCrsf) {
            std::this_thread::sleep_for(duration<double>(period));
            continue;
        }

        if (!ensureTcpConnected()) {
            std::this_thread::sleep_for(duration<double>(period));
            continue;
        }

        // Drain and ignore any bytes the FC sends back (CRSF telemetry / MSP).
        for (;;) {
            ssize_t r = ::recv(_tcpFd, scratch, sizeof(scratch), MSG_DONTWAIT);
            if (r > 0) continue;
            if (r == 0) { // peer closed
                SG_LOG(SG_INPUT, SG_WARN, "VotJoystickRc: FC closed CRSF connection");
                closeTcp();
                break;
            }
            break; // EAGAIN
        }
        if (_tcpFd < 0) continue;

        std::array<uint16_t, kNumChannels> us;
        bool haveJoystick;
        {
            std::lock_guard<std::mutex> lk(_chMutex);
            us = _chUs;
            haveJoystick = _haveJoystick;
        }

        // Failsafe: stop sending so the FC enters RX failsafe, or keep sending
        // with throttle low / arm off.
        bool send = true;
        if (!haveJoystick && _failsafeWhenNoJoystick) {
            send = false;
        }
        // With no physical joystick the bench drives channels via /sim/vot/rc/override;
        // do NOT clobber throttle/arm here or the overrides never reach the FC.

        if (send) {
            uint8_t frame[26];
            int len = buildCrsfFrame(us.data(), frame);
            // Single send() so the whole CRSF frame arrives in one TCP segment
            // (iNav's parser accepts a full frame delivered in one recv()).
            ssize_t s = ::send(_tcpFd, frame, len, MSG_NOSIGNAL | MSG_DONTWAIT);
            if (s != len) {
                const bool wouldBlock = (s < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));
                if (!wouldBlock) {
                    SG_LOG(SG_INPUT, SG_WARN,
                           "VotJoystickRc: CRSF send incomplete/failed, reconnecting");
                    closeTcp();
                }
                // On a transient EAGAIN we drop this frame; the next cycle retries.
            }
        }

        double elapsed = duration<double>(steady_clock::now() - cycleStart).count();
        double toSleep = period - elapsed;
        if (toSleep > 0.0) std::this_thread::sleep_for(duration<double>(toSleep));
    }
}

// Register the subsystem. GENERAL group, like FG's own input handling.
SGSubsystemMgr::Registrant<VotJoystickRc>
    registrantVotJoystickRc(SGSubsystemMgr::GENERAL);
