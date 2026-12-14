// InavXPlaneBackend.cxx -- see InavXPlaneBackend.hxx
//
// This file is in the Public Domain, and comes with no warranty.

#include "InavXPlaneBackend.hxx"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <arpa/inet.h>
#include <unistd.h>

#include <simgear/debug/logstream.hxx>
#include <simgear/props/props.hxx>

using namespace votsim;

namespace {

inline void putI32LE(uint8_t* p, int32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

inline int32_t getI32LE(const uint8_t* p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

inline void putF32LE(uint8_t* p, float f)
{
    uint32_t u;
    std::memcpy(&u, &f, 4);
    putI32LE(p, (int32_t)u);
}

inline float getF32LE(const uint8_t* p)
{
    uint32_t u = (uint32_t)getI32LE(p);
    float f;
    std::memcpy(&f, &u, 4);
    return f;
}

inline double nowSeconds()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

inline std::string errnoStr()
{
    return std::string(std::strerror(errno));
}

} // namespace

InavXPlaneBackend::InavXPlaneBackend()
{
    std::memset(&_clientAddr, 0, sizeof(_clientAddr));
}

InavXPlaneBackend::~InavXPlaneBackend()
{
    close();
}

bool InavXPlaneBackend::open(SGPropertyNode* config, std::string& error)
{
    _port = config ? config->getIntValue("port", 49000) : 49000;
    _rateHz = config ? config->getIntValue("rate-hz", 250) : 250;
    if (_rateHz < 1) _rateHz = 1;

    _sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (_sock < 0) {
        error = "socket() failed: " + errnoStr();
        return false;
    }

    int one = 1;
    ::setsockopt(_sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)_port);
    if (::bind(_sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        error = "bind() to 0.0.0.0:" + std::to_string(_port) + " failed: " + errnoStr();
        ::close(_sock);
        _sock = -1;
        return false;
    }

    // Short recv timeout so the receive thread can poll _running during shutdown.
    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 200000;
    ::setsockopt(_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    _running = true;
    _recvThread = std::thread(&InavXPlaneBackend::receiveLoop, this);
    _sendThread = std::thread(&InavXPlaneBackend::senderLoop, this);

    SG_LOG(SG_NETWORK, SG_INFO,
           "VotInavBridge: iNav/X-Plane backend listening on 0.0.0.0:" << _port
           << " reply rate " << _rateHz << " Hz");
    return true;
}

void InavXPlaneBackend::close()
{
    _running = false;
    if (_recvThread.joinable()) _recvThread.join();
    if (_sendThread.joinable()) _sendThread.join();
    if (_sock >= 0) {
        ::close(_sock);
        _sock = -1;
    }
}

void InavXPlaneBackend::pushSnapshot(const FlightSnapshot& snap)
{
    std::lock_guard<std::mutex> lk(_snapMutex);
    _snap = snap;
}

bool InavXPlaneBackend::pollActuators(ActuatorCommand& cmd)
{
    std::lock_guard<std::mutex> lk(_actMutex);
    if (!_act.valid) return false;
    cmd = _act;
    return true;
}

bool InavXPlaneBackend::connected() const
{
    double last = _lastRxTime.load();
    if (last <= 0.0) return false;
    return (nowSeconds() - last) < 1.0;
}

void InavXPlaneBackend::receiveLoop()
{
    uint8_t buf[2048];
    while (_running.load()) {
        struct sockaddr_storage from;
        socklen_t fromLen = sizeof(from);
        ssize_t n = ::recvfrom(_sock, buf, sizeof(buf), 0,
                               (struct sockaddr*)&from, &fromLen);
        if (n < 0) {
            // EAGAIN/EWOULDBLOCK from the recv timeout, or EINTR: re-check _running
            continue;
        }
        if (n < 5) continue;

        if (std::memcmp(buf, "RREF", 4) == 0 && buf[4] != ',') {
            // iNav subscription packet ("RREF\0"); our own replies are "RREF,"
            handleRref(buf, (int)n, from, fromLen);
        } else if (std::memcmp(buf, "DREF", 4) == 0) {
            handleDref(buf, (int)n);
        } else {
            continue;
        }

        _rxCount++;
        _lastRxTime.store(nowSeconds());
    }
}

void InavXPlaneBackend::handleRref(const uint8_t* buf, int len,
                                   const struct sockaddr_storage& from,
                                   socklen_t fromLen)
{
    // "RREF\0" | int32 freq @5 | int32 id @9 | null-terminated path @13
    if (len < 14) return;
    int32_t freq = getI32LE(buf + 5);
    int32_t id = getI32LE(buf + 9);

    const char* pstart = (const char*)buf + 13;
    size_t maxlen = (size_t)len - 13;
    size_t plen = ::strnlen(pstart, maxlen);
    std::string path(pstart, plen);

    std::lock_guard<std::mutex> lk(_subMutex);
    std::memcpy(&_clientAddr, &from, fromLen);
    _clientAddrLen = fromLen;
    _haveClient = true;
    if (freq == 0) {
        _subs.erase(id); // unsubscribe
    } else {
        _subs[id] = path;
    }
}

void InavXPlaneBackend::handleDref(const uint8_t* buf, int len)
{
    // "DREF\0" | float32 value @5 | path @9 (null-terminated, space-padded)
    if (len < 10) return;
    float value = getF32LE(buf + 5);

    const char* pstart = (const char*)buf + 9;
    size_t maxlen = (size_t)len - 9;
    size_t plen = ::strnlen(pstart, maxlen);
    std::string path(pstart, plen);
    while (!path.empty() && path.back() == ' ') path.pop_back();

    std::lock_guard<std::mutex> lk(_actMutex);
    if (path == "sim/cockpit2/engine/actuators/throttle_ratio_all") {
        _act.throttle = value;
        _act.valid = true;
    } else if (path == "sim/joystick/yoke_roll_ratio") {
        _act.roll = value;
        _act.valid = true;
    } else if (path == "sim/joystick/yoke_pitch_ratio") {
        _act.pitch = value;
        _act.valid = true;
    } else if (path == "sim/joystick/yoke_heading_ratio") {
        _act.yaw = value;
        _act.valid = true;
    } else if (path == "sim/vot/camera/servo7-pwm") {
        _act.cameraPwm = value;
    }
    // Deliberately ignored: sim/operation/override/override_joystick,
    // sim/cockpit2/engine/actuators/cowl_flap_ratio[*]
}

void InavXPlaneBackend::senderLoop()
{
    using namespace std::chrono;
    const double period = 1.0 / (double)std::max(1, _rateHz);
    uint8_t packet[1024];

    while (_running.load()) {
        auto cycleStart = steady_clock::now();

        FlightSnapshot snap;
        {
            std::lock_guard<std::mutex> lk(_snapMutex);
            snap = _snap;
        }

        std::vector<std::pair<int32_t, std::string>> subs;
        struct sockaddr_storage addr;
        socklen_t addrLen = 0;
        bool haveClient = false;
        {
            std::lock_guard<std::mutex> lk(_subMutex);
            haveClient = _haveClient;
            if (haveClient) {
                std::memcpy(&addr, &_clientAddr, _clientAddrLen);
                addrLen = _clientAddrLen;
                subs.assign(_subs.begin(), _subs.end());
            }
        }

        if (haveClient && !subs.empty()) {
            size_t off = 0;
            packet[0] = 'R'; packet[1] = 'R'; packet[2] = 'E';
            packet[3] = 'F'; packet[4] = ',';
            off = 5;
            for (const auto& kv : subs) {
                if (off + 8 > sizeof(packet)) break; // keep the packet < 1024 bytes
                putI32LE(packet + off, kv.first);
                off += 4;
                putF32LE(packet + off, datarefValue(kv.second, snap));
                off += 4;
            }
            ssize_t s = ::sendto(_sock, packet, off, 0,
                                 (struct sockaddr*)&addr, addrLen);
            if (s > 0) _txCount++;
        }

        double elapsed = duration<double>(steady_clock::now() - cycleStart).count();
        double toSleep = period - elapsed;
        if (toSleep > 0.0) {
            std::this_thread::sleep_for(duration<double>(toSleep));
        }
    }
}

float InavXPlaneBackend::datarefValue(const std::string& p, const FlightSnapshot& s)
{
    // Position
    if (p == "sim/flightmodel/position/latitude")  return (float)s.latitudeDeg;
    if (p == "sim/flightmodel/position/longitude") return (float)s.longitudeDeg;
    if (p == "sim/flightmodel/position/elevation") return (float)s.elevationM;
    if (p == "sim/flightmodel/position/y_agl")     return (float)s.aglM;
    // Local (OpenGL) velocity
    if (p == "sim/flightmodel/position/local_vx")  return (float)s.localVxEast;
    if (p == "sim/flightmodel/position/local_vy")  return (float)s.localVyUp;
    if (p == "sim/flightmodel/position/local_vz")  return (float)s.localVzSouth;
    if (p == "sim/flightmodel/position/groundspeed")   return (float)s.groundspeedMps;
    if (p == "sim/flightmodel/position/true_airspeed") return (float)s.trueAirspeedMps;
    // Attitude
    if (p == "sim/flightmodel/position/phi")   return (float)s.rollDeg;
    if (p == "sim/flightmodel/position/theta") return (float)s.pitchDeg;
    if (p == "sim/flightmodel/position/psi")   return (float)s.headingDeg;
    if (p == "sim/flightmodel/position/hpath") return (float)s.trackDeg;
    // Specific force (g)
    if (p == "sim/flightmodel/forces/g_axil")  return (float)s.gAxil;
    if (p == "sim/flightmodel/forces/g_side")  return (float)s.gSide;
    if (p == "sim/flightmodel/forces/g_nrml")  return (float)s.gNrml;
    // Body rates (deg/s)
    if (p == "sim/flightmodel/position/P")     return (float)s.pDegSec;
    if (p == "sim/flightmodel/position/Q")     return (float)s.qDegSec;
    if (p == "sim/flightmodel/position/R")     return (float)s.rDegSec;
    // Environment
    if (p == "sim/weather/barometer_current_inhg") return (float)s.baroInHg;
    // Joystick: RC comes via CRSF (VotJoystickRc), not through the sim
    if (p == "sim/joystick/has_joystick")      return 0.0f;
    if (p.rfind("sim/joystick/joy_mapped_axis_value", 0) == 0) return 0.0f;

    logUnknownOnce(p);
    return 0.0f;
}

void InavXPlaneBackend::logUnknownOnce(const std::string& path)
{
    std::lock_guard<std::mutex> lk(_unknownMutex);
    if (_unknownLogged.insert(path).second) {
        SG_LOG(SG_NETWORK, SG_WARN,
               "VotInavBridge: unknown dataref requested by iNav, answering 0: " << path);
    }
}
