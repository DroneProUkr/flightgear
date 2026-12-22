// VotBfBridge.cxx -- see VotBfBridge.hxx
//
// This file is in the Public Domain, and comes with no warranty.

#include "VotBfBridge.hxx"

#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <simgear/debug/logstream.hxx>
#include <simgear/math/sg_geodesy.hxx>

#include <Main/fg_props.hxx>

using namespace votsim;

namespace {

inline double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// ISA pressure (Pa) from MSL altitude (m); BF's virtual baro reads pressure.
inline double isaPressure(double altM)
{
    return 101325.0 * std::pow(1.0 - 2.25577e-5 * altM, 5.25588);
}

} // namespace

VotBfBridge::VotBfBridge() = default;

VotBfBridge::~VotBfBridge()
{
    shutdown();
}

void VotBfBridge::init()
{
    _root = fgGetNode("/sim/vot/bf", true);
    SGPropertyNode* enabled = _root->getNode("enabled", true);
    if (!enabled->hasValue()) enabled->setBoolValue(false);
    _active = enabled->getBoolValue();

    _connectedNode = _root->getNode("connected", true);
    _rxCountNode = _root->getNode("rx-count", true);
    _txCountNode = _root->getNode("tx-count", true);
    _connectedNode->setBoolValue(false);

    if (!_active) {
        SG_LOG(SG_NETWORK, SG_INFO, "VotBfBridge: disabled (/sim/vot/bf/enabled=false)");
        return;
    }

    _host = _root->getStringValue("host", "127.0.0.1");
    _portState = _root->getIntValue("port-state", 9003);
    _portRc = _root->getIntValue("port-rc", 9004);
    _portPwm = _root->getIntValue("port-pwm", 9001);
    // RCUDP / VOT_SEND_CRSF=0: do not emit UDP RC — one packet locks BF SITL to
    // RX_PROVIDER_UDP and then MSP_SET_RAW_RC needs BOXMSPOVERRIDE. Default true
    // keeps the analog bench (joystick → VotBfBridge → BF) working.
    SGPropertyNode* sendRcNode = _root->getNode("send-rc", true);
    if (!sendRcNode->hasValue()) sendRcNode->setBoolValue(true);
    _sendRc = sendRcNode->getBoolValue();
    if (!_sendRc) {
        SG_LOG(SG_NETWORK, SG_INFO,
               "VotBfBridge: UDP RC off (/sim/vot/bf/send-rc=false) — MSP RX path");
    }
    _airframe = _root->getStringValue("airframe", "plane");
    if (_airframe != "quad" && _airframe != "plane") {
        SG_LOG(SG_NETWORK, SG_WARN,
               "VotBfBridge: unknown airframe '" << _airframe
               << "', falling back to plane");
        _airframe = "plane";
    }
    const int rate = _root->getIntValue("rate-hz", 500);
    _fdmPeriod = 1.0 / (rate < 1 ? 1 : rate);
    const int rcRate = _root->getIntValue("rc-rate-hz", 100);
    _rcPeriod = 1.0 / (rcRate < 1 ? 1 : rcRate);

    for (int i = 0; i < 16; ++i)
        _chNodes[i] = fgGetNode("/sim/vot/rc", true)->getChild("ch", i + 1, true);
    _armChNode = _chNodes[4]; // ch5 = arm, per bench wiring

    _rollNode = fgGetNode("/orientation/roll-deg", true);
    _pitchNode = fgGetNode("/orientation/pitch-deg", true);
    _headingNode = fgGetNode("/orientation/heading-deg", true);
    _pNode = fgGetNode("/fdm/jsbsim/velocities/p-rad_sec", true);
    _qNode = fgGetNode("/fdm/jsbsim/velocities/q-rad_sec", true);
    _rNode = fgGetNode("/fdm/jsbsim/velocities/r-rad_sec", true);
    _nxNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-x-norm", true);
    _nyNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-y-norm", true);
    _nzNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-z-norm", true);
    _vnNode = fgGetNode("/velocities/vnorth-fps", true);
    _veNode = fgGetNode("/velocities/veast-fps", true);
    _vdNode = fgGetNode("/velocities/vdown-fps", true);
    _latNode = fgGetNode("/position/latitude-deg", true);
    _lonNode = fgGetNode("/position/longitude-deg", true);
    _altNode = fgGetNode("/position/altitude-ft", true);
    _timeNode = fgGetNode("/sim/time/elapsed-sec", true);
    _throttleNode = fgGetNode("/controls/engines/engine[0]/throttle", true);
    _aileronNode = fgGetNode("/controls/flight/aileron", true);
    _elevatorNode = fgGetNode("/controls/flight/elevator", true);
    _rudderNode = fgGetNode("/controls/flight/rudder", true);
    for (int i = 0; i < 4; ++i) {
        const std::string path =
            "/fdm/jsbsim/fcs/motor" + std::to_string(i) + "-cmd-norm";
        _motorCmdNodes[i] = fgGetNode(path.c_str(), true);
    }
    _camPitchNode = fgGetNode("/sim/vot/camera/pitch-deg", true);
    _viewNumNode = fgGetNode("/sim/current-view/view-number", true);
    _viewPitchNode = fgGetNode("/sim/current-view/pitch-offset-deg", true);
    _viewHeadingNode = fgGetNode("/sim/current-view/heading-offset-deg", true);
    _viewRollNode = fgGetNode("/sim/current-view/roll-offset-deg", true);
    _baseCamPitchDeg = _camPitchNode->getDoubleValue();

    _txFd = ::socket(AF_INET, SOCK_DGRAM, 0);
    _rxFd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (_txFd < 0 || _rxFd < 0) {
        SG_LOG(SG_NETWORK, SG_ALERT, "VotBfBridge: socket creation failed");
        _active = false;
        return;
    }
    ::fcntl(_rxFd, F_SETFL, ::fcntl(_rxFd, F_GETFL, 0) | O_NONBLOCK);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)_portPwm);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(_rxFd, (sockaddr*)&addr, sizeof(addr)) < 0) {
        SG_LOG(SG_NETWORK, SG_ALERT, "VotBfBridge: bind UDP " << _portPwm << " failed");
        _active = false;
        return;
    }

    // FG's subsystem update() runs at frame rate (~60 Hz); BF's rate loop runs
    // at kHz and needs fresh sensors far faster than that or the closed loop
    // limit-cycles. Send fdm from a dedicated 250 Hz thread instead.
    const int sleepUs = std::max(1000, static_cast<int>(std::lround(_fdmPeriod * 1.0e6)));
    _fdmRunning.store(true);
    _fdmThread = std::thread([this, sleepUs] {
        while (_fdmRunning.load())
        {
            if (_active) sendFdm();
            std::this_thread::sleep_for(std::chrono::microseconds(sleepUs));
        }
    });

    SG_LOG(SG_NETWORK, SG_INFO,
           "VotBfBridge: enabled airframe=" << _airframe
           << " fdm->" << _host << ":" << _portState
           << " rc->:" << _portRc << " servos<-:" << _portPwm);
}

void VotBfBridge::shutdown()
{
    _active = false;
    _fdmRunning.store(false);
    if (_fdmThread.joinable()) _fdmThread.join();
    if (_txFd >= 0) { ::close(_txFd); _txFd = -1; }
    if (_rxFd >= 0) { ::close(_rxFd); _rxFd = -1; }
}

void VotBfBridge::sendFdm()
{
    // Never feed NaN into the FC: its PID would emit NaN servo commands back.
    if (!std::isfinite(_rollNode->getDoubleValue()) ||
        !std::isfinite(_pitchNode->getDoubleValue()) ||
        !std::isfinite(_altNode->getDoubleValue()))
        return;
    FdmPacket p{};
    p.timestamp = _timeNode->getDoubleValue();

    // BF SITL updateState() negates gyro Y/Z and ALL accel axes when filling
    // its virtual sensors (gazebo packet convention), so pre-negate here to
    // land on FRD gyro / (sf_x, sf_y, -sf_z) accel inside the FC. Getting this
    // wrong puts the rate loop in positive feedback and diverges the FDM.
    p.imu_angular_velocity_rpy[0] = _pNode->getDoubleValue();
    p.imu_angular_velocity_rpy[1] = -_qNode->getDoubleValue();
    p.imu_angular_velocity_rpy[2] = -_rNode->getDoubleValue();

    p.imu_linear_acceleration_xyz[0] = -_nxNode->getDoubleValue() * 9.80665;
    p.imu_linear_acceleration_xyz[1] = -_nyNode->getDoubleValue() * 9.80665;
    p.imu_linear_acceleration_xyz[2] = _nzNode->getDoubleValue() * 9.80665;

    // Attitude quaternion for BF SITL (USE_IMU_CALC off → imuSetAttitudeQuat).
    // FG Euler is aerospace NED (pitch nose-UP+). Betaflight's internal q is the
    // earth→body operator from (roll right+, pitch NOSE-DOWN+, yaw compass+) with
    // the yaw half-angle negated — same as AttitudeQuat::eulerToQuatBF / imu.c.
    // A raw NED quat here inverted pitch+heading inside ANGLE/TARGET (Carbon C2).
    const double r = _rollNode->getDoubleValue() * SG_DEGREES_TO_RADIANS;
    const double pi = -_pitchNode->getDoubleValue() * SG_DEGREES_TO_RADIANS; // nose-down+
    const double y = -_headingNode->getDoubleValue() * SG_DEGREES_TO_RADIANS; // BF yaw half
    const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5);
    const double cp = std::cos(pi * 0.5), sp = std::sin(pi * 0.5);
    const double cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
    p.imu_orientation_quat[0] = cr * cp * cy + sr * sp * sy;
    p.imu_orientation_quat[1] = sr * cp * cy - cr * sp * sy;
    p.imu_orientation_quat[2] = cr * sp * cy + sr * cp * sy;
    p.imu_orientation_quat[3] = cr * cp * sy - sr * sp * cy;

    // Earth-frame NED velocity, m/s.
    p.velocity_xyz[0] = _vnNode->getDoubleValue() * 0.3048;
    p.velocity_xyz[1] = _veNode->getDoubleValue() * 0.3048;
    p.velocity_xyz[2] = _vdNode->getDoubleValue() * 0.3048;

    // NED position relative to the spawn point, metres.
    const double lat = _latNode->getDoubleValue();
    const double lon = _lonNode->getDoubleValue();
    const double altFt = _altNode->getDoubleValue();
    if (!_haveOrigin) {
        _lat0 = lat; _lon0 = lon; _alt0 = altFt;
        _haveOrigin = true;
    }
    p.position_xyz[0] = (lat - _lat0) * 111320.0;
    p.position_xyz[1] = (lon - _lon0) * 111320.0 * std::cos(_lat0 * SG_DEGREES_TO_RADIANS);
    p.position_xyz[2] = -(altFt - _alt0) * 0.3048;

    p.pressure = isaPressure(altFt * 0.3048);

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons((uint16_t)_portState);
    ::inet_pton(AF_INET, _host.c_str(), &dst.sin_addr);
    if (::sendto(_txFd, &p, sizeof(p), 0, (sockaddr*)&dst, sizeof(dst)) == (ssize_t)sizeof(p))
        ++_txCount;
}

void VotBfBridge::sendRc()
{
    RcPacket p{};
    p.timestamp = _timeNode->getDoubleValue();
    for (int i = 0; i < 16; ++i) {
        const int us = _chNodes[i]->getIntValue();
        p.channels[i] = (uint16_t)clampd(us, 900, 2100);
    }
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons((uint16_t)_portRc);
    ::inet_pton(AF_INET, _host.c_str(), &dst.sin_addr);
    if (::sendto(_txFd, &p, sizeof(p), 0, (sockaddr*)&dst, sizeof(dst)) == (ssize_t)sizeof(p))
        ++_txCount;
}

void VotBfBridge::applyQuadMotors(const ServoPacketRaw& pkt, int motorCount)
{
    if (motorCount < 4) return;
    for (int i = 0; i < 4; ++i) {
        const float v = pkt.pwm_output_raw[i];
        if (!std::isfinite(v) || v < 900.0f || v > 2100.0f) return;
    }
    // No gate on FG /sim/vot/rc/ch5. On analog that channel is the same UDP RC
    // Betaflight sees; on RCUDP (station MSP override) FG ch5 stays ~1500 while
    // BF is already armed — gating here zeroed thrust with motors live. Disarmed
    // PWM ~1000 already maps to cmd 0 below.
    // Do NOT apply a per-render-frame slew cap here: update() runs at OSG render
    // FPS (25-60 Hz), where +/-0.08/frame adds 400+ ms of phase lag and drives
    // the quad rate loop into severe overshoot/PIO. Physical motor/prop response
    // is modelled at 240 Hz by JSBSim's <actuator><rate_limit> in VotQuad.xml.
    for (int i = 0; i < 4; ++i) {
        const double thr = clampd((pkt.pwm_output_raw[i] - 1000.0) / 1000.0, 0.0, 1.0);
        _lastMotor[i] = thr;
        _motorCmdNodes[i]->setDoubleValue(thr);
    }
    // Forward Betaflight SERVO_TILT / target_servo (servo[0] at pwm_output_raw[motorCount])
    // to FlightGear's camera pitch. Verified from real field rc_logs & overlay videos
    // (2026-11-19 / 2026-11-23): at 2.0 s post-arm, target_servo_correction = +167 us tilts
    // the camera +10 deg dorsally ("camera at up+10deg" in GuidanceLaw.cpp: 90 -> 100 deg),
    // shifting the target downward in the image (dy -> +110..+250 px) so the rocket pitches
    // +10 deg more forward/nose-down along the flight path for lead & axial acceleration.
    if (_camPitchNode && motorCount < 16 && (!_viewNumNode || _viewNumNode->getIntValue() == 0)) {
        const float s0 = pkt.pwm_output_raw[motorCount];
        if (std::isfinite(s0) && s0 >= 900.0f && s0 <= 2200.0f) {
            const double deltaDeg = (static_cast<double>(s0) - 1500.0) * (10.0 / 167.0);
            const double camPitch = _baseCamPitchDeg + deltaDeg;
            _camPitchNode->setDoubleValue(camPitch);
            if (camPitch > 90.001) {
                if (_viewHeadingNode) _viewHeadingNode->setDoubleValue(180.0);
                if (_viewRollNode) _viewRollNode->setDoubleValue(180.0);
                if (_viewPitchNode) _viewPitchNode->setDoubleValue(180.0 - camPitch);
            } else {
                if (_viewHeadingNode) _viewHeadingNode->setDoubleValue(0.0);
                if (_viewRollNode) _viewRollNode->setDoubleValue(0.0);
                if (_viewPitchNode) _viewPitchNode->setDoubleValue(camPitch);
            }
        }
    }
}

void VotBfBridge::applyPlaneServos(const ServoPacketRaw& pkt, int m)
{
    const float used[5] = { pkt.pwm_output_raw[0], pkt.pwm_output_raw[m + 3],
                            pkt.pwm_output_raw[m + 4], pkt.pwm_output_raw[m + 5],
                            pkt.pwm_output_raw[m + 6] };
    for (float v : used)
        if (!std::isfinite(v) || v < 900.0f || v > 2100.0f) return;
    if (m >= 1) {
        // BF raw motor PWM ~1000..2000 -> FG throttle 0..1. A NaN here would
        // poison the JSBSim engine model and diverge the whole FDM.
        const double thr = (pkt.pwm_output_raw[0] - 1000.0) / 1000.0;
        if (std::isfinite(thr)) {
            const double t = clampd(clampd(thr, 0.0, 1.0), _lastThr - 0.05, _lastThr + 0.05);
            _lastThr = t;
            _throttleNode->setDoubleValue(t);
        }
    }
    // Servos sit right after the motors, indexed by BF servo number:
    // 3/4 = flapperon pair (aileron), 5 = rudder, 6 = elevator.
    const float s3 = m + 3 < 16 ? pkt.pwm_output_raw[m + 3] : 1500.0f;
    const float s4 = m + 4 < 16 ? pkt.pwm_output_raw[m + 4] : 1500.0f;
    const float s5 = m + 5 < 16 ? pkt.pwm_output_raw[m + 5] : 1500.0f;
    const float s6 = m + 6 < 16 ? pkt.pwm_output_raw[m + 6] : 1500.0f;
    // Disarmed, BF parks the flapperons at opposite extremes (1000/2000) and
    // ignores sticks; applying that differential would command full aileron
    // and diverge the FDM. Hold surfaces neutral until the arm channel is up.
    if (_armChNode->getIntValue() < 1700) {
        _lastAil = _lastEle = _lastRud = _lastThr = 0.0;
        _aileronNode->setDoubleValue(0.0);
        _elevatorNode->setDoubleValue(0.0);
        _rudderNode->setDoubleValue(0.0);
        _throttleNode->setDoubleValue(0.0);
        return;
    }
    // Slew-limit: a single transient packet (BF boot/init, arm-time PID noise)
    // must not step the surfaces to full deflection -- the stiff JSBSim prop
    // integrator diverges on such kicks. 0.01/packet at ~200 Hz = 2/s, about a
    // real servo's full-travel rate; 0.1/packet (20/s) let arm-time noise kick
    // the FDM to NaN.
    auto slew = [](double cur, double last) {
        return clampd(cur, last - 0.01, last + 0.01);
    };
    // FLAPPERON_1 (s3) carries +roll, FLAPPERON_2 (s4) -roll; FG aileron+ =
    // roll right. (The diverging bank seen earlier was quad-tuned PID gains,
    // not this sign -- see the gentle gains in config/bf_sitl.cli.)
    const double ail = slew(clampd((s3 - s4) / 1000.0, -1.0, 1.0), _lastAil);
    // BF pitch servo high = nose up; FG elevator high = nose down.
    const double ele = slew(clampd(-(s6 - 1500.0) / 500.0, -1.0, 1.0), _lastEle);
    const double rud = slew(clampd((s5 - 1500.0) / 500.0, -1.0, 1.0), _lastRud);
    _lastAil = ail; _lastEle = ele; _lastRud = rud;
    _aileronNode->setDoubleValue(ail);
    _elevatorNode->setDoubleValue(ele);
    _rudderNode->setDoubleValue(rud);
}

void VotBfBridge::applyServos(const ServoPacketRaw& pkt)
{
    const int m = pkt.motorCount < 16 ? pkt.motorCount : 16;
    // Debug visibility into what BF actually sends.
    for (int i = 0; i < 8 && i < 16; ++i)
        _root->getChild("pwm", i, true)->setDoubleValue(pkt.pwm_output_raw[i]);
    // Before BF's mixer/servo init the raw floats are 0; mapping those would
    // command full surface deflection at spawn and diverge the JSBSim
    // integrator. Ignore packets until every value we use is a sane PWM.
    if (m < 1 || m > 8) return;
    if (_airframe == "quad") {
        applyQuadMotors(pkt, m);
        return;
    }
    applyPlaneServos(pkt, m);
}

void VotBfBridge::drainServos()
{
    ServoPacketRaw pkt{};
    bool got = false;
    for (;;) {
        const ssize_t n = ::recv(_rxFd, &pkt, sizeof(pkt), 0);
        if (n == (ssize_t)sizeof(pkt)) {
            got = true;
            ++_rxCount;
            continue;
        }
        break; // EAGAIN or short read
    }
    if (got) {
        applyServos(pkt);
        _connectedNode->setBoolValue(true);
    }
}

void VotBfBridge::update(double dt)
{
    if (!_active) return;

    if (_sendRc) {
        _rcAccum += dt;
        if (_rcAccum >= _rcPeriod) {
            _rcAccum = 0.0;
            sendRc();
        }
    }
    drainServos();
    _rxCountNode->setIntValue((int)_rxCount);
    _txCountNode->setIntValue((int)_txCount);
}

// GENERAL group: the second POST_FDM registrant never got initialized in this
// FG build (only the first one did); GENERAL initializes reliably (joystick).
// update() then sees JSBSim state one frame old -- fine at 250 Hz fdm rate.
SGSubsystemMgr::Registrant<VotBfBridge>
    registrantVotBfBridge(SGSubsystemMgr::GENERAL);