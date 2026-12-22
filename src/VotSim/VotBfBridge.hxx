// VotBfBridge.hxx -- FlightGear <-> Betaflight SITL gazebo-style UDP bridge.
//
// Betaflight's SITL target does not speak X-Plane RREF/DREF: it receives an
// fdm_packet (sensors) on UDP 9003 and an rc_packet (16 RC channels) on UDP
// 9004, and emits servo_packet_raw (motorCount + raw PWM, servos after motors)
// on UDP 9001. This subsystem translates those packets to/from FlightGear
// properties so the same JSBSim airframe and renderer fly the BF fork.
//
// Enabled by /sim/vot/bf/enabled (bool, default false). RC channels are taken
// from /sim/vot/rc/ch[1..16] (published by VotJoystickRc), so the joystick
// config/overrides work unchanged for BF.
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_VOTBFBRIDGE_HXX
#define VOTSIM_VOTBFBRIDGE_HXX

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include <simgear/props/props.hxx>
#include <simgear/structure/subsystem_mgr.hxx>

namespace votsim {

class VotBfBridge : public SGSubsystem
{
public:
    VotBfBridge();
    ~VotBfBridge() override;

    void init() override;
    void shutdown() override;
    void update(double dt) override;

    static const char* staticSubsystemClassId() { return "vot-bf-bridge"; }

private:
    // Wire layouts from betaflight src/main/target/SITL/target.h.
    struct FdmPacket {
        double timestamp;
        double imu_angular_velocity_rpy[3];
        double imu_linear_acceleration_xyz[3];
        double imu_orientation_quat[4];
        double velocity_xyz[3];
        double position_xyz[3];
        double pressure;
    };
    struct RcPacket {
        double timestamp;
        uint16_t channels[16];
    };
    struct ServoPacketRaw {
        uint16_t motorCount;
        float pwm_output_raw[16];
    };

    void sendFdm();
    void sendRc();
    void drainServos();
    void applyServos(const ServoPacketRaw& pkt);
    void applyPlaneServos(const ServoPacketRaw& pkt, int motorCount);
    void applyQuadMotors(const ServoPacketRaw& pkt, int motorCount);

    bool _active = false;
    // When false (RCUDP): FDM+PWM only — no UDP RC so BF stays on MSP RX.
    bool _sendRc = true;
    // "plane" (default): 1 motor + flapperon/elevator/rudder servos.
    // "quad": 4 motor PWMs → /fdm/jsbsim/fcs/motorN-cmd-norm (VotQuad).
    std::string _airframe = "plane";
    std::string _host = "127.0.0.1";
    int _portState = 9003;
    int _portRc = 9004;
    int _portPwm = 9001;
    double _fdmPeriod = 1.0 / 250.0;
    double _rcPeriod = 1.0 / 100.0;
    double _fdmAccum = 0.0;
    double _rcAccum = 0.0;

    int _txFd = -1;
    int _rxFd = -1;

    bool _haveOrigin = false;
    double _lat0 = 0.0, _lon0 = 0.0, _alt0 = 0.0;

    SGPropertyNode_ptr _root;
    SGPropertyNode_ptr _chNodes[16];
    SGPropertyNode_ptr _armChNode;
    SGPropertyNode_ptr _connectedNode;
    SGPropertyNode_ptr _rxCountNode;
    SGPropertyNode_ptr _txCountNode;
    SGPropertyNode_ptr _rollNode, _pitchNode, _headingNode;
    SGPropertyNode_ptr _pNode, _qNode, _rNode;
    SGPropertyNode_ptr _nxNode, _nyNode, _nzNode;
    SGPropertyNode_ptr _vnNode, _veNode, _vdNode;
    SGPropertyNode_ptr _latNode, _lonNode, _altNode;
    SGPropertyNode_ptr _timeNode;
    SGPropertyNode_ptr _throttleNode, _aileronNode, _elevatorNode, _rudderNode;
    SGPropertyNode_ptr _motorCmdNodes[4];
    SGPropertyNode_ptr _camPitchNode;
    SGPropertyNode_ptr _viewNumNode;
    SGPropertyNode_ptr _viewPitchNode;
    SGPropertyNode_ptr _viewHeadingNode;
    SGPropertyNode_ptr _viewRollNode;
    double _baseCamPitchDeg = 0.0;

    uint64_t _rxCount = 0;
    uint64_t _txCount = 0;
    double _lastAil = 0.0, _lastEle = 0.0, _lastRud = 0.0, _lastThr = 0.0;
    double _lastMotor[4] = {0.0, 0.0, 0.0, 0.0};
    std::atomic<bool> _fdmRunning{false};
    std::thread _fdmThread;
};

} // namespace votsim

#endif // VOTSIM_VOTBFBRIDGE_HXX