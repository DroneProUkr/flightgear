// VotInavBridge.cxx -- see VotInavBridge.hxx
//
// This file is in the Public Domain, and comes with no warranty.

#include <algorithm>
#include "VotInavBridge.hxx"

#include <cmath>
#include <string>

#include <simgear/debug/logstream.hxx>

#include <Main/fg_props.hxx>

#include "InavXPlaneBackend.hxx"

using namespace votsim;

namespace {
const double FT2M = 0.3048;
const double KT2MPS = 0.514444;
const double RAD2DEG = 57.295779513082323;

inline double norm360(double d)
{
    d = std::fmod(d, 360.0);
    if (d < 0.0) d += 360.0;
    return d;
}
} // namespace

VotInavBridge::VotInavBridge() = default;

VotInavBridge::~VotInavBridge()
{
    shutdown();
}

void VotInavBridge::init()
{
    _root = fgGetNode("/sim/vot/inav", true);

    // Default-off enable flag; create it so it is discoverable in the tree.
    SGPropertyNode* enabledNode = _root->getNode("enabled", true);
    if (!enabledNode->hasValue()) {
        enabledNode->setBoolValue(false);
    }
    _active = enabledNode->getBoolValue();

    // Status + tuning nodes always exist so the property tree documents them.
    _connectedNode = _root->getNode("connected", true);
    _rxCountNode = _root->getNode("rx-count", true);
    _txCountNode = _root->getNode("tx-count", true);
    _connectedNode->setBoolValue(false);
    _rxCountNode->setLongValue(0);
    _txCountNode->setLongValue(0);

    _invertRollNode = _root->getNode("invert-roll", true);
    _invertPitchNode = _root->getNode("invert-pitch", true);
    _invertYawNode = _root->getNode("invert-yaw", true);
    if (!_invertRollNode->hasValue())  _invertRollNode->setBoolValue(false);
    if (!_invertPitchNode->hasValue()) _invertPitchNode->setBoolValue(false);
    if (!_invertYawNode->hasValue())   _invertYawNode->setBoolValue(false);

    if (!_active) {
        SG_LOG(SG_NETWORK, SG_INFO,
               "VotInavBridge: disabled (/sim/vot/inav/enabled=false)");
        return;
    }

    // Cache flight-state source nodes.
    _latNode = fgGetNode("/position/latitude-deg", true);
    _lonNode = fgGetNode("/position/longitude-deg", true);
    _altFtNode = fgGetNode("/position/altitude-ft", true);
    _aglFtNode = fgGetNode("/position/altitude-agl-ft", true);
    _vnNode = fgGetNode("/velocities/speed-north-fps", true);
    _veNode = fgGetNode("/velocities/speed-east-fps", true);
    _vdNode = fgGetNode("/velocities/speed-down-fps", true);
    _gsKtNode = fgGetNode("/velocities/groundspeed-kt", true);
    _vtrueKtNode = fgGetNode("/fdm/jsbsim/velocities/vtrue-kts", true);
    _airspeedKtNode = fgGetNode("/velocities/airspeed-kt", true);
    _rollNode = fgGetNode("/orientation/roll-deg", true);
    _pitchNode = fgGetNode("/orientation/pitch-deg", true);
    _headingNode = fgGetNode("/orientation/heading-deg", true);
    _nPilotXNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-x-norm", true);
    _nPilotYNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-y-norm", true);
    _nPilotZNode = fgGetNode("/fdm/jsbsim/accelerations/n-pilot-z-norm", true);
    _pNode = fgGetNode("/fdm/jsbsim/velocities/p-rad_sec", true);
    _qNode = fgGetNode("/fdm/jsbsim/velocities/q-rad_sec", true);
    _rNode = fgGetNode("/fdm/jsbsim/velocities/r-rad_sec", true);
    _pressInHgNode = fgGetNode("/environment/pressure-inhg", true);

    // Control outputs.
    _throttleNode = fgGetNode("/controls/engines/engine[0]/throttle", true);
    _aileronNode = fgGetNode("/controls/flight/aileron", true);
    _elevatorNode = fgGetNode("/controls/flight/elevator", true);
    _rudderNode = fgGetNode("/controls/flight/rudder", true);
    _cameraPitchNode = fgGetNode("/sim/current-view/pitch-offset-deg", true);
    _cameraGoalPitchNode = fgGetNode("/sim/current-view/goal-pitch-offset-deg", true);

    _backend.reset(new InavXPlaneBackend());
    std::string error;
    if (!_backend->open(_root, error)) {
        SG_LOG(SG_NETWORK, SG_ALERT,
               "VotInavBridge: failed to start backend: " << error);
        _backend.reset();
        _active = false;
        return;
    }

    SG_LOG(SG_NETWORK, SG_INFO,
           "VotInavBridge: enabled, backend=" << "iNav/X-Plane");
}

void VotInavBridge::bind()
{
}

void VotInavBridge::unbind()
{
}

void VotInavBridge::shutdown()
{
    if (_backend) {
        _backend->close();
        _backend.reset();
    }
    _active = false;
}

void VotInavBridge::update(double)
{
    if (!_active || !_backend) return;

    // 1. Sample the FG property tree into a snapshot and hand it to the backend.
    FlightSnapshot snap;
    buildSnapshot(snap);
    _backend->pushSnapshot(snap);

    // 2. Apply the FC's actuator outputs to /controls.
    applyActuators();

    // 3. Publish status.
    _connectedNode->setBoolValue(_backend->connected());
    _rxCountNode->setLongValue((long)_backend->rxCount());
    _txCountNode->setLongValue((long)_backend->txCount());
}

void VotInavBridge::buildSnapshot(FlightSnapshot& s)
{
    s.latitudeDeg = _latNode->getDoubleValue();
    s.longitudeDeg = _lonNode->getDoubleValue();
    s.elevationM = _altFtNode->getDoubleValue() * FT2M;
    s.aglM = _aglFtNode->getDoubleValue() * FT2M;

    const double vN = _vnNode->getDoubleValue() * FT2M; // m/s north
    const double vE = _veNode->getDoubleValue() * FT2M; // m/s east
    const double vD = _vdNode->getDoubleValue() * FT2M; // m/s down
    // X-Plane OpenGL local frame: x east, y up, z south
    s.localVxEast = vE;
    s.localVyUp = -vD;
    s.localVzSouth = -vN;

    s.groundspeedMps = _gsKtNode->getDoubleValue() * KT2MPS;

    double vtrueKt = _vtrueKtNode->getDoubleValue();
    if (vtrueKt == 0.0) vtrueKt = _airspeedKtNode->getDoubleValue();
    s.trueAirspeedMps = vtrueKt * KT2MPS;

    // iNav's SITL xplane.c negates theta (pitch_inav = -theta*10) while it takes
    // phi/psi as-is, so theta must be sent nose-DOWN-positive to land nose-up-
    // positive in iNav's AHRS. FG/JSBSim pitch is nose-up-positive.
    s.rollDeg = _rollNode->getDoubleValue();
    s.pitchDeg = -_pitchNode->getDoubleValue();
    s.headingDeg = norm360(_headingNode->getDoubleValue());

    // Ground track from the horizontal velocity vector.
    s.trackDeg = norm360(std::atan2(vE, vN) * RAD2DEG);

    // Specific force in g (X-Plane g_axil/g_side/g_nrml convention):
    //   JSBSim n-pilot-*-norm is specific force / g in body FRD (level: z ~ -1).
    //   g_axil = -f_x/g, g_side = -f_y/g, g_nrml = -f_z/g (~ +1 level).
    // iNav xplane.c feeds fakeAccSet(-g_axil, +g_side, +g_nrml) into accADC,
    // whose convention is (sf_x, sf_y, -sf_z)/g. n-pilot-*-norm is sf/g in FRD.
    s.gAxil = -_nPilotXNode->getDoubleValue();
    s.gSide = _nPilotYNode->getDoubleValue();
    s.gNrml = -_nPilotZNode->getDoubleValue();

    // iNav xplane.c feeds fakeGyroSet(P, -Q, -R) into gyroADC (FRD: roll right +,
    // nose up +, yaw right +), so Q/R must be sent negated from JSBSim's FRD rates.
    s.pDegSec = _pNode->getDoubleValue() * RAD2DEG;
    s.qDegSec = -_qNode->getDoubleValue() * RAD2DEG;
    s.rDegSec = -_rNode->getDoubleValue() * RAD2DEG;

    double inHg = _pressInHgNode->getDoubleValue();
    s.baroInHg = (inHg > 0.0) ? inHg : 29.92;

    // The bench airframe's sim frame reads back-to-front (180 deg about the vertical
    // axis), which mirrors roll/pitch/yaw and the gyros and makes every control and
    // the mode-2 shifts appear inverted. Rotate the snapshot 180 deg about Z so iNav
    // sees the true frame. SIM-ONLY fix: do NOT compensate in VOT_C (would break real
    // RC planes). Tunable via /sim/vot/inav/rotate-180 (default on).
    // Back=front is a heading offset only. Add 180 to heading/track; do NOT negate
    // roll/pitch/gyros/acc (xplane.c already applies its own convention negations;
    // negating here double-inverts the rates and makes the plane flip at arm).
    // Regular-airplane mixer path: no frame rotation (it caused arm flips / mirrored
    // rates). Keep the snapshot in the sim's native frame; orientation is handled by
    // the mixer/chanmap, not here.
    if (fgGetBool("/sim/vot/inav/rotate-180", false)) {
        s.headingDeg = norm360(s.headingDeg + 180.0);
        s.trackDeg = norm360(s.trackDeg + 180.0);
    }

    s.seq = ++_frameSeq;
}

void VotInavBridge::applyActuators()
{
    ActuatorCommand cmd;
    if (!_backend->pollActuators(cmd)) return;

    // throttle_ratio_all (0..1) -> engine throttle
    _throttleNode->setDoubleValue(cmd.throttle);

    // yoke_roll_ratio -> aileron (base +1; field-invertible)
    const double rollSign = _invertRollNode->getBoolValue() ? -1.0 : 1.0;
    _aileronNode->setDoubleValue(rollSign * cmd.roll);

    // yoke_pitch_ratio: X-Plane +1 = pull = nose up; FG elevator +1 = nose down,
    // so the base sign is -1. invert-pitch flips it for field tuning.
    const double pitchSign = _invertPitchNode->getBoolValue() ? 1.0 : -1.0;
    _elevatorNode->setDoubleValue(pitchSign * cmd.pitch);

    // yoke_heading_ratio -> rudder (base +1; field-invertible)
    const double yawSign = _invertYawNode->getBoolValue() ? -1.0 : 1.0;
    _rudderNode->setDoubleValue(yawSign * cmd.yaw);

    // Servo7 is 1000 us = 90 deg down, 2000 us = horizon. Drive the ACTIVE
    // view offset; /sim/vot/camera/pitch-deg is only the startup default.
    const double cameraPitch = std::clamp((cmd.cameraPwm - 2000.0) * 0.09, -90.0, 0.0);
    _cameraPitchNode->setDoubleValue(cameraPitch);
    _cameraGoalPitchNode->setDoubleValue(cameraPitch);
}

// Register the subsystem.  Runs POST_FDM so update() sees fresh JSBSim state.
SGSubsystemMgr::Registrant<VotInavBridge>
    registrantVotInavBridge(SGSubsystemMgr::POST_FDM);
