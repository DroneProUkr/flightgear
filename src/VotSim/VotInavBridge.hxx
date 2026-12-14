// VotInavBridge.hxx -- SGSubsystem bridging FlightGear/JSBSim to iNav SITL.
//
// Serves the JSBSim flight state to an unmodified iNav SITL over X-Plane's UDP
// RREF/DREF protocol, and applies iNav's actuator outputs back to the FlightGear
// control properties, so iNav flies the FlightGear aircraft.
//
// Enabled by /sim/vot/inav/enabled (bool, default false) -- when off, this
// subsystem does nothing and stock FlightGear behaviour is unchanged.
//
// Threading: the heavy lifting (UDP send/receive) lives in the backend's own
// threads.  update() runs on the FG main thread and is the ONLY place that
// touches the (non-thread-safe) property tree: it samples FG properties into a
// snapshot handed to the backend, and writes the backend's decoded actuator
// command to /controls.
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_VOTINAVBRIDGE_HXX
#define VOTSIM_VOTINAVBRIDGE_HXX

#include <cstdint>
#include <memory>

#include <simgear/props/props.hxx>
#include <simgear/structure/subsystem_mgr.hxx>

#include "FcSimBackend.hxx"

namespace votsim {

class VotInavBridge : public SGSubsystem
{
public:
    VotInavBridge();
    ~VotInavBridge() override;

    // Subsystem API.
    void init() override;
    void bind() override;
    void unbind() override;
    void shutdown() override;
    void update(double dt) override;

    static const char* staticSubsystemClassId() { return "vot-inav-bridge"; }

private:
    void buildSnapshot(FlightSnapshot& snap);
    void applyActuators();

    bool _active = false;
    uint64_t _frameSeq = 0;

    std::unique_ptr<FcSimBackend> _backend;

    SGPropertyNode_ptr _root;        ///< /sim/vot/inav

    // Status outputs
    SGPropertyNode_ptr _connectedNode;
    SGPropertyNode_ptr _rxCountNode;
    SGPropertyNode_ptr _txCountNode;

    // Tuning inputs (read each frame)
    SGPropertyNode_ptr _invertRollNode;
    SGPropertyNode_ptr _invertPitchNode;
    SGPropertyNode_ptr _invertYawNode;

    // Flight-state source nodes (JSBSim / FDM)
    SGPropertyNode_ptr _latNode;
    SGPropertyNode_ptr _lonNode;
    SGPropertyNode_ptr _altFtNode;
    SGPropertyNode_ptr _aglFtNode;
    SGPropertyNode_ptr _vnNode;      ///< speed-north-fps
    SGPropertyNode_ptr _veNode;      ///< speed-east-fps
    SGPropertyNode_ptr _vdNode;      ///< speed-down-fps
    SGPropertyNode_ptr _gsKtNode;
    SGPropertyNode_ptr _vtrueKtNode;
    SGPropertyNode_ptr _airspeedKtNode;
    SGPropertyNode_ptr _rollNode;
    SGPropertyNode_ptr _pitchNode;
    SGPropertyNode_ptr _headingNode;
    SGPropertyNode_ptr _nPilotXNode;
    SGPropertyNode_ptr _nPilotYNode;
    SGPropertyNode_ptr _nPilotZNode;
    SGPropertyNode_ptr _pNode;       ///< p-rad_sec
    SGPropertyNode_ptr _qNode;       ///< q-rad_sec
    SGPropertyNode_ptr _rNode;       ///< r-rad_sec
    SGPropertyNode_ptr _pressInHgNode;

    // Control outputs
    SGPropertyNode_ptr _throttleNode;
    SGPropertyNode_ptr _aileronNode;
    SGPropertyNode_ptr _elevatorNode;
    SGPropertyNode_ptr _rudderNode;
    SGPropertyNode_ptr _cameraPitchNode;
    SGPropertyNode_ptr _cameraGoalPitchNode;
};

} // namespace votsim

#endif // VOTSIM_VOTINAVBRIDGE_HXX
