// FcSimBackend.hxx -- abstract flight-controller SITL backend interface.
//
// Part of the VotSim module: FlightGear acts as renderer + JSBSim physics for
// an external flight-controller SITL (iNav).  A backend owns the wire protocol
// that talks to the FC; the VotInavBridge subsystem feeds it a flight-state
// snapshot every FG frame and polls it for the actuator commands the FC sends
// back.
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_FCSIMBACKEND_HXX
#define VOTSIM_FCSIMBACKEND_HXX

#include <cstdint>
#include <string>

class SGPropertyNode;

namespace votsim {

/**
 * Neutral flight-state snapshot.
 *
 * Populated from the FlightGear property tree on the main (update) thread and
 * copied into the backend under a mutex.  The backend's own sender thread reads
 * the latest snapshot and maps the fields onto its wire protocol.  No field here
 * is X-Plane specific; a different backend (e.g. Betaflight/Gazebo) maps the same
 * struct onto its own packet layout.
 *
 * Units are chosen to match what the iNav X-Plane backend expects so the mapping
 * is a straight copy, but they are documented so other backends can convert.
 */
struct FlightSnapshot
{
    // Geodetic position
    double latitudeDeg = 0.0;     ///< deg
    double longitudeDeg = 0.0;    ///< deg
    double elevationM = 0.0;      ///< m MSL
    double aglM = 0.0;            ///< m above ground level

    // Velocity in the X-Plane OpenGL local frame (x east, y up, z south), m/s
    double localVxEast = 0.0;
    double localVyUp = 0.0;
    double localVzSouth = 0.0;
    double groundspeedMps = 0.0;  ///< m/s
    double trueAirspeedMps = 0.0; ///< m/s

    // Attitude
    double rollDeg = 0.0;         ///< phi, right wing down +
    double pitchDeg = 0.0;        ///< theta, nose up +
    double headingDeg = 0.0;      ///< psi, true heading, 0..360
    double trackDeg = 0.0;        ///< hpath, ground track, 0..360

    // Specific force (what an accelerometer measures) in g, X-Plane convention:
    //   g_axil = -f_x/g, g_side = -f_y/g, g_nrml = -f_z/g (~ +1 in level flight)
    double gAxil = 0.0;
    double gSide = 0.0;
    double gNrml = 1.0;

    // Body rotation rates, deg/s, FRD (roll right +, nose up +, nose right +)
    double pDegSec = 0.0;
    double qDegSec = 0.0;
    double rDegSec = 0.0;

    // Environment
    double baroInHg = 29.92;      ///< inHg

    uint64_t seq = 0;             ///< monotonically increasing, debug only
};

/**
 * Actuator command decoded from the FC.
 *
 * Values are kept in the backend's native (X-Plane) convention so that all
 * property-tree writes and field-tuning sign flips happen on the main thread in
 * the bridge, never in a backend worker thread:
 *   - throttle : 0..1   (sim/cockpit2/engine/actuators/throttle_ratio_all)
 *   - roll     : -1..1  (sim/joystick/yoke_roll_ratio)
 *   - pitch    : -1..1  (sim/joystick/yoke_pitch_ratio; X-Plane +1 = pull = nose up)
 *   - yaw      : -1..1  (sim/joystick/yoke_heading_ratio)
 */
struct ActuatorCommand
{
    double throttle = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    double cameraPwm = 1500.0;
    bool valid = false;           ///< true once at least one DREF was received
};

/**
 * Abstract backend: snapshot in, actuator command out.
 *
 * The concrete backend owns its sockets and worker threads.  All methods are
 * called from the FG main thread except that pushSnapshot()/the internal worker
 * threads may run concurrently; implementations must be internally thread-safe.
 */
class FcSimBackend
{
public:
    virtual ~FcSimBackend() = default;

    /// Human-readable backend name, for logging.
    virtual const char* name() const = 0;

    /// Open sockets / start threads. @p config is the subsystem's property root
    /// (e.g. /sim/vot/inav). Returns false and fills @p error on failure.
    virtual bool open(SGPropertyNode* config, std::string& error) = 0;

    /// Stop threads and close sockets. Safe to call if open() failed.
    virtual void close() = 0;

    /// Publish the latest flight state for the backend to serve to the FC.
    /// Called every FG frame from the main thread.
    virtual void pushSnapshot(const FlightSnapshot& snap) = 0;

    /// Retrieve the most recent actuator command received from the FC.
    /// Returns false if nothing has been received yet.
    virtual bool pollActuators(ActuatorCommand& cmd) = 0;

    /// True if a packet was received from the FC within the last second.
    virtual bool connected() const = 0;

    virtual uint64_t rxCount() const = 0;
    virtual uint64_t txCount() const = 0;
};

// TODO: BetaflightGazeboBackend -- a second FcSimBackend implementation for
// Betaflight SITL (receives the FDM state packet on UDP 9003, sends the servo/
// motor output packet on UDP 9002).  It would map FlightSnapshot onto Betaflight's
// fdm_packet and decode its servo_packet into an ActuatorCommand, exactly as
// InavXPlaneBackend does for the X-Plane protocol, so VotInavBridge could select
// it by property without any other change.  Not implemented yet.

} // namespace votsim

#endif // VOTSIM_FCSIMBACKEND_HXX
