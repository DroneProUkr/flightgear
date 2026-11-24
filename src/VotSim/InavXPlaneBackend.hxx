// InavXPlaneBackend.hxx -- X-Plane UDP RREF/DREF backend for iNav SITL.
//
// Emulates just enough of X-Plane's UDP data protocol that an unmodified iNav
// SITL built with `--sim=xp` will fly the JSBSim aircraft hosted by FlightGear.
//
// Ground truth: inav/src/main/target/SITL/sim/xplane.c
//
//  - We bind UDP 0.0.0.0:<port> and act as the "X-Plane" server.
//  - iNav sends RREF subscription packets (bytes "RREF\0", int32 freq @5,
//    int32 id @9, null-terminated dataref path @13; 413-byte packet). freq 0
//    unsubscribes.  We remember the sender address and the id->path table.
//  - A dedicated sender thread emits, at a fixed rate, one reply packet
//    "RREF," (5 bytes) followed by N x (int32 id, float32 value) little-endian
//    for every subscribed dataref, using the latest snapshot.  iNav runs exactly
//    one PID iteration per reply it receives, so our reply rate is the FC loop
//    rate.
//  - iNav sends DREF packets ("DREF\0", float32 value @5, path @9) carrying the
//    actuator outputs; a receive thread decodes them.  The bridge applies them to
//    the FG control properties on the main thread.
//
// All multi-byte integers/floats on the wire are little-endian (matches the
// x86-64 host and iNav's own xint2uint32/xflt2float helpers).
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_INAVXPLANEBACKEND_HXX
#define VOTSIM_INAVXPLANEBACKEND_HXX

#include "FcSimBackend.hxx"

#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include <netinet/in.h>
#include <sys/socket.h>

namespace votsim {

class InavXPlaneBackend : public FcSimBackend
{
public:
    InavXPlaneBackend();
    ~InavXPlaneBackend() override;

    const char* name() const override { return "iNav/X-Plane"; }

    bool open(SGPropertyNode* config, std::string& error) override;
    void close() override;

    void pushSnapshot(const FlightSnapshot& snap) override;
    bool pollActuators(ActuatorCommand& cmd) override;

    bool connected() const override;
    uint64_t rxCount() const override { return _rxCount.load(); }
    uint64_t txCount() const override { return _txCount.load(); }

private:
    void receiveLoop();
    void senderLoop();

    void handleRref(const uint8_t* buf, int len,
                    const struct sockaddr_storage& from, socklen_t fromLen);
    void handleDref(const uint8_t* buf, int len);

    // Map a dataref path to its current value from the snapshot.
    float datarefValue(const std::string& path, const FlightSnapshot& snap);
    void  logUnknownOnce(const std::string& path);

    int _sock = -1;
    int _port = 49000;
    int _rateHz = 250;

    std::thread _recvThread;
    std::thread _sendThread;
    std::atomic<bool> _running{false};

    // Snapshot (written by main thread via pushSnapshot, read by sender thread)
    std::mutex _snapMutex;
    FlightSnapshot _snap;

    // Subscription state (written by receive thread, read by sender thread)
    std::mutex _subMutex;
    std::map<int32_t, std::string> _subs;        ///< id -> dataref path
    struct sockaddr_storage _clientAddr;
    socklen_t _clientAddrLen = 0;
    bool _haveClient = false;

    // Actuator state (written by receive thread, read by main thread)
    std::mutex _actMutex;
    ActuatorCommand _act;

    std::atomic<uint64_t> _rxCount{0};
    std::atomic<uint64_t> _txCount{0};
    std::atomic<double> _lastRxTime{0.0};        ///< monotonic seconds

    std::mutex _unknownMutex;
    std::set<std::string> _unknownLogged;
};

} // namespace votsim

#endif // VOTSIM_INAVXPLANEBACKEND_HXX
