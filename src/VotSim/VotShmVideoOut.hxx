// VotShmVideoOut.hxx -- capture the rendered main view into a shared-memory ring.
//
// Writes raw top-down BGRA frames into a /dev/shm file with a fixed 64-byte
// header and N triple-buffered slots, matching the consumer's expected layout:
//
//   offset  type   field
//   0       u32    magic = 0x4D504855
//   4       u32    version = 1
//   8       u32    width
//   12      u32    height
//   16      u32    stride (bytes per row = width*4)
//   20      u32    slots
//   24      u64    seq           (incremented after each published frame)
//   32      u64    timestamp_us
//   40      u32    slot          (index of the most recently published slot)
//   64      ...    pixel data; slot k starts at 64 + k*stride*height
//
// The writer fills slot (published+1)%slots (never the currently published one,
// so a reader of the published slot is never racing the writer), then stores
// slot@40, issues a release fence, then increments seq@24.  Readers use the
// seq/seq torn-read check.
//
// Enabled by /sim/vot/shm/enabled (bool, default false).
//
// This file is in the Public Domain, and comes with no warranty.

#ifndef VOTSIM_VOTSHMVIDEOOUT_HXX
#define VOTSIM_VOTSHMVIDEOOUT_HXX

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <osg/ref_ptr>

#include <simgear/props/props.hxx>
#include <simgear/structure/subsystem_mgr.hxx>

namespace osg { class Camera; }

namespace votsim {

class ShmCaptureCallback; // osg::Camera::DrawCallback, defined in the .cxx

class VotShmVideoOut : public SGSubsystem
{
public:
    VotShmVideoOut();
    ~VotShmVideoOut() override;

    void init() override;
    void shutdown() override;
    void update(double dt) override;

    static const char* staticSubsystemClassId() { return "vot-shm-video-out"; }

private:
    bool attachToCamera();

    bool _active = false;
    bool _attached = false;

    std::string _path = "/dev/shm/vot-sim-cam";
    int _width = 1280;
    int _height = 720;
    int _fps = 30;
    bool _captureBeforeGui = false;

    osg::ref_ptr<ShmCaptureCallback> _callback;
    osg::Camera* _camera = nullptr; // non-owning

    SGPropertyNode_ptr _root;
};

} // namespace votsim

#endif // VOTSIM_VOTSHMVIDEOOUT_HXX
