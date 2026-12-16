// VotShmVideoOut.cxx -- see VotShmVideoOut.hxx
//
// This file is in the Public Domain, and comes with no warranty.

#include "VotShmVideoOut.hxx"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <osg/Camera>
#include <osgViewer/View>
#include <osg/GL>
#include <osg/GLExtensions>
#include <osg/RenderInfo>
#include <osg/State>
#include <osg/Viewport>

#include <simgear/debug/logstream.hxx>

#include <Main/fg_props.hxx>
#include <Viewer/CameraGroup.hxx>

using namespace votsim;

// GL constants that may not be in the core GL headers pulled in by <osg/GL>.
#ifndef GL_BGRA
#define GL_BGRA 0x80E1
#endif
#ifndef GL_PIXEL_PACK_BUFFER
#define GL_PIXEL_PACK_BUFFER 0x88EB
#endif
#ifndef GL_STREAM_READ
#define GL_STREAM_READ 0x88E1
#endif
#ifndef GL_READ_ONLY
#define GL_READ_ONLY 0x88B8
#endif

namespace {

inline double nowSeconds()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

inline uint64_t nowMicros()
{
    using namespace std::chrono;
    return (uint64_t)duration_cast<microseconds>(
               steady_clock::now().time_since_epoch()).count();
}

const uint32_t SHM_MAGIC = 0x4D504855u;
const size_t SHM_HEADER_BYTES = 64;

/// Shared-memory ring writer (see header for the layout).
class ShmWriter
{
public:
    ~ShmWriter() { close(); }

    bool open(const std::string& path, uint32_t w, uint32_t h, uint32_t slots)
    {
        _w = w; _h = h; _slots = slots;
        _stride = w * 4u;
        _size = SHM_HEADER_BYTES + (size_t)_slots * _stride * _h;

        _fd = ::open(path.c_str(), O_CREAT | O_RDWR, 0666);
        if (_fd < 0) {
            SG_LOG(SG_GENERAL, SG_ALERT,
                   "VotShmVideoOut: open(" << path << ") failed: " << std::strerror(errno));
            return false;
        }
        if (::ftruncate(_fd, (off_t)_size) != 0) {
            SG_LOG(SG_GENERAL, SG_ALERT,
                   "VotShmVideoOut: ftruncate failed: " << std::strerror(errno));
            ::close(_fd); _fd = -1;
            return false;
        }
        void* base = ::mmap(nullptr, _size, PROT_READ | PROT_WRITE, MAP_SHARED, _fd, 0);
        if (base == MAP_FAILED) {
            SG_LOG(SG_GENERAL, SG_ALERT,
                   "VotShmVideoOut: mmap failed: " << std::strerror(errno));
            ::close(_fd); _fd = -1;
            return false;
        }
        _base = (uint8_t*)base;

        // Write the header (seq = 0 => "no frame yet").
        put32(0,  SHM_MAGIC);
        put32(4,  1);            // version
        put32(8,  _w);
        put32(12, _h);
        put32(16, _stride);
        put32(20, _slots);
        put64(24, 0);            // seq
        put64(32, 0);            // timestamp_us
        put32(40, 0);            // slot
        _seq = 0;
        _published = _slots - 1; // first nextWriteSlot() == 0
        return true;
    }

    void close()
    {
        if (_base) { ::munmap(_base, _size); _base = nullptr; }
        if (_fd >= 0) { ::close(_fd); _fd = -1; }
    }

    bool valid() const { return _base != nullptr; }
    uint32_t width() const { return _w; }
    uint32_t height() const { return _h; }
    uint32_t stride() const { return _stride; }

    uint32_t nextWriteSlot() const { return (_published + 1u) % _slots; }
    uint8_t* slotPtr(uint32_t slot) { return _base + SHM_HEADER_BYTES + (size_t)slot * _stride * _h; }

    void publish(uint32_t writeSlot)
    {
        put64(32, nowMicros());
        put32(40, writeSlot);
        std::atomic_thread_fence(std::memory_order_release);
        _seq += 1;
        put64(24, _seq);
        _published = writeSlot;
    }

private:
    void put32(size_t off, uint32_t v) { std::memcpy(_base + off, &v, 4); }
    void put64(size_t off, uint64_t v) { std::memcpy(_base + off, &v, 8); }

    uint8_t* _base = nullptr;
    size_t _size = 0;
    int _fd = -1;
    uint32_t _w = 0, _h = 0, _stride = 0, _slots = 3;
    uint32_t _published = 0;
    uint64_t _seq = 0;
};

/// State shared between the subsystem (main thread) and the draw callback
/// (render thread).  All per-frame fields are touched only by the render thread;
/// `active` is the single cross-thread flag.
struct CaptureState
{
    std::atomic<bool> active{true};
    ShmWriter writer;
    int cfgW = 1280;
    int cfgH = 720;
    double fps = 30.0;

    // render-thread-only state
    double lastCapT = 0.0;
    bool warnedSize = false;
    std::vector<uint8_t> cpuBuf;    // fallback readback buffer (bottom-up BGRA)

    // PBO ping-pong
    bool pboInit = false;
    bool pboPrimed = false;
    bool pboBroken = false;  // permanent CPU fallback after a failed map
    unsigned int pbo[2] = {0, 0};
    size_t pboSize = 0;
    int pingpong = 0;
    int pboW[2] = {0, 0};
    int pboH[2] = {0, 0};
};

// Copy a bottom-up BGRA source into the next shm slot as top-down BGRA,
// nearest-neighbour scaling to the configured size if they differ.
void writeToShm(CaptureState* st, const uint8_t* src, int srcW, int srcH)
{
    if (!st->writer.valid() || srcW <= 0 || srcH <= 0) return;
    const int dw = st->cfgW, dh = st->cfgH;
    const uint32_t dstStride = st->writer.stride();
    const uint32_t wslot = st->writer.nextWriteSlot();
    uint8_t* dst = st->writer.slotPtr(wslot);

    if (srcW == dw && srcH == dh) {
        for (int y = 0; y < dh; ++y) {
            const uint8_t* srow = src + (size_t)(srcH - 1 - y) * srcW * 4;
            std::memcpy(dst + (size_t)y * dstStride, srow, (size_t)dw * 4);
        }
    } else {
        for (int y = 0; y < dh; ++y) {
            int sy = srcH - 1 - (int)((int64_t)y * srcH / dh);
            if (sy < 0) sy = 0;
            if (sy >= srcH) sy = srcH - 1;
            const uint8_t* srow = src + (size_t)sy * srcW * 4;
            uint8_t* drow = dst + (size_t)y * dstStride;
            for (int x = 0; x < dw; ++x) {
                int sx = (int)((int64_t)x * srcW / dw);
                if (sx >= srcW) sx = srcW - 1;
                std::memcpy(drow + (size_t)x * 4, srow + (size_t)sx * 4, 4);
            }
        }
    }
    st->writer.publish(wslot);
}

} // namespace

namespace votsim {

/// osg draw callback that reads back the framebuffer and feeds the shm writer.
class ShmCaptureCallback : public osg::Camera::DrawCallback
{
public:
    explicit ShmCaptureCallback(std::shared_ptr<CaptureState> st) : _state(std::move(st)) {}

    void operator()(osg::RenderInfo& renderInfo) const override
    {
        CaptureState* st = _state.get();
        if (!st->active.load() || !st->writer.valid()) return;

        const double now = nowSeconds();
        if (st->fps > 0.0 && (now - st->lastCapT) < (1.0 / st->fps)) return;
        st->lastCapT = now;

        osg::Camera* cam = renderInfo.getCurrentCamera();
        osg::Viewport* vp = cam ? cam->getViewport() : nullptr;
        const int fbX = vp ? (int)vp->x() : 0;
        const int fbY = vp ? (int)vp->y() : 0;
        const int fbW = vp ? (int)vp->width() : st->cfgW;
        const int fbH = vp ? (int)vp->height() : st->cfgH;
        if (fbW <= 0 || fbH <= 0) return;

        if ((fbW != st->cfgW || fbH != st->cfgH) && !st->warnedSize) {
            SG_LOG(SG_GENERAL, SG_WARN,
                   "VotShmVideoOut: window " << fbW << "x" << fbH
                   << " differs from configured " << st->cfgW << "x" << st->cfgH
                   << "; CPU nearest-neighbour scaling. Prefer --geometry="
                   << st->cfgW << "x" << st->cfgH);
            st->warnedSize = true;
        }

        const size_t frameBytes = (size_t)fbW * fbH * 4;
        osg::GLExtensions* ext = osg::GLExtensions::Get(renderInfo.getContextID(), true);

        GLint oldPack = 4;
        glGetIntegerv(GL_PACK_ALIGNMENT, &oldPack);
        glPixelStorei(GL_PACK_ALIGNMENT, 4);

        bool usedPBO = false;
        // PBO async readback stalls the render thread on software GL (llvmpipe /
        // Xwayland) and on Xvfb+NVIDIA glMapBuffer can start returning null —
        // usedPBO was still set true, so the CPU fallback never ran and seq froze.
        // Default to synchronous CPU readback; PBO only with /sim/vot/shm/pbo=true.
        const bool wantPBO = fgGetBool("/sim/vot/shm/pbo", false) && !st->pboBroken;
        if (wantPBO && ext && ext->isPBOSupported && ext->glGenBuffers && ext->glBindBuffer &&
            ext->glBufferData && ext->glMapBuffer && ext->glUnmapBuffer) {
            if (!st->pboInit) {
                ext->glGenBuffers(2, st->pbo);
                st->pboInit = true;
                st->pboSize = 0;
                st->pboPrimed = false;
                st->pingpong = 0;
            }
            if (st->pboSize != frameBytes) {
                for (int i = 0; i < 2; ++i) {
                    ext->glBindBuffer(GL_PIXEL_PACK_BUFFER, st->pbo[i]);
                    ext->glBufferData(GL_PIXEL_PACK_BUFFER, frameBytes, nullptr, GL_STREAM_READ);
                    st->pboW[i] = 0; st->pboH[i] = 0;
                }
                st->pboSize = frameBytes;
                st->pboPrimed = false;
            }

            const int cur = st->pingpong;
            const int prev = st->pingpong ^ 1;
            const bool wasPrimed = st->pboPrimed;

            // Kick off an async readback into the current PBO.
            ext->glBindBuffer(GL_PIXEL_PACK_BUFFER, st->pbo[cur]);
            glReadPixels(fbX, fbY, fbW, fbH, GL_BGRA, GL_UNSIGNED_BYTE, nullptr);
            st->pboW[cur] = fbW; st->pboH[cur] = fbH;

            // Map the previous PBO (its readback has completed by now).
            bool wrote = false;
            if (wasPrimed && st->pboW[prev] > 0) {
                ext->glBindBuffer(GL_PIXEL_PACK_BUFFER, st->pbo[prev]);
                void* p = ext->glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY);
                if (p) {
                    writeToShm(st, (const uint8_t*)p, st->pboW[prev], st->pboH[prev]);
                    ext->glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
                    wrote = true;
                } else {
                    // Xvfb+NVIDIA: map can start returning null; keep feeding via CPU.
                    SG_LOG(SG_GENERAL, SG_WARN,
                           "VotShmVideoOut: glMapBuffer failed — falling back to CPU readback");
                }
            }
            ext->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
            st->pingpong = prev;
            st->pboPrimed = true;
            // Priming frame has nothing to map yet — do not treat that as failure.
            if (wasPrimed && !wrote) {
                // Permanent CPU path: delete buffers once, never glGenBuffers again.
                if (ext->glDeleteBuffers && st->pboInit) {
                    ext->glDeleteBuffers(2, st->pbo);
                    st->pbo[0] = st->pbo[1] = 0;
                }
                st->pboInit = false;
                st->pboBroken = true;
                usedPBO = false;
            } else {
                usedPBO = wrote || !wasPrimed;
            }
        }

        if (!usedPBO) {
            if (st->cpuBuf.size() != frameBytes) st->cpuBuf.resize(frameBytes);
            glReadPixels(fbX, fbY, fbW, fbH, GL_BGRA, GL_UNSIGNED_BYTE, st->cpuBuf.data());
            writeToShm(st, st->cpuBuf.data(), fbW, fbH);
        }

        glPixelStorei(GL_PACK_ALIGNMENT, oldPack);
    }

    std::shared_ptr<CaptureState> state() const { return _state; }

private:
    std::shared_ptr<CaptureState> _state;
};

} // namespace votsim

VotShmVideoOut::VotShmVideoOut() = default;

VotShmVideoOut::~VotShmVideoOut()
{
    shutdown();
}

void VotShmVideoOut::init()
{
    _root = fgGetNode("/sim/vot/shm", true);

    SGPropertyNode* enabledNode = _root->getNode("enabled", true);
    if (!enabledNode->hasValue()) enabledNode->setBoolValue(false);
    _active = enabledNode->getBoolValue();

    if (!_active) {
        SG_LOG(SG_GENERAL, SG_INFO, "VotShmVideoOut: disabled (/sim/vot/shm/enabled=false)");
        return;
    }

    _path = _root->getStringValue("path", "/dev/shm/vot-sim-cam");
    _width = _root->getIntValue("width", 1280);
    _height = _root->getIntValue("height", 720);
    _fps = _root->getIntValue("fps", 30);
    _captureBeforeGui = _root->getBoolValue("capture-before-gui", false);

    auto st = std::make_shared<CaptureState>();
    st->cfgW = _width;
    st->cfgH = _height;
    st->fps = (double)_fps;
    if (!st->writer.open(_path, (uint32_t)_width, (uint32_t)_height, 3)) {
        SG_LOG(SG_GENERAL, SG_ALERT, "VotShmVideoOut: failed to open shm; disabling");
        _active = false;
        return;
    }

    _callback = new ShmCaptureCallback(st);

    // Defer attaching the capture callback to update(), by which point the
    // camera group / GUI camera and GL context are fully realized.

    SG_LOG(SG_GENERAL, SG_INFO,
           "VotShmVideoOut: enabled, " << _width << "x" << _height << " @ " << _fps
           << " fps -> " << _path
           << (_captureBeforeGui ? " (pre-GUI)" : " (full window)"));
}

bool VotShmVideoOut::attachToCamera()
{
    if (_attached || !_callback) return _attached;

    flightgear::CameraGroup* cg = flightgear::CameraGroup::getDefault();
    if (!cg) return false;

    osg::Camera* guiCam = flightgear::getGUICamera(cg);
    if (!guiCam) return false;

    _camera = guiCam;
    if (_captureBeforeGui) {
        // Scene (compositor output) is in the window framebuffer before the GUI
        // overlay draws, so the FG menubar is excluded.
        _camera->addPreDrawCallback(_callback.get());
    } else {
        _camera->addFinalDrawCallback(_callback.get());
    }
    _attached = true;
    SG_LOG(SG_GENERAL, SG_INFO, "VotShmVideoOut: attached capture callback to GUI camera");
    return true;
}

void VotShmVideoOut::update(double)
{
    if (!_active) return;
    if (!_attached) attachToCamera();
}

void VotShmVideoOut::shutdown()
{
    if (_callback) {
        // Stop the render thread touching the mapping; leave the (harmless)
        // callback attached until process exit to avoid a teardown race with an
        // in-flight draw.
        auto st = _callback->state();
        if (st) st->active.store(false);
        _callback = nullptr;
    }
    _attached = false;
    _active = false;
}

// Register the subsystem. DISPLAY group, after the view/render subsystems.
SGSubsystemMgr::Registrant<VotShmVideoOut>
    registrantVotShmVideoOut(SGSubsystemMgr::DISPLAY);
