// Session-local physical surface queries. No room model, scene mesh, or saved anchors.
#pragma once
#include <openxr/openxr.h>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>
#include <deque>
#include <ctime>

struct VROEnvironmentRay {
    int source;
    bool tracked;
    XrVector3f origin;
    XrVector3f direction;
    float virtualHitDistance; // negative when the UI ray has no foreground hit
};

class VROEnvironmentRaycasterOpenXR {
public:
    // init/update/destroy are renderer-thread-only. configure/snapshot/invalidate
    // are safe from the Java/UI thread and never call the runtime.
    void init(XrInstance instance, XrSystemId system, bool extensionEnabled);
    void configure(bool enabled, float maxDistance, float updateHz);
    void update(XrSession session, XrSpace space, XrTime time, bool focused,
                const std::vector<VROEnvironmentRay> &rays);
    std::string snapshot(int source);
    // Bounded asynchronous camera-pose/world-ray queries; UI thread only queues/reads.
    bool requestSpatialQuery(int id, int64_t monotonicNs, long epoch, XrVector3f origin, XrVector3f direction);
    std::string takeSpatialQuery(int id);
    void invalidate();
    void destroy();
private:
    using Clock = std::chrono::steady_clock;
    std::mutex _mutex;
    bool _enabled = false, _supported = false;
    float _maxDistance = 5, _updateHz = 20;
    unsigned long _epoch = 0, _sample = 0;
    std::string _state = "unsupported";
    int _error = 0;
    Clock::time_point _sampleAt {}, _createAt {};
    std::vector<std::pair<int, std::string>> _results;
    XrInstance _instance = XR_NULL_HANDLE;
    XrEnvironmentRaycasterMETA _caster = XR_NULL_HANDLE;
    XrFutureEXT _future = XR_NULL_FUTURE_EXT;
    PFN_xrCreateEnvironmentRaycasterAsyncMETA _create = nullptr;
    PFN_xrCreateEnvironmentRaycasterCompleteMETA _complete = nullptr;
    PFN_xrDestroyEnvironmentRaycasterMETA _destroy = nullptr;
    PFN_xrPerformEnvironmentRaycastMETA _cast = nullptr;
    PFN_xrPollFutureEXT _poll = nullptr;
    PFN_xrCancelFutureEXT _cancel = nullptr;
    struct Query { int id; int64_t ns; long epoch; XrVector3f origin, direction; Clock::time_point at; };
    std::deque<Query> _queries;
    std::deque<std::pair<int, std::string>> _queryResults;
    XrSpace _headSpace = XR_NULL_HANDLE;
    using ConvertTime = XrResult (XRAPI_PTR *)(XrInstance, const struct timespec *, XrTime *);
    ConvertTime _convertTime = nullptr;
    void processQueries(XrSession session, XrSpace space, XrTime time);
    void release(); // mutex held; renderer thread
};
