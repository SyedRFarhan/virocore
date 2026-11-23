#include "VROEnvironmentRaycasterOpenXR.h"
#include <android/log.h>
#include <algorithm>
#include <cmath>
#include <locale>
#include <sstream>

#define RAYLOG(...) __android_log_print(ANDROID_LOG_INFO, "ViroEnvironmentRaycast", __VA_ARGS__)
static bool finite(XrVector3f v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
static const char *hitStatus(XrEnvironmentRaycastHitStatusMETA status) {
    switch (status) {
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_META: return "hit";
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_NO_HIT_META: return "no_hit";
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_POINT_OCCLUDED_META: return "hit_occluded";
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_POINT_OUTSIDE_OF_FOV_META: return "outside_fov";
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_RAY_OCCLUDED_META: return "ray_occluded";
        case XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_INVALID_ORIENTATION_META: return "invalid_orientation";
        default: return "invalid_hit";
    }
}
void VROEnvironmentRaycasterOpenXR::init(XrInstance instance, XrSystemId system, bool enabled) {
    std::lock_guard<std::mutex> lock(_mutex);
    _instance = instance;
    if (!enabled) { RAYLOG("capability extension=false"); return; }
    XrSystemEnvironmentRaycastPropertiesMETA rayProps {XR_TYPE_SYSTEM_ENVIRONMENT_RAYCAST_PROPERTIES_META};
    XrSystemProperties props {XR_TYPE_SYSTEM_PROPERTIES}; props.next = &rayProps;
    XrResult result = xrGetSystemProperties(instance, system, &props);
    _supported = XR_SUCCEEDED(result) && rayProps.supportsEnvironmentRaycast;
    if (!_supported) { RAYLOG("capability supported=false result=%d", result); return; }
#define LOAD(field, name) xrGetInstanceProcAddr(instance, name, reinterpret_cast<PFN_xrVoidFunction *>(&field))
    LOAD(_convertTime, "xrConvertTimespecTimeToTimeKHR");
    LOAD(_create, "xrCreateEnvironmentRaycasterAsyncMETA");
    LOAD(_complete, "xrCreateEnvironmentRaycasterCompleteMETA");
    LOAD(_destroy, "xrDestroyEnvironmentRaycasterMETA");
    LOAD(_cast, "xrPerformEnvironmentRaycastMETA");
    LOAD(_poll, "xrPollFutureEXT");
    LOAD(_cancel, "xrCancelFutureEXT");
#undef LOAD
    _supported = _create && _complete && _destroy && _cast && _poll && _cancel;
    _state = _supported ? "disabled" : "unsupported";
    RAYLOG("capability supported=%d extension=true", _supported);
}
void VROEnvironmentRaycasterOpenXR::configure(bool enabled, float maxDistance, float updateHz) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_enabled != enabled) { ++_epoch; _queries.clear(); _queryResults.clear(); }
    _enabled = enabled;
    _maxDistance = std::isfinite(maxDistance) ? std::max(0.2f, std::min(20.f, maxDistance)) : 5.f;
    _updateHz = std::isfinite(updateHz) ? std::max(1.f, std::min(60.f, updateHz)) : 20.f;
    _results.clear(); _sampleAt = {};
    // Toggle off/on is the explicit retry path after a permission/runtime error.
    if (_supported && _state == "error") { _state = "disabled"; _error = 0; }
}
void VROEnvironmentRaycasterOpenXR::release() {
    if (_headSpace != XR_NULL_HANDLE) { xrDestroySpace(_headSpace); _headSpace = XR_NULL_HANDLE; }
    _queries.clear(); _queryResults.clear();
    if (_future != XR_NULL_FUTURE_EXT) {
        XrFutureCancelInfoEXT info {XR_TYPE_FUTURE_CANCEL_INFO_EXT}; info.future = _future;
        _cancel(_instance, &info); _future = XR_NULL_FUTURE_EXT;
    }
    if (_caster != XR_NULL_HANDLE) { _destroy(_caster); _caster = XR_NULL_HANDLE; }
    _results.clear(); _sampleAt = {};
}
void VROEnvironmentRaycasterOpenXR::destroy() {
    std::lock_guard<std::mutex> lock(_mutex);
    release(); _supported = false; _state = "unavailable"; ++_epoch;
}
void VROEnvironmentRaycasterOpenXR::invalidate() {
    std::lock_guard<std::mutex> lock(_mutex);
    ++_epoch; _results.clear(); _sampleAt = {}; _queries.clear(); _queryResults.clear();
}
void VROEnvironmentRaycasterOpenXR::update(XrSession session, XrSpace space, XrTime time,
                                         bool focused, const std::vector<VROEnvironmentRay> &rays) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (!_supported) return;
    if (!_enabled) { release(); _state = "disabled"; return; }
    if (!focused) { if (_state == "ready") ++_epoch; _results.clear(); if (_state != "error") _state = "paused"; return; }
    if (_state == "error") return;
    auto fail = [&](XrResult result) { release(); _state = "error"; _error = result; RAYLOG("error result=%d", result); };
    if (_caster == XR_NULL_HANDLE) {
        if (_future == XR_NULL_FUTURE_EXT) {
            XrEnvironmentRaycasterCreateInfoMETA info {XR_TYPE_ENVIRONMENT_RAYCASTER_CREATE_INFO_META};
            XrResult r = _create(session, &info, &_future);
            if (XR_FAILED(r)) { fail(r); return; }
            _createAt = Clock::now(); _state = "initializing";
            RAYLOG("initializing");
        }
        XrFuturePollInfoEXT info {XR_TYPE_FUTURE_POLL_INFO_EXT}; info.future = _future;
        XrFuturePollResultEXT polled {XR_TYPE_FUTURE_POLL_RESULT_EXT};
        XrResult r = _poll(_instance, &info, &polled);
        if (XR_FAILED(r)) { fail(r); return; }
        if (polled.state != XR_FUTURE_STATE_READY_EXT) {
            if (Clock::now() - _createAt > std::chrono::seconds(15)) fail(XR_ERROR_RUNTIME_FAILURE);
            return;
        }
        XrEnvironmentRaycasterCreateCompletionMETA completion {XR_TYPE_ENVIRONMENT_RAYCASTER_CREATE_COMPLETION_META};
        r = _complete(session, _future, &completion); _future = XR_NULL_FUTURE_EXT;
        if (XR_FAILED(r) || XR_FAILED(completion.futureResult)) { fail(XR_FAILED(r) ? r : completion.futureResult); return; }
        _caster = completion.environmentRaycaster;
        if (_caster == XR_NULL_HANDLE) { fail(XR_ERROR_RUNTIME_FAILURE); return; }
        RAYLOG("ready");
    }
    _state = "ready";
    processQueries(session, space, time);
    if (std::chrono::duration<double>(Clock::now() - _sampleAt).count() < 1.0 / _updateHz) return;
    _results.clear(); _sampleAt = Clock::now(); ++_sample;
    for (const auto &ray : rays) {
        std::ostringstream out; out.imbue(std::locale::classic());
        if (!ray.tracked || !finite(ray.origin) || !finite(ray.direction)) {
            _results.emplace_back(ray.source, "\"status\":\"untracked\""); continue;
        }
        float length = std::sqrt(ray.direction.x*ray.direction.x + ray.direction.y*ray.direction.y + ray.direction.z*ray.direction.z);
        if (length < 0.001f) { _results.emplace_back(ray.source, "\"status\":\"untracked\""); continue; }
        XrEnvironmentRaycastFilterDistanceMETA distance {XR_TYPE_ENVIRONMENT_RAYCAST_FILTER_DISTANCE_META}; distance.maxDistance = _maxDistance;
        const XrEnvironmentRaycastFilterBaseHeaderMETA *filter = reinterpret_cast<const XrEnvironmentRaycastFilterBaseHeaderMETA *>(&distance);
        XrEnvironmentRaycastHitGetInfoMETA info {XR_TYPE_ENVIRONMENT_RAYCAST_HIT_GET_INFO_META};
        info.baseSpace = space; info.time = time; info.origin = ray.origin;
        info.direction = {ray.direction.x/length, ray.direction.y/length, ray.direction.z/length};
        info.filterCount = 1; info.filters = &filter;
        XrEnvironmentRaycastHitMETA hit {XR_TYPE_ENVIRONMENT_RAYCAST_HIT_META};
        XrResult result = _cast(_caster, &info, &hit);
        if (XR_FAILED(result)) { out << "\"status\":\"query_error\",\"errorCode\":" << result; }
        else {
            const char *status = hitStatus(hit.status);
            auto p = hit.pose.position; auto q = hit.pose.orientation;
            bool positionOnly = hit.status == XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_INVALID_ORIENTATION_META;
            bool fullHit = hit.status == XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_META;
            // Position-only hits have undefined orientation fields: never inspect/use them.
            bool valid = (positionOnly || fullHit) && finite(p);
            if (valid && fullHit) {
                float norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
                valid = std::isfinite(norm) && std::abs(norm - 1.f) < 0.01f;
            }
            if ((fullHit || positionOnly) && !valid) status = "invalid_hit";
            else if (positionOnly) status = "hit_position_only";
            float d = valid ? std::sqrt(std::pow(p.x-ray.origin.x,2) + std::pow(p.y-ray.origin.y,2) + std::pow(p.z-ray.origin.z,2)) : 0;
            if (valid && (!std::isfinite(d) || d > _maxDistance + 0.02f)) { valid = false; status = "invalid_hit"; }
            if (valid && ray.virtualHitDistance >= 0 && ray.virtualHitDistance <= d + 0.02f) { valid = false; status = "blocked_by_ui"; }
            out << "\"status\":\"" << status << "\"";
            if (valid) {
                out << ",\"position\":[" << p.x << ',' << p.y << ',' << p.z << "]"
                    << ",\"distance\":" << d
                    << ",\"orientationValid\":" << (fullHit ? "true" : "false");
                if (fullHit) {
                    // OpenXR hit +Z is the normal; quaternion ordering x,y,z,w.
                    out << ",\"orientation\":[" << q.x << ',' << q.y << ',' << q.z << ',' << q.w << "]"
                        << ",\"normal\":[" << 2*(q.x*q.z+q.w*q.y) << ',' << 2*(q.y*q.z-q.w*q.x) << ',' << 1-2*(q.x*q.x+q.y*q.y) << "]";
                }
            }
        }
        _results.emplace_back(ray.source, out.str());
    }
}
std::string VROEnvironmentRaycasterOpenXR::snapshot(int source) {
    std::lock_guard<std::mutex> lock(_mutex);
    double ageMs = std::chrono::duration<double, std::milli>(Clock::now()-_sampleAt).count();
    std::ostringstream out; out.imbue(std::locale::classic());
    out << "{\"version\":1,\"supported\":" << (_supported ? "true" : "false")
        << ",\"state\":\"" << (_enabled ? _state : "disabled") << "\",\"source\":" << source
        << ",\"epoch\":" << _epoch << ",\"sampleId\":" << _sample << ",\"errorCode\":" << _error << ',';
    if (!_enabled || _state != "ready") out << "\"status\":\"unavailable\"";
    else if (ageMs > 200) out << "\"status\":\"stale\"";
    else {
        bool found = false;
        for (const auto &result : _results) if (result.first == source) { out << result.second; found = true; break; }
        if (!found) out << "\"status\":\"untracked\"";
        out << ",\"ageMs\":" << ageMs;
    }
    out << '}'; return out.str();
}


bool VROEnvironmentRaycasterOpenXR::requestSpatialQuery(int id, int64_t ns, long epoch,
                                                       XrVector3f origin, XrVector3f direction) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (!_enabled || !_supported || _state != "ready" || _queries.size() >= 8 || id <= 0
        || ns < 0 || !finite(origin) || !finite(direction)) return false;
    _queries.push_back({id, ns, epoch, origin, direction, Clock::now()});
    return true;
}
std::string VROEnvironmentRaycasterOpenXR::takeSpatialQuery(int id) {
    std::lock_guard<std::mutex> lock(_mutex);
    for (auto it = _queryResults.begin(); it != _queryResults.end(); ++it) {
        if (it->first == id) { auto result = it->second; _queryResults.erase(it); return result; }
    }
    return "{\"status\":\"pending\"}";
}
void VROEnvironmentRaycasterOpenXR::processQueries(XrSession session, XrSpace space, XrTime time) {
    // Called with the mutex held on the renderer thread; never block waiting for JS.
    // At most two runtime queries per frame, bounded queue and result retention.
    for (int count = 0; count < 2 && !_queries.empty(); ++count) {
        auto query = _queries.front(); _queries.pop_front();
        std::ostringstream out; out.imbue(std::locale::classic()); out.precision(9);
        out << "{\"epoch\":" << _epoch << ',';
        if (Clock::now() - query.at > std::chrono::seconds(1)
            || (query.epoch >= 0 && static_cast<unsigned long>(query.epoch) != _epoch)) {
            out << "\"status\":\"stale\"";
        } else if (query.ns > 0) {
            struct timespec now {}; clock_gettime(CLOCK_MONOTONIC, &now);
            int64_t nowNs = int64_t(now.tv_sec) * 1000000000LL + now.tv_nsec;
            if (!_convertTime) out << "\"status\":\"clock_unavailable\"";
            else if (query.ns > nowNs || nowNs - query.ns > 1500000000LL)
                out << "\"status\":\"stale\"";
            else {
                if (_headSpace == XR_NULL_HANDLE) {
                    XrReferenceSpaceCreateInfo info {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
                    info.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
                    info.poseInReferenceSpace.orientation.w = 1;
                    xrCreateReferenceSpace(session, &info, &_headSpace);
                }
                struct timespec captured {time_t(query.ns / 1000000000LL), long(query.ns % 1000000000LL)};
                XrTime captureTime = 0;
                XrSpaceLocation location {XR_TYPE_SPACE_LOCATION};
                const auto flags = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT
                    | XR_SPACE_LOCATION_POSITION_TRACKED_BIT | XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
                if (_headSpace == XR_NULL_HANDLE || XR_FAILED(_convertTime(_instance, &captured, &captureTime))
                    || XR_FAILED(xrLocateSpace(_headSpace, space, captureTime, &location))
                    || (location.locationFlags & flags) != flags) out << "\"status\":\"untracked\"";
                else {
                    auto p = location.pose.position; auto q = location.pose.orientation;
                    float norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
                    if (!finite(p) || !std::isfinite(norm) || std::abs(norm-1.f) > .01f)
                        out << "\"status\":\"untracked\"";
                    else out << "\"status\":\"pose\",\"position\":[" << p.x << ',' << p.y << ',' << p.z
                        << "],\"orientation\":[" << q.x << ',' << q.y << ',' << q.z << ',' << q.w << ']';
                }
            }
        } else {
            float length = std::sqrt(query.direction.x*query.direction.x + query.direction.y*query.direction.y + query.direction.z*query.direction.z);
            if (length < .001f) out << "\"status\":\"invalid_ray\"";
            else {
                XrEnvironmentRaycastFilterDistanceMETA distance {XR_TYPE_ENVIRONMENT_RAYCAST_FILTER_DISTANCE_META}; distance.maxDistance = _maxDistance;
                const XrEnvironmentRaycastFilterBaseHeaderMETA *filter = reinterpret_cast<const XrEnvironmentRaycastFilterBaseHeaderMETA *>(&distance);
                XrEnvironmentRaycastHitGetInfoMETA info {XR_TYPE_ENVIRONMENT_RAYCAST_HIT_GET_INFO_META};
                info.baseSpace = space; info.time = time; info.origin = query.origin;
                info.direction = {query.direction.x/length, query.direction.y/length, query.direction.z/length};
                info.filterCount = 1; info.filters = &filter;
                XrEnvironmentRaycastHitMETA hit {XR_TYPE_ENVIRONMENT_RAYCAST_HIT_META};
                XrResult result = _cast(_caster, &info, &hit);
                auto p = hit.pose.position;
                bool valid = XR_SUCCEEDED(result) && finite(p) &&
                    (hit.status == XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_META || hit.status == XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_INVALID_ORIENTATION_META);
                float d = valid ? std::sqrt(std::pow(p.x-query.origin.x,2)+std::pow(p.y-query.origin.y,2)+std::pow(p.z-query.origin.z,2)) : 0;
                if (valid && std::isfinite(d) && d <= _maxDistance + .02f)
                    out << "\"status\":\"hit\",\"position\":[" << p.x << ',' << p.y << ',' << p.z << "],\"distance\":" << d;
                else out << "\"status\":\"" << (XR_FAILED(result) ? "query_error" : valid ? "invalid_hit" : hitStatus(hit.status)) << "\"";
            }
        }
        out << '}'; _queryResults.emplace_back(query.id, out.str());
        while (_queryResults.size() > 16) _queryResults.pop_front();
    }
}
