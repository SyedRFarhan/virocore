#include "VROEnvironmentRaycasterOpenXR.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>
#include <limits>
static bool supported=true, pending=false;
static XrResult createResult=XR_SUCCESS;
static XrEnvironmentRaycastHitStatusMETA hitStatus=XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_META;
static int casts=0, destroyed=0, cancelled=0;
static float range=0;
static XrTime locatedTime=0;
static bool tracked=true;
static XrResult XRAPI_CALL create(XrSession, const XrEnvironmentRaycasterCreateInfoMETA*, XrFutureEXT *f) { *f=reinterpret_cast<XrFutureEXT>(42); return createResult; }
static XrResult XRAPI_CALL complete(XrSession, XrFutureEXT, XrEnvironmentRaycasterCreateCompletionMETA *c) { c->futureResult=XR_SUCCESS;c->environmentRaycaster=reinterpret_cast<XrEnvironmentRaycasterMETA>(2);return XR_SUCCESS; }
static XrResult XRAPI_CALL destroy(XrEnvironmentRaycasterMETA) { ++destroyed;return XR_SUCCESS; }
static XrResult XRAPI_CALL poll(XrInstance, const XrFuturePollInfoEXT*, XrFuturePollResultEXT *p) {p->state=pending?XR_FUTURE_STATE_PENDING_EXT:XR_FUTURE_STATE_READY_EXT;return XR_SUCCESS;}
static XrResult XRAPI_CALL cancel(XrInstance, const XrFutureCancelInfoEXT*) {++cancelled;return XR_SUCCESS;}
static XrResult XRAPI_CALL cast(XrEnvironmentRaycasterMETA, const XrEnvironmentRaycastHitGetInfoMETA *i, XrEnvironmentRaycastHitMETA *h) {
 ++casts; range=reinterpret_cast<const XrEnvironmentRaycastFilterDistanceMETA*>(i->filters[0])->maxDistance;
 assert(std::abs(i->direction.z+1)<.0001f); // normalization, not raw pointer magnitude
 h->status=hitStatus;h->pose={{0,0,0,1},{i->origin.x,i->origin.y,i->origin.z-2}};
 if(hitStatus==XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_INVALID_ORIENTATION_META) h->pose.orientation={NAN,NAN,NAN,NAN};
 return XR_SUCCESS;
}
static XrResult XRAPI_CALL convert(XrInstance,const timespec *ts,XrTime *out) { *out=int64_t(ts->tv_sec)*1000000000LL+ts->tv_nsec;return XR_SUCCESS; }
extern "C" XrResult XRAPI_CALL xrCreateReferenceSpace(XrSession,const XrReferenceSpaceCreateInfo *info,XrSpace *out) { assert(info->referenceSpaceType==XR_REFERENCE_SPACE_TYPE_VIEW);*out=reinterpret_cast<XrSpace>(3);return XR_SUCCESS; }
extern "C" XrResult XRAPI_CALL xrDestroySpace(XrSpace) { return XR_SUCCESS; }
extern "C" XrResult XRAPI_CALL xrLocateSpace(XrSpace,XrSpace,XrTime time,XrSpaceLocation *out) {
 locatedTime=time;out->pose={{0,0,0,1},{1,2,3}};
 out->locationFlags=tracked ? XR_SPACE_LOCATION_POSITION_VALID_BIT|XR_SPACE_LOCATION_ORIENTATION_VALID_BIT|XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT : 0;
 return XR_SUCCESS;
}
extern "C" XrResult XRAPI_CALL xrGetSystemProperties(XrInstance,XrSystemId,XrSystemProperties *p) {reinterpret_cast<XrSystemEnvironmentRaycastPropertiesMETA*>(p->next)->supportsEnvironmentRaycast=supported;return XR_SUCCESS;}
extern "C" XrResult XRAPI_CALL xrGetInstanceProcAddr(XrInstance,const char *n,PFN_xrVoidFunction *f) {
#define FN(name,impl) if(!strcmp(n,name)){*f=reinterpret_cast<PFN_xrVoidFunction>(impl);return XR_SUCCESS;}
 FN("xrCreateEnvironmentRaycasterAsyncMETA",create);FN("xrCreateEnvironmentRaycasterCompleteMETA",complete);
 FN("xrDestroyEnvironmentRaycasterMETA",destroy);FN("xrPerformEnvironmentRaycastMETA",cast);
 FN("xrConvertTimespecTimeToTimeKHR",convert);
 FN("xrPollFutureEXT",poll);FN("xrCancelFutureEXT",cancel);
 return XR_ERROR_FUNCTION_UNSUPPORTED;
}
static bool has(const std::string &s,const char *p){return s.find(p)!=std::string::npos;}
static auto instance=reinterpret_cast<XrInstance>(1);
static auto session=reinterpret_cast<XrSession>(1);
static auto space=reinterpret_cast<XrSpace>(1);
static std::vector<VROEnvironmentRay> rays {{1,true,{1,1,0},{0,0,-4},-1}};
static void frame(VROEnvironmentRaycasterOpenXR &r,bool focused=true){std::this_thread::sleep_for(std::chrono::milliseconds(20));r.update(session,space,1,focused,rays);}
int main(){
 VROEnvironmentRaycasterOpenXR r;
 r.init(instance,1,true);r.configure(true,5,60);frame(r);
 assert(has(r.snapshot(1),"\"position\":[1,1,-2]"));assert(range==5);assert(casts==1);
 // UI occlusion must suppress positions, not only set a cosmetic flag.
 rays[0].virtualHitDistance=1;frame(r);auto s=r.snapshot(1);
 assert(has(s,"blocked_by_ui")&&!has(s,"position"));rays[0].virtualHitDistance=-1;
 for(auto status:{XR_ENVIRONMENT_RAYCAST_HIT_STATUS_NO_HIT_META,XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_POINT_OCCLUDED_META,XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_POINT_OUTSIDE_OF_FOV_META,XR_ENVIRONMENT_RAYCAST_HIT_STATUS_RAY_OCCLUDED_META}){
  hitStatus=status;frame(r);assert(!has(r.snapshot(1),"position"));
 }
 hitStatus=XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_INVALID_ORIENTATION_META;frame(r);
 s=r.snapshot(1);assert(has(s,"hit_position_only")&&has(s,"position")&&!has(s,"\"orientation\":")&&!has(s,"\"normal\":"));
 rays[0].virtualHitDistance=1;frame(r);assert(!has(r.snapshot(1),"position"));rays[0].virtualHitDistance=-1;
 hitStatus=XR_ENVIRONMENT_RAYCAST_HIT_STATUS_HIT_META;rays[0].tracked=false;int before=casts;frame(r);assert(casts==before&&has(r.snapshot(1),"untracked"));rays[0].tracked=true;
 frame(r);std::this_thread::sleep_for(std::chrono::milliseconds(220));assert(has(r.snapshot(1),"stale")&&!has(r.snapshot(1),"position"));
 frame(r);r.invalidate();assert(has(r.snapshot(1),"\"epoch\":2")&&!has(r.snapshot(1),"position"));
 frame(r,false);assert(has(r.snapshot(1),"paused")&&!has(r.snapshot(1),"position"));
 r.configure(false,5,60);frame(r);assert(destroyed==1);assert(has(r.snapshot(1),"disabled"));
 pending=true;r.configure(true,5,60);frame(r);assert(has(r.snapshot(1),"initializing"));r.configure(false,5,60);frame(r);assert(cancelled==1);
 pending=false;createResult=XR_ERROR_PERMISSION_INSUFFICIENT;r.configure(true,5,60);frame(r);assert(has(r.snapshot(1),"\"state\":\"error\"")&&!has(r.snapshot(1),"position"));
 createResult=XR_SUCCESS;r.configure(true,500,60);frame(r);assert(range==20&&has(r.snapshot(1),"position"));r.destroy();
 supported=false;VROEnvironmentRaycasterOpenXR no;r.configure(false,5,20);no.init(instance,1,true);no.configure(true,5,20);frame(no);assert(has(no.snapshot(1),"\"supported\":false"));no.destroy();
 // Capture pose uses exposure time, and arbitrary rays are guarded by epoch.
 supported=true;VROEnvironmentRaycasterOpenXR camera;camera.init(instance,1,true);camera.configure(true,5,60);frame(camera);
 timespec now {};clock_gettime(CLOCK_MONOTONIC,&now);int64_t ns=int64_t(now.tv_sec)*1000000000LL+now.tv_nsec-40000000LL;
 assert(camera.requestSpatialQuery(1,ns,1,{0,0,0},{0,0,0}));frame(camera);
 auto poseResult=camera.takeSpatialQuery(1);assert(has(poseResult,"\"status\":\"pose\"")&&has(poseResult,"[1,2,3]"));assert(locatedTime==ns);
 assert(has(camera.takeSpatialQuery(1),"pending"));
 tracked=false;assert(camera.requestSpatialQuery(2,ns,1,{0,0,0},{0,0,0}));frame(camera);assert(has(camera.takeSpatialQuery(2),"untracked"));tracked=true;
 assert(camera.requestSpatialQuery(3,ns+5000000000LL,1,{0,0,0},{0,0,0}));frame(camera);assert(has(camera.takeSpatialQuery(3),"stale"));
 assert(camera.requestSpatialQuery(4,0,1,{1,2,3},{0,0,-2}));frame(camera);assert(has(camera.takeSpatialQuery(4),"\"position\":[1,2,1]"));
 assert(camera.requestSpatialQuery(5,0,0,{1,2,3},{0,0,-2}));frame(camera);assert(has(camera.takeSpatialQuery(5),"stale"));
 assert(camera.requestSpatialQuery(6,0,1,{1,2,3},{0,0,0}));frame(camera);assert(has(camera.takeSpatialQuery(6),"invalid_ray"));
 for(int i=10;i<18;++i) assert(camera.requestSpatialQuery(i,0,1,{0,0,0},{0,0,-1}));
 assert(!camera.requestSpatialQuery(18,0,1,{0,0,0},{0,0,-1}));camera.invalidate();frame(camera);assert(has(camera.takeSpatialQuery(10),"pending"));
 camera.destroy();
 std::cout<<"PASS: capture-time pose, tracking/clock/epoch rejection, world ray, bounded queue and invalidation\n";
 std::cout<<"PASS: raycaster lifecycle, hit rejection, normalization, bounds, tracking, staleness, epoch, cancellation, permission retry, unsupported runtime\n";
}
