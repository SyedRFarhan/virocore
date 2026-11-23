# Quest live surface prototype

`SpatialRaycastActivity` is an isolated test of `XR_META_environment_raycast`.
It uses a plain Viro `Scene`, and does not require a saved room model or Space
Setup to obtain points. The renderer's existing room-plane API remains separate.

## Build and install

From `virocore/android`, with Java 21 and Android SDK configured:

```sh
./gradlew :openxrtest:assembleRelease -PquestPrototype --max-workers=4
adb install -r openxrtest/build/outputs/apk/release/openxrtest-release.apk
adb shell am start -n com.viro.openxrtest/.SpatialRaycastActivity \
  -a android.intent.action.MAIN -c com.oculus.intent.category.VR
```

The Release APK is debug-signed. `questPrototype` compiles arm64 only and skips
the renderer's copy-to-distribution finalizers. It does not replace ReportCam,
publish a package, or submit an EAS build. Prototype native rebuilds measured
8–15 seconds after the initial native compilation (~1 minute 40 seconds).
Dependency downloads and a cold compiler cache may take longer.

Allow Spatial Data when prompted. Green is right controller/hand aim, cyan is
left, and white is head-forward. Trigger/pinch places a purple sphere; A undoes
and X clears. Placement uses the controller's `CLICK_DOWN` state, not its completed `onClick`:
Viro only generates a completed click when a virtual handler node received both
press and release. A real-world raycast has no such node. Keep this distinction
in the ReportCam integration, and ignore presses routed to virtual controls.
The panel reports placement/rejection reasons; `SurfaceTest` logs `PRESS`,
`PLACED` and `REJECTED` to separate input from raycast failures.

The test caps markers at 50. They last only in the current
tracking frame and are cleared when tracking is invalidated. They are not saved
anchors and are not recoverable after restart.

The manifest must declare `com.oculus.feature.PASSTHROUGH`. Without that feature,
the runtime does not expose passthrough even though surface queries can work.
The view must enable passthrough and the projection must retain transparent
background pixels. A two-layer frame in logs confirms submission, not visual
alignment or user acceptance.

## Native/JavaScript contract

`ViroViewOpenXR.configureEnvironmentRaycast(enabled, maxDistance, updateHz)`
configures the render-thread worker. Defaults are disabled, 5 metres, 20 Hz;
range is clamped to 0.2–20 metres and rate to 1–60 Hz. Native queries run on the
OpenXR rendering thread. Java/JS reads only cached JSON snapshots.

`getEnvironmentRaycastSnapshot(source)` accepts 0=head, 1=right, 4=left and returns
version 1, capability, readiness state, error code, source, tracking `epoch`,
`sampleId`, age and result status. States include unsupported, disabled,
initializing, ready, paused, error and unavailable. Configuration acknowledges
receipt, not readiness. Explicit reconfiguration retries a creation error.

Placeable results:

- `hit`: position, distance, orientation (x,y,z,w), normal and orientationValid=true.
- `hit_position_only`: position and distance, orientationValid=false. Orientation
  and normal are omitted. Suitable for dots; not surface-aligned decals.

`HIT_INVALID_ORIENTATION_META` explicitly guarantees a position, but its
orientation is undefined. Never read or substitute that orientation. Occluded,
out-of-FOV, untracked, stale and other invalid hits expose no position.
Foreground interactive virtual geometry blocks physical placement. Reticles and
markers must ignore event handling so they do not block themselves.

All coordinates are metres in the current OpenXR LOCAL tracking frame. Discard
markers whenever epoch changes (focus/tracking loss, reference-space change,
recenter, session teardown). Snapshot ages over 200 ms cannot be used. Consumers
must re-query on placement and reject an epoch different from their scene state.
The JS wrapper also includes bridge round-trip duration in the age check.

The Viro React package exposes `ViroEnvironmentRaycast.configure(viewTag, config)`
and `.snapshot(viewTag, source)`, using the tag returned by `useVRViewTag()`.
Only one poll should be in flight; 10–20 Hz is sufficient for a JS reticle.
Disable on scene exit. A missing module/old binary/unmounted navigator reports
unavailable rather than crashing. Range, rate, marker rendering, smoothing and
position-only acceptance can be tuned in JavaScript after the native API ships.

## Validation

Run the host lifecycle/hit-validation tests (clang++, unzip):

```sh
./android/openxrtest/host-tests/run.sh
```

These compile the actual helper against the vendored OpenXR headers with a fake
runtime; they cover asynchronous create/cancel/retry, invalid hit rejection,
position-only hits with NaN orientation, foreground UI occlusion, age, epoch,
tracking, range and unsupported devices. They do not establish physical accuracy.
The Viro React package has `__test__/environmentRaycast.test.ts` for delivery
staleness, malformed native data, unavailable views and configuration.

Observed on physical Quest 3 (2026-10-01): capability supported, live hits from
controller/hand/head sources, and user-confirmed reticle alignment. Passthrough
manifest fix submits two layers. Dot placement stability, hand-pinch placement,
recenter, sleep/resume and a genuinely unconfigured room still need explicit
hardware acceptance. No ReportCam integration/build or persistent anchors yet.

## Sources

- [OpenXR environment raycast contract](https://registry.khronos.org/OpenXR/specs/1.1/man/html/XrEnvironmentRaycastHitStatusMETA.html)
- [Full extension specification](https://raw.githubusercontent.com/KhronosGroup/OpenXR-Docs/main/specification/sources/chapters/extensions/meta/meta_environment_raycast.adoc)

OpenXR loader 1.1.58 is vendored under `android/openxr_sdk/maven`; the existing
1.1.49 headers did not define the new extension. The downloaded archive's SHA256
was checked against Maven Central before use.
