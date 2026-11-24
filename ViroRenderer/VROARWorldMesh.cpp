//
//  VROARWorldMesh.cpp
//  ViroRenderer
//
//  Copyright © 2024 Viro Media. All rights reserved.
//
//  Permission is hereby granted, free of charge, to any person obtaining
//  a copy of this software and associated documentation files (the
//  "Software"), to deal in the Software without restriction, including
//  without limitation the rights to use, copy, modify, merge, publish,
//  distribute, sublicense, and/or sell copies of the Software, and to
//  permit persons to whom the Software is furnished to do so, subject to
//  the following conditions:
//
//  The above copyright notice and this permission notice shall be included
//  in all copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
//  EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
//  MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
//  IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
//  CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
//  TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
//  SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#include "VROARWorldMesh.h"
#include "VROARDepthMesh.h"
#include "VROARFrame.h"
#include "VROARCamera.h"
#include "VROPhysicsWorld.h"
#include "VROPhysicsShape.h"
#include "VROPencil.h"
#include "VROLog.h"
#include "VROPlatformUtil.h"
#include "VROScene.h"
#include "VROPortal.h"
#include "VRONode.h"
#include "VROGeometry.h"
#include "VROGeometrySource.h"
#include "VROGeometryElement.h"
#include "VROMaterial.h"
#include "VROShapeUtils.h"
#include "VROData.h"
#include "VROShaderModifier.h"
#include "VROUniform.h"
#include "VROTime.h"
#include "VROSphere.h"
#include <btBulletDynamicsCommon.h>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>

void BulletRigidBodyDeleter::operator()(btRigidBody *body) const {
    if (!body) return;
    auto pw = physicsWorld.lock();
    if (pw) pw->removeRigidBody(body);
    delete body;
}

static VROWorldMeshSource sourceFromMeshTag(const std::string& tag) {
    if (tag == "lidar")     return VROWorldMeshSource::LiDAR;
    if (tag == "depth")     return VROWorldMeshSource::Depth;
    if (tag == "monocular") return VROWorldMeshSource::Monocular;
    if (tag == "plane")     return VROWorldMeshSource::Plane;
    return VROWorldMeshSource::Unknown;
}

const char *VROWorldMeshSourceToString(VROWorldMeshSource source) {
    switch (source) {
        case VROWorldMeshSource::LiDAR:     return "lidar";
        case VROWorldMeshSource::Depth:     return "depth";
        case VROWorldMeshSource::Monocular: return "monocular";
        case VROWorldMeshSource::Plane:     return "plane";
        case VROWorldMeshSource::Unknown:   break;
    }
    return "unknown";
}

VROARWorldMesh::VROARWorldMesh(std::shared_ptr<VROPhysicsWorld> physicsWorld)
    : _physicsWorld(physicsWorld) {
    // Time base for the coverage shader's per-vertex birth channel: seconds
    // since construction stay small enough for float32 precision, unlike
    // absolute epoch milliseconds.
    _coverageStartMs = VROTimeCurrentMillis();
}

VROARWorldMesh::~VROARWorldMesh() {
    removeFromPhysicsWorld();
}

void VROARWorldMesh::setConfig(const VROWorldMeshConfig& config) {
    // Flat vs smooth shading changes the coverage geometry LAYOUT
    // (de-indexed vs indexed) — force a rebuild on the next update.
    if (config.coverageFlatShading != _config.coverageFlatShading) {
        _lastCoverageTriangles = -1;
        for (auto& kv : _coverageChunks) {
            kv.second.digest = 0;
        }
    }
    bool visibilityChanged = config.coverageVisible != _config.coverageVisible;
    // The volume is built with the voxel size and block budget in force at its first frame. A room
    // fused at one resolution cannot be carried into another, so a change to either starts a new
    // one, on the next fused frame, at the new values. Silently keeping the old volume made both
    // settings dead after the first frame.
    const bool volumeChanged = config.voxelSize != _config.voxelSize
                            || config.maxMemoryMB != _config.maxMemoryMB;
    _config = config;
    if (visibilityChanged) {
        applyCoverageVisibility();
    }
    if (volumeChanged) {
        bool hadVolume;
        {
            std::lock_guard<std::mutex> lock(_volumeMutex);
            hadVolume = (bool)_volume;
        }
        if (hadVolume) {
            resetAccumulation();
            std::lock_guard<std::mutex> lock(_volumeMutex);
            _volume.reset();
        }
    }

    // Update physics properties on existing rigid body
    if (_rigidBody) {
        _rigidBody->setFriction(_config.friction);
        _rigidBody->setRestitution(_config.restitution);
    }
}

void VROARWorldMesh::applyCoverageVisibility() {
    // Visibility is orthogonal to enable/freeze: anchors keep flowing, the
    // snapshot keeps answering — only the skin (chunks + tint + frozen
    // display, all children of _coverageNode) leaves the screen. Rebuilds
    // pause too (see updateCoverageVisualChunks), which is most of the
    // point: scan bursts are thermally heavy already.
    bool hidden = !_config.coverageVisible;
    if (_coverageNode) {
        _coverageNode->setHidden(hidden);
    }
    if (!hidden) {
        // Catch up promptly: the next update tick rebuilds whatever
        // changed while the skin was off (digest comparison finds it).
        _lastCoverageBuildMs = 0;
    }
    pinfo("VROARWorldMesh: coverage skin %s (capture continues)",
          hidden ? "hidden" : "visible");
}

void VROARWorldMesh::setEnabled(bool enabled) {
    if (_enabled == enabled) {
        return;
    }
    _enabled = enabled;

    if (_enabled) {
        // If we have a mesh, add it to the physics world
        if (_currentMesh && _currentMesh->isValid() && _rigidBody) {
            addToPhysicsWorld();
        }
    } else {
        // Remove from physics world when disabled
        removeFromPhysicsWorld();
        // The coverage skin belongs to the enabled feature too — unless the
        // config asks to keep the last chunks as a FROZEN display (pairs
        // with turning ARKit scene reconstruction off to save power: the
        // anchors die natively, but our nodes are ours to keep).
        if (_config.coverageFreezeOnDisable && !_coverageChunks.empty()) {
            for (const auto& kv : _coverageChunks) {
                _frozenChunkIds.insert(kv.first);
            }
            pinfo("VROARWorldMesh: coverage frozen (%zu chunk(s) kept)", _coverageChunks.size());
        } else {
            teardownCoverage();
        }
    }

    pinfo("VROARWorldMesh: %s", _enabled ? "enabled" : "disabled");
}

void VROARWorldMesh::updateFromFrame(const std::unique_ptr<VROARFrame>& frame) {
    if (!_enabled || !frame) {
        return;
    }

    // Check if it's time for an update
    if (!shouldUpdate()) {
        return;
    }

    // Source priority:
    //  1. ARMeshAnchor  — persistent, LiDAR iOS 13.4+
    //  2. depth map     — LiDAR depth image or monocular
    //  3. plane anchors — non-LiDAR / non-Depth-API fallback
    std::shared_ptr<VROARDepthMesh> mesh = frame->generateMeshAnchorMesh();

    if (!mesh || !mesh->isValid()) {
        if (frame->hasDepthData()) {
            mesh = frame->generateDepthMesh(_config.stride, _config.minConfidence, _config.maxDepth);
        }
    }

    if (!mesh || !mesh->isValid()) {
        // Depth is not continuous on every device. ARCore's motion-stereo estimate drops out for a
        // frame at a time — measured on a Xiaomi 24117RN76L, several times a second — and on those
        // frames the plane fallback is the only source left. Replacing a room that is already fused
        // with a handful of plane polygons made the published mesh flicker between the two: 90,532
        // vertices one frame and 41 the next, with the physics body and getWorldMeshStats()
        // following it down, and a VPS Lite snapshot taken in one of those gaps uploading the
        // polygons instead of the room. The volume still holds the room, so keep publishing it and
        // wait for depth to come back. resetWorldMesh() is how an app starts over.
        if (_lastMeshWasAccumulated) {
            _lastUpdateTimeMs = getCurrentTimeMs();
            return;
        }

        mesh = frame->generatePlaneMesh();
        // Falling back to plane anchors is a different product: flat polygons where the app asked
        // for a surface. It used to happen silently, so an app could not tell the two apart.
        if (mesh && mesh->isValid() && _lastReportedSource != VROWorldMeshSource::Plane) {
            pinfo("VROARWorldMesh: no mesh anchors and no depth image; falling back to AR plane "
                  "anchors. getWorldMeshStats().source reports \"plane\".");
        }
    }

    if (mesh && mesh->isValid()) {
        VROWorldMeshSource source = sourceFromMeshTag(mesh->getSource());
        if (source != _lastReportedSource) {
            pinfo("VROARWorldMesh: mesh source is now \"%s\"", VROWorldMeshSourceToString(source));
            _lastReportedSource = source;
        }
        _lastDepthTimeMs = getCurrentTimeMs();

        if (shouldFuse(source) && fuseFrame(mesh, frame)) {
            // The fused surface replaces this frame's on the next pass, from the background task.
            _lastUpdateTimeMs = getCurrentTimeMs();
            return;
        }

        // Mesh anchors are accumulated too — ARKit does it, which is exactly why shouldFuse()
        // leaves them alone. The app is asking whether the mesh covers more than the current view,
        // not which code fused it, so reporting false here told an iPhone with LiDAR that its
        // working, persistent mesh was single-frame.
        _lastMeshWasAccumulated = (source == VROWorldMeshSource::LiDAR);
        applyMeshToPhysics(mesh);
        notifySubscribers(mesh);
        dispatchCoverageUpdate(frame, mesh);
    } else if (isMeshStale()) {
        pinfo("VROARWorldMesh: no mesh source available, mesh is stale");
    }

    _lastUpdateTimeMs = getCurrentTimeMs();
}

void VROARWorldMesh::dispatchCoverageUpdate(const std::unique_ptr<VROARFrame>& frame,
                                            std::shared_ptr<VROARDepthMesh> mergedMesh) {
    if (!_config.coverageDrawEnabled) {
        teardownCoverage();
        return;
    }
    // Prefer the incremental per-anchor path (LiDAR): only changed anchors
    // rebuild, so new area appears the moment ARKit delivers it. Depth and
    // plane sources have no anchors and keep the whole-mesh fallback.
    std::vector<VROARFrame::VROARMeshChunk> chunks = frame->generateMeshAnchorChunks();
    if (!chunks.empty()) {
        updateCoverageVisualChunks(chunks);
    } else {
        // Source switched chunks -> merged: chunk nodes would double-render.
        if (!_coverageChunks.empty()) {
            teardownCoverage();
        }
        updateCoverageVisual(mergedMesh);
    }
}

void VROARWorldMesh::forceUpdate(const std::unique_ptr<VROARFrame>& frame) {
    if (!_enabled || !frame) {
        return;
    }

    std::shared_ptr<VROARDepthMesh> mesh = frame->generateMeshAnchorMesh();

    if (!mesh || !mesh->isValid()) {
        if (frame->hasDepthData()) {
            mesh = frame->generateDepthMesh(_config.stride, _config.minConfidence, _config.maxDepth);
        }
    }

    if (!mesh || !mesh->isValid()) {
        mesh = frame->generatePlaneMesh();
    }

    if (mesh && mesh->isValid()) {
        _lastDepthTimeMs = getCurrentTimeMs();
        _lastUpdateTimeMs = getCurrentTimeMs();
        applyMeshToPhysics(mesh);
        notifySubscribers(mesh);
        dispatchCoverageUpdate(frame, mesh);
    }
}

void VROARWorldMesh::setCurrentMesh(std::shared_ptr<VROARDepthMesh> mesh) {
    std::lock_guard<std::mutex> lock(_currentMeshMutex);
    _currentMesh = std::move(mesh);
}

void VROARWorldMesh::applyMeshToPhysics(std::shared_ptr<VROARDepthMesh> mesh) {
    // Remove old body immediately on the render thread (fast — just unlinking). This also bumps
    // _physicsGeneration, so any build still in flight for an older mesh drops itself.
    removeFromPhysicsWorld();
    setCurrentMesh(mesh);
    const uint64_t physicsGeneration = _physicsGeneration;

    // Simplify for physics. Vertex clustering (gap-free) takes priority over stride decimation.
    std::shared_ptr<VROARDepthMesh> physicsMesh = mesh;
    if (_config.physicsCellSize > 0.0f) {
        auto clustered = clusterMesh(mesh, _config.physicsCellSize);
        if (clustered && clustered->getTriangleCount() > 0) {
            physicsMesh = clustered;
        }
        // If clustering collapsed all triangles (e.g. dense ARCore depth grid with
        // vertices closer than cellSize), fall through to the original mesh so
        // physics still gets a shape. Stride decimation applies below if configured.
    }
    if (_config.physicsMaxTriangles > 0 &&
               mesh->getTriangleCount() > _config.physicsMaxTriangles) {
        physicsMesh = decimateMesh(mesh, _config.physicsMaxTriangles);
        pinfo("VROARWorldMesh: decimated physics mesh from %d to %d triangles",
              mesh->getTriangleCount(), physicsMesh->getTriangleCount());
    }

    pinfo("VROARWorldMesh: updated mesh with %d vertices, %d triangles",
          mesh->getVertexCount(), mesh->getTriangleCount());

    // ── Async BVH construction ────────────────────────────────────────────────
    // btBvhTriangleMeshShape construction is O(n log n) and can take 200–400 ms
    // for dense LiDAR meshes, blocking the render thread and causing ARKit to
    // back up retaining ARFrames. Move it to a background thread; marshal only
    // the rigid-body creation and physics-world insertion back to render thread.
    std::weak_ptr<VROARWorldMesh> weakSelf = shared_from_this();
    auto vertices = physicsMesh->getVertices();
    auto indices  = physicsMesh->getIndices();
    float friction    = _config.friction;
    float restitution = _config.restitution;
    std::weak_ptr<VROPhysicsWorld> weakPhysicsWorld = _physicsWorld;

    VROPlatformDispatchAsyncBackground([weakSelf, vertices, indices, physicsGeneration,
                                        friction, restitution, weakPhysicsWorld]() {
        // Build the expensive BVH on the background thread.
        auto shape = std::make_shared<VROPhysicsShape>(vertices, indices);
        if (!shape->getBulletShape()) {
            pwarn("VROARWorldMesh: failed to create physics shape (background)");
            return;
        }

        // Marshal rigid-body creation + physics-world insertion back to render thread.
        VROPlatformDispatchAsyncRenderer([weakSelf, shape, friction, restitution,
                                          weakPhysicsWorld, physicsGeneration]() {
            auto self = weakSelf.lock();
            if (!self) return;
            // Abort if the world mesh was disabled, or if a newer mesh, a reset or a disable tore
            // the body down since this build started: installing it now would bring back a room
            // the app cleared, or replace a newer body that is already in the world.
            if (!self->_enabled || self->_physicsGeneration != physicsGeneration) return;

            self->_physicsShape = shape;

            btTransform transform;
            transform.setIdentity();
            self->_motionState = std::unique_ptr<btDefaultMotionState>(
                new btDefaultMotionState(transform));

            btRigidBody::btRigidBodyConstructionInfo rbInfo(
                0.0f, self->_motionState.get(),
                shape->getBulletShape(), btVector3(0, 0, 0));

            self->_rigidBody = std::unique_ptr<btRigidBody, BulletRigidBodyDeleter>(
                new btRigidBody(rbInfo), BulletRigidBodyDeleter{weakPhysicsWorld});
            self->_rigidBody->setFriction(friction);
            self->_rigidBody->setRestitution(restitution);
            self->_rigidBody->setCollisionFlags(
                self->_rigidBody->getCollisionFlags() | btCollisionObject::CF_STATIC_OBJECT);

            // Make the body nameable from the physics world. There is no VROPhysicsBody here, so
            // the user index says what this is and the user pointer carries the tag to report;
            // VROPhysicsWorld::computeCollisions checks the index before reading either. The
            // string is owned by _config, which outlives the body it is attached to.
            self->_rigidBody->setUserIndex(kVROPhysicsUserIndexWorldMesh);
            self->_rigidBody->setUserPointer(&self->_config.collisionTag);

            self->addToPhysicsWorld();
        });
    });
}

void VROARWorldMesh::addToPhysicsWorld() {
    if (!_rigidBody) {
        pinfo("VROARWorldMesh::addToPhysicsWorld - no rigid body");
        return;
    }
    if (_isAddedToPhysicsWorld) {
        return;  // already in world — removeFromPhysicsWorld() must be called first
    }

    std::shared_ptr<VROPhysicsWorld> physicsWorld = _physicsWorld.lock();
    if (physicsWorld) {
        physicsWorld->addRigidBody(_rigidBody.get());
        _isAddedToPhysicsWorld = true;
        pinfo("VROARWorldMesh::addToPhysicsWorld - added rigid body to physics world");
    } else {
        pwarn("VROARWorldMesh::addToPhysicsWorld - physics world is null!");
    }
}

void VROARWorldMesh::removeFromPhysicsWorld() {
    ++_physicsGeneration;
    _isAddedToPhysicsWorld = false;
    // BulletRigidBodyDeleter removes the body from the world before deleting it.
    _rigidBody.reset();
    _motionState.reset();
    _physicsShape = nullptr;
}

bool VROARWorldMesh::shouldFuse(VROWorldMeshSource source) const {
    // Mesh anchors already persist: ARKit fuses them, and re-fusing its output would only blur it.
    // Plane polygons are not samples of a surface, so there is nothing to average.
    return _config.accumulate
        && (source == VROWorldMeshSource::Depth || source == VROWorldMeshSource::Monocular);
}

bool VROARWorldMesh::fuseFrame(std::shared_ptr<VROARDepthMesh> frameMesh,
                               const std::unique_ptr<VROARFrame> &frame) {
    if (!frameMesh || !frame) return false;

    std::shared_ptr<VROARCamera> camera = frame->getCamera();
    if (!camera) return false;

    // Integrating across a relocalisation drags the old room onto the new origin. ARCore reports
    // Limited while it recovers, so wait for Normal rather than smearing the volume.
    //
    // Reported as handled, not as a fall-through: returning false would send the caller down the
    // single-frame path, which replaces the whole accumulated room with this one view — the very
    // thing the gate exists to prevent. The room already fused stays on screen until tracking
    // recovers, which is also what the wearer expects to see.
    if (camera->getTrackingState() != VROARTrackingState::Normal) {
        return _lastMeshWasAccumulated;
    }

    // One fusion at a time. The work outlasts the update interval on a large room, and queueing a
    // second pass behind it would only build a backlog of stale frames.
    bool expected = false;
    if (!_fusionInFlight.compare_exchange_strong(expected, true)) {
        return true;   // handled: this frame is dropped on purpose, not fallen through
    }

    const VROVector3f cameraPosition = camera->getPosition();
    std::vector<VROVector3f> points = frameMesh->getVertices();
    std::vector<float> confidences = frameMesh->getConfidences();
    // Read here, on the render thread that writes them: the background task must not read
    // _config while setConfig() may be assigning it.
    const float voxelSize = _config.voxelSize;
    const int maxMemoryMB = _config.maxMemoryMB;
    // The fused surface keeps the tag of what it was fused from, so getWorldMeshStats().source
    // says "monocular" for estimated depth instead of claiming a depth sensor.
    const std::string sourceTag = frameMesh->getSource();
    // A reset between here and the integration below must also drop this frame: it belongs to the
    // room being cleared, not to the next scan.
    const uint64_t capturedGeneration = _fusionGeneration.load();

    std::weak_ptr<VROARWorldMesh> weakSelf = shared_from_this();
    VROPlatformDispatchAsyncBackground([weakSelf, points, confidences, cameraPosition, voxelSize,
                                        maxMemoryMB, sourceTag, capturedGeneration]() {
        std::shared_ptr<VROARWorldMesh> self = weakSelf.lock();
        if (!self) return;

        std::vector<VROVector3f> vertices;
        std::vector<float> outConfidences;
        std::vector<int> indices;
        // Read inside the same lock as the extraction, so it describes the volume these vertices
        // actually came from. A reset that lands afterwards changes it, and the render-thread
        // continuation below drops this surface instead of restoring the cleared room.
        uint64_t generation;
        {
            std::lock_guard<std::mutex> lock(self->_volumeMutex);
            if (self->_fusionGeneration.load() != capturedGeneration) {
                self->_fusionInFlight = false;
                return;
            }
            if (!self->_volume) {
                const size_t blockBytes = VROTSDFVolume::getBytesPerBlock();
                const size_t maxBlocks =
                    std::max<size_t>(1, ((size_t)std::max(1, maxMemoryMB) << 20) / blockBytes);
                self->_volume.reset(new VROTSDFVolume(voxelSize, voxelSize * 3.0f, maxBlocks));
            }
            self->_volume->integrate(points, confidences, cameraPosition);
            if (self->_volume->consumeDirty()) {
                self->_volume->extractSurface(&vertices, &outConfidences, &indices);
            }
            generation = self->_fusionGeneration.load();
        }

        if (vertices.empty() || indices.empty()) {
            self->_fusionInFlight = false;
            return;
        }

        VROPlatformDispatchAsyncRenderer([weakSelf, vertices, outConfidences, indices, generation,
                                          sourceTag]() {
            std::shared_ptr<VROARWorldMesh> self = weakSelf.lock();
            if (!self) return;
            if (self->_fusionGeneration.load() != generation) {
                // Reset while this was in flight. These vertices describe the room the app just
                // cleared, so they go nowhere.
                self->_fusionInFlight = false;
                return;
            }
            auto fused = std::make_shared<VROARDepthMesh>(
                std::vector<VROVector3f>(vertices),
                std::vector<int>(indices),
                std::vector<float>(outConfidences),
                sourceTag);
            if (fused->isValid()) {
                self->_lastMeshWasAccumulated = true;
                self->applyMeshToPhysics(fused);
                self->notifySubscribers(fused);
            }
            self->_fusionInFlight = false;
        });
    });

    return true;
}

void VROARWorldMesh::resetAccumulation() {
    {
        std::lock_guard<std::mutex> lock(_volumeMutex);
        if (_volume) _volume->reset();
        ++_fusionGeneration;
    }

    // Emptying the volume is only half of a reset. _currentMesh still holds the room fused out of
    // it, and that is what getStats() reports, what the physics body collides with, and — the one
    // that matters — what serializeCurrentMesh() uploads. Leaving it behind meant a snapshot taken
    // after a reset attached the *previous* room to the cloud anchor.
    removeFromPhysicsWorld();
    setCurrentMesh(nullptr);
    _lastMeshWasAccumulated = false;

    // Say so now rather than letting the app read the old counts until the next frame lands. The
    // subscriber callbacks take a mesh and there is none, so only the stats callback fires.
    if (_updateCallback) {
        _updateCallback(getStats());
    }
}

VROWorldMeshStats VROARWorldMesh::getStats() const {
    VROWorldMeshStats stats;

    if (_currentMesh && _currentMesh->isValid()) {
        stats.vertexCount = _currentMesh->getVertexCount();
        stats.triangleCount = _currentMesh->getTriangleCount();
        stats.averageConfidence = _currentMesh->getAverageConfidence();
        stats.source = sourceFromMeshTag(_currentMesh->getSource());
        stats.accumulated = _lastMeshWasAccumulated;
    }

    stats.lastUpdateTimeMs = _lastUpdateTimeMs;
    stats.isStale = isMeshStale();

    return stats;
}

double VROARWorldMesh::getCurrentTimeMs() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<double>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()
    );
}

bool VROARWorldMesh::shouldUpdate() const {
    double currentTime = getCurrentTimeMs();
    return (currentTime - _lastUpdateTimeMs) >= _config.updateIntervalMs;
}

bool VROARWorldMesh::isMeshStale() const {
    if (_lastDepthTimeMs == 0) {
        return false;  // Never had depth data, not "stale"
    }
    double currentTime = getCurrentTimeMs();
    return (currentTime - _lastDepthTimeMs) > _config.meshPersistenceMs;
}

VROWorldMeshSubscriberId VROARWorldMesh::subscribe(VROWorldMeshSubscriberCallback callback,
                                                    VROWorldMeshSubscriberOptions options) {
    std::lock_guard<std::mutex> lock(_subscriberMutex);
    VROWorldMeshSubscriberId id = _nextSubscriberId++;
    _subscribers[id] = { std::move(callback), options };
    return id;
}

void VROARWorldMesh::unsubscribe(VROWorldMeshSubscriberId id) {
    std::lock_guard<std::mutex> lock(_subscriberMutex);
    _subscribers.erase(id);
}

std::shared_ptr<VROARDepthMesh> VROARWorldMesh::decimateMesh(
    std::shared_ptr<VROARDepthMesh> mesh, int maxTriangles)
{
    int totalTriangles = mesh->getTriangleCount();
    if (totalTriangles <= maxTriangles) {
        return mesh;
    }

    const std::vector<int>& srcIndices = mesh->getIndices();
    int stride = totalTriangles / maxTriangles;

    std::vector<int> newIndices;
    newIndices.reserve((size_t)maxTriangles * 3);

    for (int t = 0; t < totalTriangles && (int)(newIndices.size() / 3) < maxTriangles; t += stride) {
        newIndices.push_back(srcIndices[t * 3 + 0]);
        newIndices.push_back(srcIndices[t * 3 + 1]);
        newIndices.push_back(srcIndices[t * 3 + 2]);
    }

    return std::make_shared<VROARDepthMesh>(
        mesh->getVertices(),
        std::move(newIndices),
        mesh->getConfidences(),
        mesh->getSource()
    );
}

std::shared_ptr<VROARDepthMesh> VROARWorldMesh::clusterMesh(
    std::shared_ptr<VROARDepthMesh> mesh, float cellSize)
{
    if (cellSize <= 0.0f) return mesh;

    const std::vector<VROVector3f>& verts = mesh->getVertices();
    const std::vector<int>&         idxs  = mesh->getIndices();
    if (verts.empty() || idxs.empty()) return mesh;

    // Compute bounding box
    VROVector3f lo(verts[0]), hi(verts[0]);
    for (const auto& v : verts) {
        lo.x = std::min(lo.x, v.x); lo.y = std::min(lo.y, v.y); lo.z = std::min(lo.z, v.z);
        hi.x = std::max(hi.x, v.x); hi.y = std::max(hi.y, v.y); hi.z = std::max(hi.z, v.z);
    }

    // Map each vertex to its grid cell; keep one representative per cell.
    // Encode (ix, iy, iz) into a 64-bit key (max grid 2^20 per axis ≈ 1km at 1mm cells).
    std::unordered_map<uint64_t, int> cellToRep;
    cellToRep.reserve(verts.size() / 4);

    std::vector<VROVector3f> newVerts;
    newVerts.reserve(verts.size() / 4);

    std::vector<int> vertToRep(verts.size(), -1);

    for (int i = 0; i < (int)verts.size(); ++i) {
        int ix = (int)((verts[i].x - lo.x) / cellSize);
        int iy = (int)((verts[i].y - lo.y) / cellSize);
        int iz = (int)((verts[i].z - lo.z) / cellSize);
        uint64_t key = ((uint64_t)(ix & 0xFFFFF) << 40)
                     | ((uint64_t)(iy & 0xFFFFF) << 20)
                     |  (uint64_t)(iz & 0xFFFFF);

        auto it = cellToRep.find(key);
        if (it == cellToRep.end()) {
            int repIdx = (int)newVerts.size();
            cellToRep[key] = repIdx;
            newVerts.push_back(verts[i]);
            vertToRep[i] = repIdx;
        } else {
            vertToRep[i] = it->second;
        }
    }

    // Rebuild index buffer; drop degenerate triangles (2+ verts in same cell).
    std::vector<int> newIdxs;
    newIdxs.reserve(idxs.size());

    for (int t = 0; t < (int)idxs.size(); t += 3) {
        int r0 = vertToRep[idxs[t]];
        int r1 = vertToRep[idxs[t + 1]];
        int r2 = vertToRep[idxs[t + 2]];
        if (r0 == r1 || r1 == r2 || r0 == r2) continue;
        newIdxs.push_back(r0);
        newIdxs.push_back(r1);
        newIdxs.push_back(r2);
    }

    pinfo("VROARWorldMesh: clustered mesh from %d to %d triangles (cellSize=%.2fm)",
          (int)(idxs.size() / 3), (int)(newIdxs.size() / 3), cellSize);

    return std::make_shared<VROARDepthMesh>(
        std::move(newVerts),
        std::move(newIdxs),
        std::vector<float>(),
        mesh->getSource()
    );
}

void VROARWorldMesh::notifySubscribers(std::shared_ptr<VROARDepthMesh> mesh) {
    VROWorldMeshStats stats = getStats();

    if (_updateCallback) {
        _updateCallback(stats);
    }

    if (_subscribers.empty()) {
        return;
    }

    VROWorldMeshUpdate update;
    update.mesh   = mesh;
    update.stats  = stats;
    update.source = sourceFromMeshTag(mesh->getSource());

    // Snapshot under lock, fire outside to avoid re-entrant deadlock
    decltype(_subscribers) snapshot;
    {
        std::lock_guard<std::mutex> lock(_subscriberMutex);
        snapshot = _subscribers;
    }
    for (auto& kv : snapshot) {
        const VROWorldMeshSubscriberOptions& opts = kv.second.second;
        if (opts.maxTriangles > 0 && mesh->getTriangleCount() > opts.maxTriangles) {
            VROWorldMeshUpdate decimatedUpdate = update;
            decimatedUpdate.mesh = decimateMesh(mesh, opts.maxTriangles);
            kv.second.first(decimatedUpdate);
        } else {
            kv.second.first(update);
        }
    }
}

namespace {
    /*
     Collects each edge of a triangle mesh once. Interior edges are shared by two triangles, so
     drawing per-triangle paints half of them twice; de-duplicating is what makes an edge budget
     mean what it says. Returns the count even when it overflows `budget`, so the caller can tell
     how far over it is.
     */
    size_t collectUniqueEdges(const std::vector<VROVector3f>& vertices,
                              const std::vector<int>& indices,
                              size_t budget,
                              std::vector<std::pair<VROVector3f, VROVector3f>> *out) {
        std::unordered_set<uint64_t> seen;
        seen.reserve(indices.size());
        size_t count = 0;

        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            const int tri[3] = { indices[i], indices[i + 1], indices[i + 2] };
            if (tri[0] < 0 || tri[0] >= (int)vertices.size() ||
                tri[1] < 0 || tri[1] >= (int)vertices.size() ||
                tri[2] < 0 || tri[2] >= (int)vertices.size()) {
                continue;
            }
            for (int e = 0; e < 3; ++e) {
                int a = tri[e];
                int b = tri[(e + 1) % 3];
                if (a == b) continue;                       // degenerate
                uint64_t key = (a < b)
                    ? ((uint64_t)a << 32) | (uint32_t)b
                    : ((uint64_t)b << 32) | (uint32_t)a;
                if (!seen.insert(key).second) continue;     // already drawn from the other triangle
                ++count;
                if (out && out->size() < budget) {
                    out->emplace_back(vertices[a], vertices[b]);
                }
            }
        }
        return count;
    }
}

void VROARWorldMesh::rebuildDebugWireframe() {
    _debugEdges.clear();
    _debugEdgeSource = _currentMesh;
    if (!_currentMesh || !_currentMesh->isValid()) {
        return;
    }

    const size_t budget = (size_t)std::max(1, _config.debugDrawMaxEdges);

    // Simplify by clustering rather than by dropping triangles. Stride decimation used to keep
    // every Nth triangle and discard its neighbours, so a LiDAR room came out as loose triangles
    // scattered in the air instead of a surface. Clustering keeps the surface connected.
    std::shared_ptr<VROARDepthMesh> mesh = _currentMesh;
    if (_config.debugDrawCellSize > 0.0f) {
        auto clustered = clusterMesh(mesh, _config.debugDrawCellSize);
        if (clustered && clustered->getTriangleCount() > 0) {
            mesh = clustered;
        }

        // Still over budget: grow the cells. Edge count falls roughly with the square of the cell
        // size (edges scale with surface area / cell²), so one scaled retry usually lands it.
        size_t edges = collectUniqueEdges(mesh->getVertices(), mesh->getIndices(), 0, nullptr);
        if (edges > budget) {
            float scale = std::sqrt((float)edges / (float)budget);
            auto coarser = clusterMesh(_currentMesh, _config.debugDrawCellSize * scale);
            if (coarser && coarser->getTriangleCount() > 0) {
                mesh = coarser;
            }
        }
    }

    _debugEdges.reserve(budget);
    size_t total = collectUniqueEdges(mesh->getVertices(), mesh->getIndices(), budget, &_debugEdges);
    if (total > _debugEdges.size()) {
        // Whatever is left is drawn in mesh order, which is contiguous, so the part that does show
        // reads as a surface rather than as specks.
        pinfo("VROARWorldMesh: wireframe capped at %d of %d edges (raise debugDrawMaxEdges or "
              "debugDrawCellSize)", (int)_debugEdges.size(), (int)total);
    }
}

void VROARWorldMesh::debugDraw(std::shared_ptr<VROPencil> pencil) {
    if (!pencil || !_config.debugDrawEnabled || !_currentMesh || !_currentMesh->isValid()) {
        return;
    }

    // Rebuilding costs a clustering pass and a hash of every edge, so it happens when the mesh
    // changes — at updateIntervalMs — not on every render frame.
    if (_debugEdgeSource != _currentMesh) {
        rebuildDebugWireframe();
    }

    pencil->setDepthTestEnabled(_config.debugDrawDepthTest);
    pencil->setBrushThickness(_config.debugDrawLineThickness);

    for (const auto& edge : _debugEdges) {
        pencil->draw(edge.first, edge.second);
    }
}

// ─── WS-C: mesh snapshot serialization ────────────────────────────────────────

namespace {
    constexpr uint8_t kMeshSnapshotMagic[4] = {'R', 'V', 'W', 'M'};
    constexpr uint8_t kMeshSnapshotVersion = 1;

    void appendU32(std::vector<uint8_t>& out, uint32_t v) {
        out.push_back((uint8_t)(v & 0xFF));
        out.push_back((uint8_t)((v >> 8) & 0xFF));
        out.push_back((uint8_t)((v >> 16) & 0xFF));
        out.push_back((uint8_t)((v >> 24) & 0xFF));
    }

    void appendFloat(std::vector<uint8_t>& out, float v) {
        uint32_t bits;
        memcpy(&bits, &v, sizeof(bits));
        appendU32(out, bits);
    }

    void appendI32(std::vector<uint8_t>& out, int32_t v) {
        uint32_t bits;
        memcpy(&bits, &v, sizeof(bits));
        appendU32(out, bits);
    }

    bool readU32(const std::vector<uint8_t>& in, size_t offset, uint32_t& out) {
        if (offset + 4 > in.size()) return false;
        out = (uint32_t)in[offset] | ((uint32_t)in[offset + 1] << 8) |
              ((uint32_t)in[offset + 2] << 16) | ((uint32_t)in[offset + 3] << 24);
        return true;
    }

    bool readFloat(const std::vector<uint8_t>& in, size_t offset, float& out) {
        uint32_t bits;
        if (!readU32(in, offset, bits)) return false;
        memcpy(&out, &bits, sizeof(out));
        return true;
    }

    bool readI32(const std::vector<uint8_t>& in, size_t offset, int32_t& out) {
        uint32_t bits;
        if (!readU32(in, offset, bits)) return false;
        memcpy(&out, &bits, sizeof(out));
        return true;
    }
}

std::vector<uint8_t> VROARWorldMesh::serializeCurrentMesh(const VROMatrix4f& locationTransform) const {
    // Called from the UI thread on Android. Hold our own reference for the whole serialisation:
    // the render thread may replace _currentMesh at any moment, and the vectors read below belong
    // to the mesh, not to us.
    const std::shared_ptr<VROARDepthMesh> mesh = getCurrentMesh();
    if (!mesh || !mesh->isValid()) {
        return {};
    }

    const std::vector<VROVector3f>& vertices    = mesh->getVertices();
    const std::vector<float>&       confidences  = mesh->getConfidences();
    const std::vector<int>&         indices      = mesh->getIndices();

    const uint32_t vertexCount   = (uint32_t)vertices.size();
    const uint32_t triangleCount = (uint32_t)(indices.size() / 3);

    std::vector<uint8_t> out;
    out.reserve(13 + vertexCount * (3 * 4 + 4) + triangleCount * 3 * 4);

    out.insert(out.end(), kMeshSnapshotMagic, kMeshSnapshotMagic + 4);
    out.push_back(kMeshSnapshotVersion);
    appendU32(out, vertexCount);
    appendU32(out, triangleCount);

    // Store relative to locationTransform, not raw world space — see header
    // doc comment: a resolve on another device has an unrelated world origin.
    const VROMatrix4f worldToLocal = locationTransform.invert();
    for (const VROVector3f& v : vertices) {
        VROVector3f local = worldToLocal.multiply(v);
        appendFloat(out, local.x);
        appendFloat(out, local.y);
        appendFloat(out, local.z);
    }
    // confidences.size() should equal vertices.size(), but guard against any
    // mismatch rather than reading out of bounds.
    for (uint32_t i = 0; i < vertexCount; ++i) {
        appendFloat(out, i < confidences.size() ? confidences[i] : 1.0f);
    }
    for (uint32_t i = 0; i < triangleCount * 3; ++i) {
        appendI32(out, (int32_t)indices[i]);
    }

    return out;
}

std::shared_ptr<VROARDepthMesh> VROARWorldMesh::loadMeshSnapshot(const std::vector<uint8_t>& data,
                                                                  const VROMatrix4f& resolvedTransform) {
    if (data.size() < 13 ||
        data[0] != kMeshSnapshotMagic[0] || data[1] != kMeshSnapshotMagic[1] ||
        data[2] != kMeshSnapshotMagic[2] || data[3] != kMeshSnapshotMagic[3] ||
        data[4] != kMeshSnapshotVersion) {
        pwarn("VROARWorldMesh::loadMeshSnapshot: bad magic/version");
        return nullptr;
    }

    uint32_t vertexCount = 0, triangleCount = 0;
    if (!readU32(data, 5, vertexCount) || !readU32(data, 9, triangleCount)) {
        return nullptr;
    }

    size_t offset = 13;
    const size_t verticesBytes    = (size_t)vertexCount * 3 * 4;
    const size_t confidencesBytes = (size_t)vertexCount * 4;
    const size_t indicesBytes     = (size_t)triangleCount * 3 * 4;
    if (data.size() < offset + verticesBytes + confidencesBytes + indicesBytes) {
        pwarn("VROARWorldMesh::loadMeshSnapshot: truncated data");
        return nullptr;
    }

    std::vector<VROVector3f> vertices;
    vertices.reserve(vertexCount);
    for (uint32_t i = 0; i < vertexCount; ++i) {
        float x, y, z;
        readFloat(data, offset, x);      offset += 4;
        readFloat(data, offset, y);      offset += 4;
        readFloat(data, offset, z);      offset += 4;
        // Stored relative to the original host's locationTransform; bring it
        // into this session's world space via the resolved transform.
        vertices.push_back(resolvedTransform.multiply(VROVector3f(x, y, z)));
    }

    std::vector<float> confidences;
    confidences.reserve(vertexCount);
    for (uint32_t i = 0; i < vertexCount; ++i) {
        float c;
        readFloat(data, offset, c);      offset += 4;
        confidences.push_back(c);
    }

    std::vector<int> indices;
    indices.reserve((size_t)triangleCount * 3);
    for (uint32_t i = 0; i < triangleCount * 3; ++i) {
        int32_t idx;
        readI32(data, offset, idx);      offset += 4;
        indices.push_back(idx);
    }

    return std::make_shared<VROARDepthMesh>(std::move(vertices), std::move(indices),
                                             std::move(confidences), "snapshot");
}

// ─── WS-C: resolved (static) mesh attach — physics + visual occlusion ─────────

void VROARWorldMesh::attachResolvedMesh(std::shared_ptr<VROARDepthMesh> mesh,
                                         std::shared_ptr<VROScene> scene) {
    if (!mesh || !mesh->isValid()) {
        pwarn("VROARWorldMesh::attachResolvedMesh: invalid mesh, ignoring");
        return;
    }
    // applyMeshToPhysics()'s async physics-body creation silently aborts if
    // _enabled is false (see the render-thread callback above) — the world
    // mesh feature must be turned on for a resolved mesh to take physical
    // effect, same as the live mesh. Fail loudly here instead of a silent
    // no-op three threads deep.
    if (!_enabled) {
        pwarn("VROARWorldMesh::attachResolvedMesh: world mesh is disabled "
              "(call setEnabled(true) first) — ignoring resolved mesh");
        return;
    }

    // Physics: identical pipeline to the live mesh (clustering/decimation +
    // async BVH construction) — see applyMeshToPhysics() above.
    applyMeshToPhysics(mesh);

    // Visual occlusion: new static geometry, depth-only material.
    if (scene) {
        std::shared_ptr<VROGeometry> occlusionGeometry = buildOcclusionGeometry(mesh);
        if (occlusionGeometry) {
            std::shared_ptr<VRONode> node = std::make_shared<VRONode>();
            node->setGeometry(occlusionGeometry);
            scene->getRootNode()->addChildNode(node);
        } else {
            pwarn("VROARWorldMesh::attachResolvedMesh: failed to build occlusion geometry");
        }
    }
}

std::shared_ptr<VROGeometry> VROARWorldMesh::buildOcclusionGeometry(std::shared_ptr<VROARDepthMesh> mesh) {
    if (!mesh || !mesh->isValid()) {
        return nullptr;
    }

    const std::vector<VROVector3f>& vertices = mesh->getVertices();
    const std::vector<int>&         indices  = mesh->getIndices();
    if (vertices.empty() || indices.empty()) {
        return nullptr;
    }

    // Depth-only occlusion material: writes depth, no color output — the
    // mesh is never itself visible but still z-tests virtual content behind
    // it. Unlit (Constant) since color never reaches the screen anyway.
    std::shared_ptr<VROMaterial> material = std::make_shared<VROMaterial>();
    material->setColorWriteMask(VROColorMaskNone);
    material->setWritesToDepthBuffer(true);
    material->setReadsFromDepthBuffer(true);
    material->setCullMode(VROCullMode::None);
    material->setLightingModel(VROLightingModel::Constant);

    // Build interleaved position/uv/normal/tangent layout expected by
    // VROShapeUtilBuildGeometrySources (same helper VROBox uses). UVs/tangents
    // are unused by an occlusion-only material; normals are a placeholder
    // direction — real per-vertex normals would require averaging adjacent
    // face normals across the shared-index depth mesh, which buys nothing
    // here since color output (and therefore lighting) never reaches the screen.
    size_t numVertices = vertices.size();
    std::vector<VROShapeVertexLayout> layout(numVertices);
    for (size_t i = 0; i < numVertices; ++i) {
        layout[i].x = vertices[i].x;
        layout[i].y = vertices[i].y;
        layout[i].z = vertices[i].z;
        layout[i].u = 0.f;
        layout[i].v = 0.f;
        layout[i].nx = 0.f;
        layout[i].ny = 1.f;
        layout[i].nz = 0.f;
        layout[i].tx = 1.f;
        layout[i].ty = 0.f;
        layout[i].tz = 0.f;
        layout[i].tw = 1.f;
    }

    std::shared_ptr<VROData> vertexData = std::make_shared<VROData>(
        (void *)layout.data(), (int)(sizeof(VROShapeVertexLayout) * numVertices));
    std::vector<std::shared_ptr<VROGeometrySource>> sources =
        VROShapeUtilBuildGeometrySources(vertexData, numVertices);

    std::shared_ptr<VROData> indexData = std::make_shared<VROData>(
        (void *)indices.data(), (int)(sizeof(int) * indices.size()));
    std::shared_ptr<VROGeometryElement> element = std::make_shared<VROGeometryElement>(
        indexData, VROGeometryPrimitiveType::Triangle,
        (int)(indices.size() / 3), (int)sizeof(int));

    std::shared_ptr<VROGeometry> geometry = std::make_shared<VROGeometry>(
        sources, std::vector<std::shared_ptr<VROGeometryElement>>{element});
    geometry->setMaterials({material});
    return geometry;
}

// ─── Coverage skin (Polycam-style) ────────────────────────────────────────────

void VROARWorldMesh::setCoverageScene(std::shared_ptr<VROScene> scene) {
    _coverageScene = scene;
}

static uint64_t coverageCellKey(const VROVector3f &v, float cellSize) {
    // 21 bits per axis, biased positive: covers ±150km of world at 15cm cells.
    int64_t x = (int64_t)floorf(v.x / cellSize) + (1 << 20);
    int64_t y = (int64_t)floorf(v.y / cellSize) + (1 << 20);
    int64_t z = (int64_t)floorf(v.z / cellSize) + (1 << 20);
    return ((uint64_t)(x & 0x1FFFFF) << 42) |
           ((uint64_t)(y & 0x1FFFFF) << 21) |
            (uint64_t)(z & 0x1FFFFF);
}

void VROARWorldMesh::teardownCoverage() {
    for (auto& kv : _coverageChunks) {
        if (kv.second.node) {
            kv.second.node->removeFromParentNode();
        }
    }
    _coverageChunks.clear();
    _coverageEdgeUse.clear();
    _frozenChunkIds.clear();
    if (_coverageTintNode) {
        _coverageTintNode->removeFromParentNode();
        _coverageTintNode.reset();
        _coverageTintMaterial.reset();
    }
    if (_coverageNode) {
        _coverageNode->removeFromParentNode();
        _coverageNode.reset();
    }
    _lastCoverageTriangles = -1;
}

// Order-independent key for an edge between two 5mm position cells —
// coincident vertices across anchors land in the same cells, so a
// chunk-border edge shared by two anchors keys identically from both.
static uint64_t coverageEdgeUseKey(uint64_t cellA, uint64_t cellB) {
    uint64_t lo = std::min(cellA, cellB);
    uint64_t hi = std::max(cellA, cellB);
    uint64_t h = lo * 0x9E3779B97F4A7C15ull;
    h ^= hi + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
    return h;
}

static const float kCoverageWeldCell = 0.005f;

// One entry PER TRIANGLE-USE (an interior edge of one chunk appears twice)
// so the cross-anchor registry counts uses, not unique edges.
static std::vector<uint64_t> coverageChunkEdgeUses(const std::shared_ptr<VROARDepthMesh>& mesh) {
    const std::vector<VROVector3f>& vertices = mesh->getVertices();
    const std::vector<int>& indices = mesh->getIndices();
    std::vector<uint64_t> cellOf(vertices.size());
    for (size_t i = 0; i < vertices.size(); i++) {
        cellOf[i] = coverageCellKey(vertices[i], kCoverageWeldCell);
    }
    std::vector<uint64_t> uses;
    uses.reserve(indices.size());
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        uint64_t a = cellOf[indices[i]], b = cellOf[indices[i + 1]], c = cellOf[indices[i + 2]];
        if (a != b) uses.push_back(coverageEdgeUseKey(a, b));
        if (b != c) uses.push_back(coverageEdgeUseKey(b, c));
        if (c != a) uses.push_back(coverageEdgeUseKey(c, a));
    }
    return uses;
}

void VROARWorldMesh::ensureCoverageTint() {
    if (_config.coverageUnscannedOpacity <= 0.001f) {
        if (_coverageTintNode) {
            _coverageTintNode->removeFromParentNode();
            _coverageTintNode.reset();
            _coverageTintMaterial.reset();
        }
        return;
    }
    if (_coverageTintNode) {
        return;  // color/opacity are live uniform binders — nothing to rebuild
    }
    // Inside-out sphere around the session origin (room-scale walks stay
    // well inside r=60). Rendered AFTER the chunks (renderingOrder) with
    // depth testing on: scanned mesh occludes it, so the tint paints only
    // unscanned directions. Requires the coverage material to WRITE depth.
    std::shared_ptr<VROSphere> sphere = VROSphere::createSphere(60, 24, 24, false);
    _coverageTintMaterial = std::make_shared<VROMaterial>();
    _coverageTintMaterial->setLightingModel(VROLightingModel::Constant);
    _coverageTintMaterial->setTransparency(1.0);
    _coverageTintMaterial->setWritesToDepthBuffer(false);
    _coverageTintMaterial->setReadsFromDepthBuffer(true);

    std::vector<std::string> tintCode = {
        "uniform highp vec3 cov_unscanned_color;",
        "uniform highp float cov_unscanned_opacity;",
        "_surface.diffuse_color = vec4(cov_unscanned_color, cov_unscanned_opacity);",
    };
    std::shared_ptr<VROShaderModifier> tintModifier = std::make_shared<VROShaderModifier>(
        VROShaderEntryPoint::Surface, tintCode);
    tintModifier->setName("world_mesh_unscanned_tint");
    std::weak_ptr<VROARWorldMesh> weakSelf = shared_from_this();
    tintModifier->setUniformBinder("cov_unscanned_color", VROShaderProperty::Vec3,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setVec3(s ? VROVector3f(s->_config.coverageUnscannedColorR,
                                             s->_config.coverageUnscannedColorG,
                                             s->_config.coverageUnscannedColorB)
                               : VROVector3f(0, 0, 0));
        });
    tintModifier->setUniformBinder("cov_unscanned_opacity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageUnscannedOpacity : 0.f);
        });
    _coverageTintMaterial->addShaderModifier(tintModifier);
    sphere->setMaterials({ _coverageTintMaterial });

    _coverageTintNode = std::make_shared<VRONode>();
    _coverageTintNode->setGeometry(sphere);
    _coverageTintNode->setRenderingOrder(1000);  // after every coverage chunk
    _coverageNode->addChildNode(_coverageTintNode);
    pinfo("VROARWorldMesh: unscanned tint enabled");
}

void VROARWorldMesh::updateCoverageVisualChunks(const std::vector<VROARFrame::VROARMeshChunk>& chunks) {
    std::shared_ptr<VROScene> scene = _coverageScene.lock();
    if (!scene) {
        return;
    }
    if (!_config.coverageVisible) {
        return;  // capture continues; only the skin (and its rebuild cost) pauses
    }
    double now = VROTimeCurrentMillis();
    if (!_coverageChunks.empty() && now - _lastCoverageBuildMs < _config.coverageUpdateIntervalMs) {
        return;
    }
    _lastCoverageBuildMs = now;

    if (!_coverageNode) {
        _coverageNode = std::make_shared<VRONode>();
        scene->getRootNode()->addChildNode(_coverageNode);
    }
    // The merged-fallback path parks its geometry directly on _coverageNode;
    // chunk children must not stack on top of it.
    _coverageNode->setGeometry(nullptr);
    if (!_coverageMaterial) {
        _coverageMaterial = createCoverageMaterial();
    }
    // Chunk path only (LiDAR): the sparse plane-mesh fallback on non-LiDAR
    // devices would leave the whole screen tinted.
    ensureCoverageTint();

    // Edges whose global use count crossed the ==1 threshold: any UNCHANGED
    // chunk touching one has stale boundary flags and must redraw.
    std::unordered_set<uint64_t> thresholdEdges;
    auto registerUses = [&](const std::vector<uint64_t>& uses) {
        for (uint64_t k : uses) {
            int count = ++_coverageEdgeUse[k];
            if (count == 2) thresholdEdges.insert(k);
        }
    };
    auto unregisterUses = [&](const std::vector<uint64_t>& uses) {
        for (uint64_t k : uses) {
            auto it = _coverageEdgeUse.find(k);
            if (it == _coverageEdgeUse.end()) continue;
            if (--it->second <= 0) {
                _coverageEdgeUse.erase(it);
            } else if (it->second == 1) {
                thresholdEdges.insert(k);
            }
        }
    };

    std::unordered_map<std::string, const VROARFrame::VROARMeshChunk*> byId;
    std::unordered_set<std::string> rebuild;
    for (const auto& chunk : chunks) {
        if (!chunk.mesh || !chunk.mesh->isValid()) continue;
        byId[chunk.id] = &chunk;
        auto it = _coverageChunks.find(chunk.id);
        if (it != _coverageChunks.end() && it->second.digest == chunk.digest) {
            continue;
        }
        if (it == _coverageChunks.end()) {
            it = _coverageChunks.emplace(chunk.id, VROCoverageChunk()).first;
        } else {
            unregisterUses(it->second.edges);
        }
        it->second.edges = coverageChunkEdgeUses(chunk.mesh);
        registerUses(it->second.edges);
        it->second.digest = chunk.digest;
        rebuild.insert(chunk.id);
    }

    // Anchors ARKit dropped (it merges chunks during refinement). Frozen
    // chunks (kept across a reconstruction off/on cycle) are exempt — their
    // anchors are gone by definition, but the display is deliberate.
    for (auto it = _coverageChunks.begin(); it != _coverageChunks.end();) {
        if (byId.count(it->first) || _frozenChunkIds.count(it->first)) {
            ++it;
            continue;
        }
        unregisterUses(it->second.edges);
        if (it->second.node) {
            it->second.node->removeFromParentNode();
        }
        it = _coverageChunks.erase(it);
    }

    // Neighbors whose open-boundary status flipped redraw too — this is
    // what keeps a growing scan from leaving stale frontier on the chunk
    // it just grew out of.
    if (!thresholdEdges.empty()) {
        for (const auto& kv : _coverageChunks) {
            if (rebuild.count(kv.first)) continue;
            for (uint64_t k : kv.second.edges) {
                if (thresholdEdges.count(k)) {
                    rebuild.insert(kv.first);
                    break;
                }
            }
        }
    }

    int built = 0;
    for (const std::string& id : rebuild) {
        auto srcIt = byId.find(id);
        auto ccIt = _coverageChunks.find(id);
        if (srcIt == byId.end() || ccIt == _coverageChunks.end()) continue;
        std::shared_ptr<VROARDepthMesh> chunkMesh = srcIt->second->mesh;
        // Enforce the global triangle budget per-anchor: long multi-room
        // scans otherwise render every triangle at full resolution (the
        // FAIR-thermal complaint). Deterministic stride decimation, so a
        // neighbor-triggered rebuild produces identical geometry.
        if (_config.coverageMaxTriangles > 0) {
            int perAnchorBudget = std::max(4000,
                _config.coverageMaxTriangles / (int)std::max<size_t>(1, chunks.size()));
            if ((int)chunkMesh->getTriangleCount() > perAnchorBudget) {
                std::shared_ptr<VROARDepthMesh> decimated = decimateMesh(chunkMesh, perAnchorBudget);
                if (decimated && decimated->isValid()) {
                    chunkMesh = decimated;
                }
            }
        }

        // Per-vertex boundary flags against the CROSS-ANCHOR registry:
        // an edge is frontier only when no chunk anywhere closes it.
        const std::vector<VROVector3f>& vertices = chunkMesh->getVertices();
        const std::vector<int>& indices = chunkMesh->getIndices();
        std::vector<uint8_t> boundary(vertices.size(), 0);
        std::vector<uint64_t> cellOf(vertices.size());
        std::unordered_set<uint64_t> boundaryCells;
        for (size_t i = 0; i < vertices.size(); i++) {
            cellOf[i] = coverageCellKey(vertices[i], kCoverageWeldCell);
        }
        auto edgeOpen = [&](uint64_t a, uint64_t b) -> bool {
            if (a == b) return false;
        auto found = _coverageEdgeUse.find(coverageEdgeUseKey(a, b));
            return found != _coverageEdgeUse.end() && found->second == 1;
        };
        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            uint64_t a = cellOf[indices[i]], b = cellOf[indices[i + 1]], c = cellOf[indices[i + 2]];
            if (edgeOpen(a, b)) { boundaryCells.insert(a); boundaryCells.insert(b); }
            if (edgeOpen(b, c)) { boundaryCells.insert(b); boundaryCells.insert(c); }
            if (edgeOpen(c, a)) { boundaryCells.insert(c); boundaryCells.insert(a); }
        }
        for (size_t i = 0; i < vertices.size(); i++) {
            if (boundaryCells.count(cellOf[i])) boundary[i] = 1;
        }

        std::shared_ptr<VROGeometry> geometry = buildCoverageGeometry(chunkMesh, &boundary);
        if (!geometry) continue;
        geometry->setMaterials({ _coverageMaterial });
        if (!ccIt->second.node) {
            ccIt->second.node = std::make_shared<VRONode>();
            _coverageNode->addChildNode(ccIt->second.node);
        }
        ccIt->second.node->setGeometry(geometry);
        built++;
    }
    if (built > 0) {
        pinfo("VROARWorldMesh: coverage incremental update — %d/%zu chunk(s) rebuilt",
              built, _coverageChunks.size());
    }
}

void VROARWorldMesh::updateCoverageVisual(std::shared_ptr<VROARDepthMesh> mesh) {
    if (!_config.coverageDrawEnabled) {
        teardownCoverage();
        return;
    }
    std::shared_ptr<VROScene> scene = _coverageScene.lock();
    if (!scene || !mesh || !mesh->isValid()) {
        return;
    }

    // Rate-limit rebuilds independently of the mesh update cadence, and
    // skip entirely when nothing was added — between rebuilds the skin is
    // a static GPU buffer and costs only its draw call.
    double now = VROTimeCurrentMillis();
    if (_coverageNode && now - _lastCoverageBuildMs < _config.coverageUpdateIntervalMs) {
        return;
    }
    int triangles = (int)(mesh->getIndices().size() / 3);
    if (_coverageNode && triangles == _lastCoverageTriangles) {
        return;
    }

    std::shared_ptr<VROARDepthMesh> visual = mesh;
    if (_config.coverageMaxTriangles > 0 && triangles > _config.coverageMaxTriangles) {
        visual = decimateMesh(mesh, _config.coverageMaxTriangles);
        if (!visual || !visual->isValid()) {
            return;
        }
    }

    std::shared_ptr<VROGeometry> geometry = buildCoverageGeometry(visual);
    if (!geometry) {
        return;
    }

    // ONE material for the node's lifetime: its shader modifier's uniform
    // binders read _config live each frame, so styling never needs this
    // rebuilt — only geometry changes do.
    if (!_coverageMaterial) {
        _coverageMaterial = createCoverageMaterial();
    }
    geometry->setMaterials({ _coverageMaterial });

    if (!_coverageNode) {
        _coverageNode = std::make_shared<VRONode>();
        scene->getRootNode()->addChildNode(_coverageNode);
    }
    _coverageNode->setGeometry(geometry);

    _lastCoverageBuildMs = now;
    _lastCoverageTriangles = triangles;
}

std::shared_ptr<VROGeometry> VROARWorldMesh::buildCoverageGeometry(std::shared_ptr<VROARDepthMesh> mesh,
                                                                   const std::vector<uint8_t>* boundaryOverride) {
    const std::vector<VROVector3f>& vertices = mesh->getVertices();
    const std::vector<int>&         indices  = mesh->getIndices();
    if (vertices.empty() || indices.empty()) {
        return nullptr;
    }
    size_t numVertices = vertices.size();

    std::vector<uint8_t> onBoundary;
    if (boundaryOverride && boundaryOverride->size() == numVertices) {
        // Incremental path: flags precomputed against the cross-anchor
        // edge registry (a seam edge closed by ANOTHER chunk is interior).
        onBoundary = *boundaryOverride;
    } else {
    // Open-boundary edges — used by exactly ONE triangle — are the scan's
    // GROWTH FRONTIER. Marked per-vertex (texcoord V) so the shader can
    // glow precisely where the mesh is still growing, Polycam's strongest
    // "scan here next" cue.
    // WELD coincident vertices first: the merged mesh concatenates ARKit's
    // anchor chunks with separate (but positionally identical) vertices
    // along chunk borders, so raw indices make every anchor seam look
    // "used by one triangle" — false frontier stair-steps across walls
    // that are fully scanned. Edge counting runs on weld ids instead.
    std::vector<int> weldOf(numVertices);
    {
        std::unordered_map<uint64_t, int> weldMap;
        weldMap.reserve(numVertices);
        const float weldCell = 0.005f;
        for (size_t i = 0; i < numVertices; i++) {
            uint64_t key = coverageCellKey(vertices[i], weldCell);
            auto found = weldMap.find(key);
            if (found == weldMap.end()) {
                weldMap.emplace(key, (int)i);
                weldOf[i] = (int)i;
            } else {
                weldOf[i] = found->second;
            }
        }
    }

    std::unordered_map<uint64_t, int> edgeUse;
    edgeUse.reserve(indices.size());
    auto edgeKey = [](int a, int b) -> uint64_t {
        uint32_t lo = (uint32_t)std::min(a, b);
        uint32_t hi = (uint32_t)std::max(a, b);
        return ((uint64_t)hi << 32) | lo;
    };
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        int a = weldOf[indices[i]], b = weldOf[indices[i + 1]], c = weldOf[indices[i + 2]];
        if (a != b) edgeUse[edgeKey(a, b)]++;
        if (b != c) edgeUse[edgeKey(b, c)]++;
        if (c != a) edgeUse[edgeKey(c, a)]++;
    }
    onBoundary.assign(numVertices, 0);
    for (const auto& kv : edgeUse) {
        if (kv.second == 1) {
            uint32_t a = (uint32_t)(kv.first & 0xFFFFFFFFu);
            uint32_t b = (uint32_t)(kv.first >> 32);
            if (a < numVertices) onBoundary[a] = 1;
            if (b < numVertices) onBoundary[b] = 1;
        }
    }
    // Boundary status lives on the weld representative — copy it back to
    // every coincident duplicate so seam-adjacent triangles agree.
    for (size_t i = 0; i < numVertices; i++) {
        if (onBoundary[weldOf[i]]) onBoundary[i] = 1;
    }
    }  // end local boundary detection (no boundaryOverride)

    // Per-vertex birth time (texcoord U): the first moment this vertex's
    // 3D neighbourhood appeared in any build. The shader glows fresh area
    // and lets it settle — the "reveal".
    float nowSec = (float)((VROTimeCurrentMillis() - _coverageStartMs) / 1000.0);
    float cell = std::max(_config.coverageBirthCellSize, 0.02f);
    auto birthFor = [&](const VROVector3f& v) -> float {
        uint64_t key = coverageCellKey(v, cell);
        auto found = _cellBirthSec.find(key);
        if (found != _cellBirthSec.end()) {
            return found->second;
        }
        _cellBirthSec.emplace(key, nowSec);
        return nowSec;
    };
    auto fillVertex = [](VROShapeVertexLayout& out, const VROVector3f& v,
                         const VROVector3f& n, float birth, float boundary) {
        out.x = v.x;  out.y = v.y;  out.z = v.z;
        out.u = birth;
        out.v = boundary;
        out.nx = n.x; out.ny = n.y; out.nz = n.z;
        out.tx = 1.f; out.ty = 0.f; out.tz = 0.f; out.tw = 1.f;
    };

    std::vector<VROShapeVertexLayout> layout;
    std::vector<int> outIndices;

    if (_config.coverageFlatShading) {
        // De-indexed: three unique vertices per triangle carrying the FACE
        // normal — the faceted mosaic a reconstruction overlay is
        // recognized by, and the discontinuity the shader's edge pass
        // detects. Triples vertex count; the coverageMaxTriangles cap in
        // updateCoverageVisual bounds the total.
        layout.reserve(indices.size());
        outIndices.reserve(indices.size());
        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            int i0 = indices[i], i1 = indices[i + 1], i2 = indices[i + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                i0 >= (int)numVertices || i1 >= (int)numVertices || i2 >= (int)numVertices) {
                continue;
            }
            VROVector3f fn = (vertices[i1] - vertices[i0]).cross(vertices[i2] - vertices[i0]);
            fn = fn.magnitude() > 1e-10f ? fn.normalize() : VROVector3f(0, 1, 0);
            int corner = 0;
            for (int c : { i0, i1, i2 }) {
                VROShapeVertexLayout out;
                fillVertex(out, vertices[c], fn, birthFor(vertices[c]),
                           onBoundary[c] ? 1.f : 0.f);
                // Barycentric corner in the (otherwise unused) tangent:
                // the vertex stage normalizes tangents, but unit corner
                // vectors are fixed points of normalize, so v_tbn[0]
                // interpolates to the exact barycentric field — the
                // wireframe reads it directly, independent of normals
                // and of the GPU's derivative behavior (field evidence:
                // every normal-derived stage rendered dead on-device).
                out.tx = corner == 0 ? 1.f : 0.f;
                out.ty = corner == 1 ? 1.f : 0.f;
                out.tz = corner == 2 ? 1.f : 0.f;
                corner++;
                outIndices.push_back((int)layout.size());
                layout.push_back(out);
            }
        }
    } else {
        // Indexed with smooth normals — the v1 film look, kept selectable.
        std::vector<VROVector3f> normals(numVertices, VROVector3f(0, 0, 0));
        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            int i0 = indices[i], i1 = indices[i + 1], i2 = indices[i + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                i0 >= (int)numVertices || i1 >= (int)numVertices || i2 >= (int)numVertices) {
                continue;
            }
            VROVector3f n = (vertices[i1] - vertices[i0]).cross(vertices[i2] - vertices[i0]);
            normals[i0] += n;
            normals[i1] += n;
            normals[i2] += n;
        }
        layout.resize(numVertices);
        for (size_t i = 0; i < numVertices; ++i) {
            VROVector3f n = normals[i].magnitude() > 1e-8f ? normals[i].normalize()
                                                           : VROVector3f(0, 1, 0);
            fillVertex(layout[i], vertices[i], n, birthFor(vertices[i]),
                       onBoundary[i] ? 1.f : 0.f);
        }
        outIndices = indices;
    }

    if (layout.empty() || outIndices.empty()) {
        return nullptr;
    }

    std::shared_ptr<VROData> vertexData = std::make_shared<VROData>(
        (void *)layout.data(), (int)(sizeof(VROShapeVertexLayout) * layout.size()));
    std::vector<std::shared_ptr<VROGeometrySource>> sources =
        VROShapeUtilBuildGeometrySources(vertexData, layout.size());

    std::shared_ptr<VROData> indexData = std::make_shared<VROData>(
        (void *)outIndices.data(), (int)(sizeof(int) * outIndices.size()));
    std::shared_ptr<VROGeometryElement> element = std::make_shared<VROGeometryElement>(
        indexData, VROGeometryPrimitiveType::Triangle,
        (int)(outIndices.size() / 3), (int)sizeof(int));

    return std::make_shared<VROGeometry>(
        sources, std::vector<std::shared_ptr<VROGeometryElement>>{element});
}

std::shared_ptr<VROMaterial> VROARWorldMesh::createCoverageMaterial() {
    std::shared_ptr<VROMaterial> material = std::make_shared<VROMaterial>();
    material->setLightingModel(VROLightingModel::Constant);
    material->getDiffuse().setColor({ 1, 1, 1, 1 });  // replaced by the modifier
    // Depth WRITE is load-bearing twice over: the unscanned-tint sphere
    // depth-tests against the skin (tint only where nothing was scanned),
    // and it stops the translucent film double-rendering through walls.
    material->setWritesToDepthBuffer(true);
    material->setReadsFromDepthBuffer(true);
    material->setCullMode(VROCullMode::None);

    /*
     The scan skin, computed per-fragment. Every parameter is a uniform
     bound to the LIVE config each frame (see binders below) — restyling
     from JS touches nothing but numbers. Per-vertex inputs: smooth normal
     (relief shading), texcoord U = birth seconds (reveal glow).
     */
    std::vector<std::string> modifierCode = {
        "uniform highp float cov_time;",
        "uniform highp vec3  cov_base_color;",
        "uniform highp float cov_opacity;",
        "uniform highp float cov_shading;",
        "uniform highp vec3  cov_reveal_color;",
        "uniform highp float cov_reveal_intensity;",
        "uniform highp float cov_reveal_duration;",
        "uniform highp float cov_shimmer_intensity;",
        "uniform highp float cov_shimmer_speed;",
        "uniform highp float cov_shimmer_scale;",
        "uniform highp float cov_facet_jitter;",
        "uniform highp float cov_edge_intensity;",
        "uniform highp vec3  cov_edge_color;",
        "uniform highp float cov_boundary_intensity;",
        "uniform highp vec3  cov_boundary_color;",
        "uniform highp float cov_boundary_pulse;",
        "uniform highp float cov_boundary_fill;",
        "uniform highp float cov_edge_dash;",
        "uniform highp float cov_edge_width;",
        "uniform highp float cov_reveal_boost;",
        "uniform highp float cov_debug_normals;",

        // Hemisphere relief: up-facing bright, sides mid, down-facing dim.
        // With flat (per-face) normals this shades the faceted mosaic.
        "highp float cov_up = clamp(_surface.normal.y * 0.5 + 0.5, 0.0, 1.0);",
        "highp float cov_shade = mix(1.0, 0.45 + 0.55 * cov_up, cov_shading);",
        "highp vec3 cov_col = cov_base_color * cov_shade;",

        // Per-face brightness jitter (hash of the flat normal) — the subtle
        // tile-to-tile variation of a real reconstruction overlay.
        "highp float cov_h = fract(sin(dot(_surface.normal, vec3(12.9898, 78.233, 37.719))) * 43758.5453);",
        "cov_col *= 1.0 + cov_facet_jitter * (cov_h * 2.0 - 1.0);",

        // Reveal: freshly captured area glows and settles (exp decay).
        "highp float cov_age = max(cov_time - _surface.diffuse_texcoord.x, 0.0);",
        "highp float cov_reveal = cov_reveal_intensity * exp(-cov_age / max(cov_reveal_duration, 0.01));",
        "cov_col = mix(cov_col, cov_reveal_color, clamp(cov_reveal, 0.0, 0.9));",

        // Subtle travelling sheen across the skin.
        "highp float cov_wave = sin(dot(_surface.position.xz, vec2(cov_shimmer_scale, cov_shimmer_scale * 0.83)) + cov_time * cov_shimmer_speed);",
        "cov_col += cov_base_color * (cov_shimmer_intensity * (0.5 + 0.5 * cov_wave));",

        // Barycentric wireframe (flat-shading mode): corner coordinates
        // ride the tangent attribute, so v_tbn[0] interpolates to the
        // barycentric field. A fragment near any triangle edge has a
        // small minimum component. Width blends a screen-space term with
        // a bary-space floor so lines survive GPUs with weak derivatives.
        "highp vec3 cov_bary = clamp(v_tbn[0], 0.0, 1.0);",
        "highp float cov_bmin = min(cov_bary.x, min(cov_bary.y, cov_bary.z));",
        "highp float cov_bwidth = max(fwidth(cov_bmin) * 1.2, cov_edge_width);",
        "highp float cov_edge = (1.0 - smoothstep(0.0, cov_bwidth, cov_bmin)) * cov_edge_intensity;",
        // Dash along the edge: the largest barycentric runs corner-to-
        // corner along each edge, giving a natural dash parameter.
        "highp float cov_dash_t = max(cov_bary.x, max(cov_bary.y, cov_bary.z));",
        "cov_edge *= mix(1.0, step(0.35, fract(cov_dash_t * max(cov_edge_dash, 0.001))), step(0.001, cov_edge_dash));",
        "cov_col = mix(cov_col, cov_edge_color, clamp(cov_edge, 0.0, 1.0));",

        // Growth frontier: texcoord V is 1 at open-boundary vertices and
        // interpolates to 0 into the mesh. Shape by cov_boundary_fill:
        // 0 = thin breathing rim (v^2), 1 = solid patches over the whole
        // frontier ring of triangles (Polycam's blue fill).
        "highp float cov_bfield = clamp(_surface.diffuse_texcoord.y, 0.0, 1.0);",
        "highp float cov_pulse = 0.75 + 0.25 * sin(cov_time * cov_boundary_pulse);",
        "highp float cov_bshape = mix(cov_bfield * cov_bfield, smoothstep(0.12, 0.5, cov_bfield), clamp(cov_boundary_fill, 0.0, 1.0));",
        "highp float cov_rim = cov_boundary_intensity * cov_bshape * cov_pulse;",
        "cov_col = mix(cov_col, cov_boundary_color, clamp(cov_rim, 0.0, 0.95));",

        // Fresh area brightens the film; edges and the frontier carry
        // their OWN alpha so a near-transparent interior (wireframe looks)
        // still shows crisp lines and a solid frontier.
        "highp float cov_alpha = clamp(cov_opacity * (1.0 + cov_reveal_boost * clamp(cov_reveal, 0.0, 1.0)) + 0.9 * clamp(cov_rim, 0.0, 1.0) + 0.35 * cov_edge, 0.0, 1.0);",

        // Diagnostic override (cov_debug_normals > 0.5): paint the raw
        // fragment-stage normal. Mid-grey = zero normal reaching the
        // fragment shader — the signature of the dead shading/jitter bug.
        "highp float cov_dbgn = step(0.5, cov_debug_normals);",
        "highp vec3 cov_ndir = _surface.normal * inversesqrt(max(dot(_surface.normal, _surface.normal), 1e-6));",
        "cov_col = mix(cov_col, cov_ndir * 0.5 + 0.5, cov_dbgn);",
        "cov_alpha = max(cov_alpha, cov_dbgn * 0.9);",
        "_surface.diffuse_color = vec4(cov_col, cov_alpha);",
    };
    std::shared_ptr<VROShaderModifier> modifier = std::make_shared<VROShaderModifier>(
        VROShaderEntryPoint::Surface, modifierCode);
    modifier->setName("world_mesh_coverage");

    std::weak_ptr<VROARWorldMesh> weakSelf = shared_from_this();
    modifier->setUniformBinder("cov_time", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? (float)((VROTimeCurrentMillis() - s->_coverageStartMs) / 1000.0) : 0.f);
        });
    modifier->setUniformBinder("cov_base_color", VROShaderProperty::Vec3,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setVec3(s ? VROVector3f(s->_config.coverageColorR, s->_config.coverageColorG, s->_config.coverageColorB)
                               : VROVector3f(0.42f, 0.78f, 1.0f));
        });
    modifier->setUniformBinder("cov_opacity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageOpacity : 0.45f);
        });
    modifier->setUniformBinder("cov_shading", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageShadingStrength : 0.7f);
        });
    modifier->setUniformBinder("cov_reveal_color", VROShaderProperty::Vec3,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setVec3(s ? VROVector3f(s->_config.coverageRevealColorR, s->_config.coverageRevealColorG, s->_config.coverageRevealColorB)
                               : VROVector3f(0.85f, 1.0f, 1.0f));
        });
    modifier->setUniformBinder("cov_reveal_intensity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageRevealIntensity : 0.f);
        });
    modifier->setUniformBinder("cov_reveal_duration", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageRevealDurationSec : 1.6f);
        });
    modifier->setUniformBinder("cov_shimmer_intensity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageShimmerIntensity : 0.f);
        });
    modifier->setUniformBinder("cov_shimmer_speed", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageShimmerSpeed : 1.6f);
        });
    modifier->setUniformBinder("cov_shimmer_scale", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageShimmerScale : 2.2f);
        });
    modifier->setUniformBinder("cov_facet_jitter", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageFacetJitter : 0.f);
        });
    modifier->setUniformBinder("cov_edge_intensity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageEdgeIntensity : 0.f);
        });
    modifier->setUniformBinder("cov_edge_color", VROShaderProperty::Vec3,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setVec3(s ? VROVector3f(s->_config.coverageEdgeColorR, s->_config.coverageEdgeColorG, s->_config.coverageEdgeColorB)
                               : VROVector3f(1, 1, 1));
        });
    modifier->setUniformBinder("cov_boundary_intensity", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageBoundaryIntensity : 0.f);
        });
    modifier->setUniformBinder("cov_boundary_color", VROShaderProperty::Vec3,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setVec3(s ? VROVector3f(s->_config.coverageBoundaryColorR, s->_config.coverageBoundaryColorG, s->_config.coverageBoundaryColorB)
                               : VROVector3f(0.75f, 0.95f, 1.0f));
        });
    modifier->setUniformBinder("cov_boundary_pulse", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageBoundaryPulseSpeed : 2.6f);
        });
    modifier->setUniformBinder("cov_boundary_fill", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageBoundaryFill : 0.f);
        });
    modifier->setUniformBinder("cov_edge_dash", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageEdgeDash : 0.f);
        });
    modifier->setUniformBinder("cov_edge_width", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageEdgeWidth : 0.02f);
        });
    modifier->setUniformBinder("cov_reveal_boost", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s ? s->_config.coverageRevealOpacityBoost : 0.5f);
        });
    modifier->setUniformBinder("cov_debug_normals", VROShaderProperty::Float,
        [weakSelf](VROUniform *uniform, const VROGeometry *, const VROMaterial *) {
            std::shared_ptr<VROARWorldMesh> s = weakSelf.lock();
            uniform->setFloat(s && s->_config.coverageDebugNormals ? 1.f : 0.f);
        });

    material->addShaderModifier(modifier);
    return material;
}
