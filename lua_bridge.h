#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>

#include "vr_types.h"
#include "openxr_bridge.h"

namespace tdvr {

constexpr uint32_t kBridgeMagic = 0x52564454u; // "TDVR"
constexpr uint32_t kBridgeProtocolVersion = 1u;
constexpr const char* kSharedMemoryName = "Local\\TeardownVRBridge_v1";

// Written by Teardown Lua mod (via _G.TeardownVR.SetGameState) or external bridge client
struct VRGameToNativeState {
    bool vrActive = false;
    int32_t renderedEye = -1; // 0 = Left, 1 = Right, -1 = center/mono
    Pose6DoF cameraWorldPose{};
    Pose6DoF hmdWorldPose{};
    Pose6DoF hmdPoseAtLuaTick{};
    float cameraFovDeg = 130.0f;
    float cameraPitchBiasDeg = 0.0f;
    float nearClip = 0.05f;
    float farClip = 500.0f;
    std::array<Pose6DoF, 2> handWorldPoses{}; // 0 = Left, 1 = Right
    int32_t toolId = 0;
    bool laserActive = false;
    float laserLength = 15.0f;
    bool uiOverlayVisible = false;
    float comfortVignette = 0.0f;
    float stereoStrength = 1.0f;
    float renderScale = 1.0f;
    bool leftHolding = false;
    bool rightHolding = false;
    bool hudQuadEnabled = false;
    bool worldScreenActive = false;
    int32_t worldScreenHandle = 0;
    float worldScreenRect[4]{0.0f, 0.0f, 1.0f, 1.0f}; // uMin, vMin, uMax, vMax in [0, 1]
    bool worldScreenRectValid = false;
};

struct WorldScreenCursorSnapshot {
    int32_t screenHandle = 0;
    float mouseX = 0.0f;
    float mouseY = 0.0f;
    float width = 0.0f;
    float height = 0.0f;
    uint32_t seq = 0;
    ULONGLONG timestampMs = 0;
    bool valid = false;
};

// Binary shared memory layout (alignas(16)) mirrored with Local\TeardownVRBridge_v1
struct alignas(16) VRBridgeSharedMemory {
    uint32_t magic = kBridgeMagic;
    uint32_t version = kBridgeProtocolVersion;

    // Seqlock counters: odd = write in progress, even = consistent snapshot
    std::atomic<uint32_t> nativeSeq{0};
    std::atomic<uint32_t> gameSeq{0};

    // Native -> Game (written by OpenXRBridge / D3D12Hook)
    uint8_t nativeAvailable = 0;
    uint8_t sessionActive = 0;
    uint8_t sessionFocused = 0;
    uint8_t reserved0 = 0;

    OpenXRConfig config{};
    Pose6DoF hmdCenterPose{};
    std::array<ControllerState, 2> controllers{};

    // Game -> Native (written by LuaBridge SetGameState or external test harness)
    uint8_t vrActive = 0;
    uint8_t laserActive = 0;
    uint8_t uiOverlayVisible = 0;
    uint8_t reserved1 = 0;

    Pose6DoF cameraWorldPose{};
    float cameraFovDeg = 107.5f;
    float nearClip = 0.05f;
    float farClip = 500.0f;
    std::array<Pose6DoF, 2> handWorldPoses{};
    int32_t toolId = 0;
    float laserLength = 15.0f;
};

struct lua_State;

class LuaBridge {
public:
    static LuaBridge& Instance();

    bool Initialize();
    void Shutdown();

    // Called by D3D12Hook / OpenXRBridge each frame to publish tracking & config
    void PublishNativeState(bool sessionActive,
                            bool sessionFocused,
                            const OpenXRConfig& config,
                            const Pose6DoF& centerEyePose,
                            const std::array<EyeRenderInfo, 2>& eyes,
                            const std::array<ControllerState, 2>& controllers,
                            uint32_t nextRenderEye,
                            float desktopAspect);

    // Called by D3D12Hook when building stereo_hands & depth_reproject constants
    VRGameToNativeState ReadGameState() const;

    // Live cursor snapshot sampled inside the active 3D <screen>'s Lua draw() context
    WorldScreenCursorSnapshot ReadWorldScreenCursor() const;

    // Can also be invoked explicitly if a lua_State* is discovered externally
    void AttachToLuaState(lua_State* L);

    // Reads shared memory back into game state (used by SetGameState / tests)
    void SetGameState(const VRGameToNativeState& state);

    // Resolves Teardown's statically linked Lua 5.1 API after .text decryption and hooks base_open once
    void TryHookInternalLua51Once();

private:
    LuaBridge() = default;
    ~LuaBridge();
    LuaBridge(const LuaBridge&) = delete;
    LuaBridge& operator=(const LuaBridge&) = delete;

    struct Impl;
    Impl* impl_ = nullptr;
};

} // namespace tdvr
