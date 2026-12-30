#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>
#include <d3d12.h>
#include <dxgi1_6.h>

#include <array>
#include <cstdint>
#include <mutex>
#include <vector>

#include "vr_types.h"

namespace tdvr {

struct OpenXRConfig {
    uint32_t eyeWidth = 1832;
    uint32_t eyeHeight = 1920;
    uint32_t quadWidth = 1280;
    uint32_t quadHeight = 720;
    float ipdMeters = 0.063f;
    float singleEyeVFovDeg = 96.0f;
    float expandedVFovDeg = 107.5f;   // Expanded horizontal FOV for Teardown SetCameraTransform
    float fovScale = 1.12f;           // Ratio of expanded tan(halfFov) to target eye tan(halfFov)
    float verticalPitchBiasDeg = 0.0f;// Midpoint of asymmetric OpenXR vertical FOV: 0.5*(angleUp+angleDown)
};

struct OpenXRFrameData {
    bool shouldRender = false;
    bool viewsLocated = false;
    int64_t predictedDisplayTimeNs = 0;
    int64_t predictedDisplayPeriodNs = 11111111;
    Pose6DoF centerEyePose{};
    std::array<EyeRenderInfo, 2> eyes{};
    std::array<ControllerState, 2> controllers{};
};

class OpenXRBridge {
public:
    static OpenXRBridge& Instance();

    // Thread-safe lightweight probe (no D3D12 calls) to check if an OpenXR HMD runtime is live
    static bool ProbeRuntimeAvailable();

    bool Initialize(ID3D12Device* device, ID3D12CommandQueue* queue);
    void Shutdown();

    bool IsInitialized() const;
    bool IsSessionRunning() const;
    bool IsSessionFocused() const;
    bool IsStandby() const;
    bool NeedsReconnect() const;
    void WakeFromStandby();
    float GetLastWaitFrameMs() const;

    OpenXRConfig GetConfig() const;

    // Frame lifecycle
    bool PollEvents();
    bool BeginFrame(OpenXRFrameData& outFrame);

    // Late Latching: re-query HMD/eye & controller poses immediately prior to GPU reprojection & hands pass
    bool RefreshLatePoses(OpenXRFrameData& inOutFrame);

    // Swapchain access for Left (0) and Right (1) eye textures
    bool AcquireEyeImage(uint32_t eyeIndex, ID3D12Resource** outTexture, uint32_t& outImageIndex);
    void ReleaseEyeImage(uint32_t eyeIndex);

    // Dynamic eye render extent (sub-rect of full eye swapchain for zero-stutter dynamic renderScale)
    void SetEyeRenderExtent(uint32_t width, uint32_t height);
    void GetEyeRenderExtent(uint32_t& outW, uint32_t& outH) const;

    // Optional Quad UI swapchain for HUD / menu overlay
    bool EnsureQuadSwapchainSize(uint32_t width, uint32_t height);
    bool AcquireQuadImage(ID3D12Resource** outTexture, uint32_t& outImageIndex);
    void ReleaseQuadImage();

    void EndFrame(const OpenXRFrameData& frameData, bool submittedStereoLayers, bool submitQuadLayer);

    // Haptics (handIndex: 0 = left, 1 = right, 2 or -1 = both; amp [0,1], dur [0.005,0.5]s, freq 0..320Hz where 0 = XR_FREQUENCY_UNSPECIFIED)
    void QueueHapticPulse(int handIndex, float amplitude, float durationSec, float frequencyHz);

    DXGI_FORMAT GetEyeSwapchainFormat() const;
    DXGI_FORMAT GetQuadSwapchainFormat() const;

private:
    OpenXRBridge() = default;
    ~OpenXRBridge();
    OpenXRBridge(const OpenXRBridge&) = delete;
    OpenXRBridge& operator=(const OpenXRBridge&) = delete;

    struct Impl;
    Impl* impl_ = nullptr;
};

} // namespace tdvr
