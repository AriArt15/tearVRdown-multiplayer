#include "d3d12_hook.h"

#include <d3dcompiler.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
#include <MinHook.h>
#endif

#include "vr_types.h"
#include "openxr_bridge.h"
#include "lua_bridge.h"

using Microsoft::WRL::ComPtr;

namespace tdvr {

namespace {

constexpr uint32_t kNumFramesInFlight = 3;
constexpr uint32_t kCbSlotsPerFrame = 32;
constexpr float kDegToRad = 0.017453292519943295f;

// Matches shaders/depth_reproject.hlsl ReprojectParams (176B active, padded to 256B CBV)
struct alignas(256) ReprojectParamsCB {
    uint32_t srcResolution[2]{};
    uint32_t dstResolution[2]{};

    float nearZ = 0.05f;
    float farZ = 500.0f;
    float ipd = 0.063f;
    float eyeOffset = 0.0f;

    uint32_t eyeIndex = 0;
    float fovScaleX = 1.12f;
    float fovScaleY = 1.12f;
    float eyeTanHalfFovX = 1.0f;

    float eyeTanHalfFovY = 1.0f;
    float maxDisparityPx = 64.0f;
    float disocclusionThresh = 0.06f;
    uint32_t flags = 0;

    float eyeFovCenterOffset[2]{};
    float pad0[2]{};

    float deltaRotation[16]{};

    // Offset 144 (32 bytes): World-locked 3D virtual screen parameters for Lobby/Menu/Pause
    float uiEyePosInPanel[3]{};
    float uiPanelDepth = 2.0f;
    float uiPanelHalfSize[2]{1.15f, 0.65f};
    float uiPad[2]{};

    uint8_t cbPadding[256 - 176]{};
};
static_assert(sizeof(ReprojectParamsCB) == 256, "ReprojectParamsCB must be 256-byte aligned");

// Matches shaders/stereo_hands.hlsl HandPassParams (192B active, padded to 256B CBV)
struct alignas(256) HandPassParamsCB {
    float modelViewProj[16]{};
    float model[16]{};
    float baseColor[4]{1.0f, 1.0f, 1.0f, 1.0f};
    float lightDirIntensity[4]{0.35f, 0.85f, 0.40f, 0.85f};
    uint32_t viewportSize[2]{};
    uint32_t flags = 0;
    float depthBias = 0.0005f;
    float eyeWorldPos[4]{0.0f, 0.0f, 0.0f, 1.0f};

    uint8_t cbPadding[256 - 192]{};
};
static_assert(sizeof(HandPassParamsCB) == 256, "HandPassParamsCB must be 256-byte aligned");

// Matches shaders/stereo_hands.hlsl VSInput (48B stride)
struct HandVertex {
    float pos[3];
    float normal[3];
    float color[4];
    float uv[2];
};
static_assert(sizeof(HandVertex) == 48, "HandVertex must match 48B HLSL layout");

enum ReprojectFlags : uint32_t {
    kReprojReversedZ         = 1u << 0,
    kReprojLinearInputDepth  = 1u << 1,
    kReprojEnableHoleFill    = 1u << 2,
    kReprojEnableRotDelta    = 1u << 3,
    kReprojDirectEye         = 1u << 4,
    kReprojUiScreen          = 1u << 5
};

enum HandFlags : uint32_t {
    kHandReversedZ           = 1u << 0,
    kHandUnlitEmissive       = 1u << 1,
    kHandDisableDepthTest    = 1u << 2,
    kHandHoldingAccent       = 1u << 3,
    kHandLaserBeam           = 1u << 4,
    kHandReticleDot          = 1u << 5
};

void TransposeToFloat16(const Mat4& src, float (&dst)[16]) {
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            dst[c * 4 + r] = src.m[r * 4 + c];
        }
    }
}

Quat MulQuat(const Quat& a, const Quat& b) {
    return NormalizeQuat(Quat{
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    });
}

Quat ConjQuat(const Quat& q) {
    return Quat{-q.x, -q.y, -q.z, q.w};
}

Vec3 RotateVecByQuat(const Quat& qIn, const Vec3& v) {
    // Rodrigues quaternion rotation preserves vector magnitude (unlike MulQuat which normalizes!)
    const Quat q = NormalizeQuat(qIn);
    const Vec3 t{
        2.0f * (q.y * v.z - q.z * v.y),
        2.0f * (q.z * v.x - q.x * v.z),
        2.0f * (q.x * v.y - q.y * v.x)
    };
    return Vec3{
        v.x + q.w * t.x + (q.y * t.z - q.z * t.y),
        v.y + q.w * t.y + (q.z * t.x - q.x * t.z),
        v.z + q.w * t.z + (q.x * t.y - q.y * t.x)
    };
}

Pose6DoF ComposeLocalChildPose(const Pose6DoF& parentWorld, const Vec3& localPos, const Quat& localRot) {
    const Vec3 worldOffset = RotateVecByQuat(parentWorld.quat, localPos);
    return Pose6DoF{
        {parentWorld.pos.x + worldOffset.x,
         parentWorld.pos.y + worldOffset.y,
         parentWorld.pos.z + worldOffset.z},
        MulQuat(parentWorld.quat, localRot),
        parentWorld.valid
    };
}

// Converts a DXGI depth resource format into a typeless format suitable for CopyResource + SRV
DXGI_FORMAT DepthFormatToTypeless(DXGI_FORMAT fmt) {
    switch (fmt) {
        case DXGI_FORMAT_D32_FLOAT:
        case DXGI_FORMAT_R32_TYPELESS:
            return DXGI_FORMAT_R32_TYPELESS;
        case DXGI_FORMAT_D24_UNORM_S8_UINT:
        case DXGI_FORMAT_R24G8_TYPELESS:
        case DXGI_FORMAT_R24_UNORM_X8_TYPELESS:
            return DXGI_FORMAT_R24G8_TYPELESS;
        case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        case DXGI_FORMAT_R32G8X24_TYPELESS:
            return DXGI_FORMAT_R32G8X24_TYPELESS;
        case DXGI_FORMAT_D16_UNORM:
        case DXGI_FORMAT_R16_TYPELESS:
            return DXGI_FORMAT_R16_TYPELESS;
        default:
            return DXGI_FORMAT_R32_TYPELESS;
    }
}

// Converts a DXGI depth resource format into an SRV-compatible float format
DXGI_FORMAT DepthResourceToSrvFormat(DXGI_FORMAT fmt) {
    switch (fmt) {
        case DXGI_FORMAT_D32_FLOAT:
        case DXGI_FORMAT_R32_TYPELESS:
            return DXGI_FORMAT_R32_FLOAT;
        case DXGI_FORMAT_D24_UNORM_S8_UINT:
        case DXGI_FORMAT_R24G8_TYPELESS:
        case DXGI_FORMAT_R24_UNORM_X8_TYPELESS:
            return DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
        case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        case DXGI_FORMAT_R32G8X24_TYPELESS:
            return DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS;
        case DXGI_FORMAT_D16_UNORM:
        case DXGI_FORMAT_R16_TYPELESS:
            return DXGI_FORMAT_R16_UNORM;
        default:
            return DXGI_FORMAT_R32_FLOAT;
    }
}

DXGI_FORMAT NonSrgbFormat(DXGI_FORMAT fmt) {
    if (fmt == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB) return DXGI_FORMAT_R8G8B8A8_UNORM;
    if (fmt == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB) return DXGI_FORMAT_B8G8R8A8_UNORM;
    return fmt;
}

// Resolves *_TYPELESS color resource formats to a typed SRV-compatible format
DXGI_FORMAT ColorFormatToTypedSrv(DXGI_FORMAT fmt) {
    switch (fmt) {
        case DXGI_FORMAT_R8G8B8A8_TYPELESS:
            return DXGI_FORMAT_R8G8B8A8_UNORM;
        case DXGI_FORMAT_B8G8R8A8_TYPELESS:
            return DXGI_FORMAT_B8G8R8A8_UNORM;
        case DXGI_FORMAT_R10G10B10A2_TYPELESS:
            return DXGI_FORMAT_R10G10B10A2_UNORM;
        case DXGI_FORMAT_R16G16B16A16_TYPELESS:
            return DXGI_FORMAT_R16G16B16A16_FLOAT;
        default:
            return fmt;
    }
}

bool CanCopyTexture2D(ID3D12Resource* dst, ID3D12Resource* src, bool isDepth) {
    if (!dst || !src) return false;
    const D3D12_RESOURCE_DESC dDesc = dst->GetDesc();
    const D3D12_RESOURCE_DESC sDesc = src->GetDesc();
    if (dDesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D ||
        sDesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D) {
        return false;
    }
    if (dDesc.Width != sDesc.Width || dDesc.Height != sDesc.Height ||
        dDesc.DepthOrArraySize != sDesc.DepthOrArraySize ||
        dDesc.MipLevels != sDesc.MipLevels ||
        dDesc.SampleDesc.Count != sDesc.SampleDesc.Count ||
        dDesc.SampleDesc.Count != 1) {
        return false;
    }
    if (isDepth) {
        return DepthFormatToTypeless(dDesc.Format) == DepthFormatToTypeless(sDesc.Format);
    }
    return NonSrgbFormat(ColorFormatToTypedSrv(dDesc.Format)) ==
           NonSrgbFormat(ColorFormatToTypedSrv(sDesc.Format));
}

bool CanCopyTexture2DRegion(ID3D12Resource* dst, ID3D12Resource* src, uint32_t copyW, uint32_t copyH) {
    if (!dst || !src || copyW == 0 || copyH == 0) return false;
    const D3D12_RESOURCE_DESC dDesc = dst->GetDesc();
    const D3D12_RESOURCE_DESC sDesc = src->GetDesc();
    if (dDesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D ||
        sDesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D) {
        return false;
    }
    if (dDesc.DepthOrArraySize != 1 || sDesc.DepthOrArraySize != 1 ||
        dDesc.MipLevels != 1 || sDesc.MipLevels != 1 ||
        dDesc.SampleDesc.Count != 1 || sDesc.SampleDesc.Count != 1) {
        return false;
    }
    if (copyW > dDesc.Width || copyH > dDesc.Height ||
        copyW > sDesc.Width || copyH > sDesc.Height) {
        return false;
    }
    return NonSrgbFormat(ColorFormatToTypedSrv(dDesc.Format)) ==
           NonSrgbFormat(ColorFormatToTypedSrv(sDesc.Format));
}

std::filesystem::path ResolveShaderPath(const wchar_t* filename) {
    wchar_t exePath[MAX_PATH]{};
    GetModuleFileNameW(nullptr, exePath, MAX_PATH);
    std::filesystem::path exeDir = std::filesystem::path(exePath).parent_path();

    const std::filesystem::path candidates[] = {
        exeDir / L"shaders" / filename,
        exeDir / L"vr-hybrid-prototype" / L"shaders" / filename,
        std::filesystem::current_path() / L"shaders" / filename,
        std::filesystem::current_path() / L"vr-hybrid-prototype" / L"shaders" / filename,
        std::filesystem::path(L"shaders") / filename
    };
    for (const auto& p : candidates) {
        if (std::filesystem::exists(p)) {
            return p;
        }
    }
    return candidates[0];
}

void AppendLaserBeamMesh(std::vector<HandVertex>& verts,
                         std::vector<uint16_t>& indices,
                         float halfWidth,
                         const float (&rgba)[4]) {
    // 4-sided thin beam along -Z from z=0 (uv.y=0) to z=-1 (uv.y=1); uv.x runs 0..1 across width
    struct QuadFace {
        float n[3];
        float p[4][3];
        float uv[4][2];
    };
    const float w = halfWidth;
    const QuadFace faces[4] = {
        {{0.0f, 1.0f, 0.0f},
         {{-w, w, 0.0f}, {w, w, 0.0f}, {w, w, -1.0f}, {-w, w, -1.0f}},
         {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}}},
        {{0.0f, -1.0f, 0.0f},
         {{-w, -w, -1.0f}, {w, -w, -1.0f}, {w, -w, 0.0f}, {-w, -w, 0.0f}},
         {{0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}}},
        {{1.0f, 0.0f, 0.0f},
         {{w, -w, 0.0f}, {w, -w, -1.0f}, {w, w, -1.0f}, {w, w, 0.0f}},
         {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}},
        {{-1.0f, 0.0f, 0.0f},
         {{-w, -w, -1.0f}, {-w, -w, 0.0f}, {-w, w, 0.0f}, {-w, w, -1.0f}},
         {{0.0f, 1.0f}, {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}}}
    };

    for (uint16_t f = 0; f < 4; ++f) {
        const uint16_t vStart = static_cast<uint16_t>(verts.size());
        for (int c = 0; c < 4; ++c) {
            verts.push_back(HandVertex{
                {faces[f].p[c][0], faces[f].p[c][1], faces[f].p[c][2]},
                {faces[f].n[0], faces[f].n[1], faces[f].n[2]},
                {rgba[0], rgba[1], rgba[2], rgba[3]},
                {faces[f].uv[c][0], faces[f].uv[c][1]}
            });
        }
        indices.push_back(vStart + 0);
        indices.push_back(vStart + 1);
        indices.push_back(vStart + 2);
        indices.push_back(vStart + 0);
        indices.push_back(vStart + 2);
        indices.push_back(vStart + 3);
    }
}

void AppendReticleQuadMesh(std::vector<HandVertex>& verts,
                           std::vector<uint16_t>& indices,
                           float halfSize,
                           float zOffset,
                           const float (&rgba)[4]) {
    // Double-sided quad slightly in front of the virtual panel (+Z faces user in panel space)
    const float r = halfSize;
    struct QuadFace {
        float n[3];
        float p[4][3];
        float uv[4][2];
    };
    const QuadFace faces[2] = {
        {{0.0f, 0.0f, 1.0f},
         {{-r, -r, zOffset}, {r, -r, zOffset}, {r, r, zOffset}, {-r, r, zOffset}},
         {{0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}}},
        {{0.0f, 0.0f, -1.0f},
         {{r, -r, zOffset - 0.001f}, {-r, -r, zOffset - 0.001f}, {-r, r, zOffset - 0.001f}, {r, r, zOffset - 0.001f}},
         {{1.0f, 1.0f}, {0.0f, 1.0f}, {0.0f, 0.0f}, {1.0f, 0.0f}}}
    };
    for (uint16_t f = 0; f < 2; ++f) {
        const uint16_t vStart = static_cast<uint16_t>(verts.size());
        for (int c = 0; c < 4; ++c) {
            verts.push_back(HandVertex{
                {faces[f].p[c][0], faces[f].p[c][1], faces[f].p[c][2]},
                {faces[f].n[0], faces[f].n[1], faces[f].n[2]},
                {rgba[0], rgba[1], rgba[2], rgba[3]},
                {faces[f].uv[c][0], faces[f].uv[c][1]}
            });
        }
        indices.push_back(vStart + 0);
        indices.push_back(vStart + 1);
        indices.push_back(vStart + 2);
        indices.push_back(vStart + 0);
        indices.push_back(vStart + 2);
        indices.push_back(vStart + 3);
    }
}

struct MeshRange {
    uint32_t indexCount = 0;
    uint32_t startIndex = 0;
};

} // namespace

struct D3D12Hook::Impl {
    std::mutex pipelineMutex;
    std::mutex mapMutex;
    bool initialized = false;
    bool hooked = false;
    std::atomic<bool> pipelineReady{false};

    ComPtr<ID3D12Device> device;
    ComPtr<ID3D12CommandQueue> commandQueue;
    ComPtr<IDXGISwapChain3> swapChain;

    uint32_t backbufferWidth = 1920;
    uint32_t backbufferHeight = 1080;
    DXGI_FORMAT backbufferFormat = DXGI_FORMAT_R8G8B8A8_UNORM;

    // Fence & frame command resources for VR reprojection + hands pass
    ComPtr<ID3D12Fence> fence;
    HANDLE fenceEvent = nullptr;
    uint64_t nextFenceValue = 0;
    uint64_t fenceValues[kNumFramesInFlight]{};
    uint32_t frameIdx = 0;
    ComPtr<ID3D12CommandAllocator> cmdAllocators[kNumFramesInFlight];
    ComPtr<ID3D12GraphicsCommandList> cmdList;

    // Tracked DSV / RTV descriptors -> underlying resources (guarded by mapMutex)
    std::unordered_map<SIZE_T, ComPtr<ID3D12Resource>> dsvResourceMap;
    std::unordered_map<SIZE_T, DXGI_FORMAT> dsvFormatMap;
    std::unordered_map<SIZE_T, ComPtr<ID3D12Resource>> rtvResourceMap;
    std::unordered_map<ID3D12Resource*, D3D12_RESOURCE_STATES> resourceStates;

    // Per-frame captured world targets (prior to HUD) + per-eye persistent color buffers
    ComPtr<ID3D12Resource> capturedWorldColor;
    ComPtr<ID3D12Resource> capturedWorldDepth;
    ComPtr<ID3D12Resource> preHudWorldColor;
    ComPtr<ID3D12Resource> hudQuadIntermediate;
    D3D12_RESOURCE_STATES hudQuadState = D3D12_RESOURCE_STATE_COMMON;
    std::vector<ID3D12Resource*> swapchainBackbufPtrs; // Non-owning pointers (safe across ResizeBuffers)
    std::array<ComPtr<ID3D12Resource>, 2> eyeCapturedColor{};
    ComPtr<ID3D12Resource> desktopMirrorEye0;
    std::array<Pose6DoF, 2> eyeCapturedPose{};
    std::array<Quat, 2> eyeCapturedPlayspaceQuat{};
    std::array<float, 2> eyeCapturedFov{120.0f, 120.0f};
    std::array<uint64_t, 2> eyeCapturedFrameSeq{0, 0};
    std::array<bool, 2> eyeCapturedValid{false, false};
    bool desktopMirrorValid = false;
    uint32_t nextRenderEye = 0;
    DXGI_FORMAT capturedColorFormat = DXGI_FORMAT_UNKNOWN;
    DXGI_FORMAT capturedDepthTypelessFormat = DXGI_FORMAT_UNKNOWN;
    DXGI_FORMAT capturedDepthSrvFormat = DXGI_FORMAT_R32_FLOAT;
    bool sawFullResDepthThisFrame = false;
    bool depthCapturedThisFrame = false;
    bool preHudColorCapturedThisFrame = false;
    uint32_t backbufRtvBindCountThisFrame = 0;
    bool backbufCopiedToThisFrame = false;
    std::atomic<bool> hudQuadCaptureWanted{false};
    std::atomic<bool> depthCaptureWanted{false};
    std::atomic<bool> vrSessionActiveFast{false};
    std::thread xrProbeThread;
    std::atomic<int> xrProbeState{0}; // 0 = idle/probing, 1 = runtime+HMD live, -1 = unavailable
    bool xrProbeStarted = false;
    bool xrProbeHandled = false;
    bool openXrAutoRetrySuppressed = false;
    bool prevManualReconnectKey = false;
    uint32_t xrReconnectFailCount = 0;

    // Adaptive Dynamic Resolution Scaling state
    LARGE_INTEGER qpcFreq{};
    LARGE_INTEGER lastVrFrameQpc{};
    bool hasLastVrFrameQpc = false;
    float dynamicResScale = 1.0f;
    float smoothedFrameMs = 11.1f;
    ULONGLONG lastDynScaleAdjustMs = 0;
    ULONGLONG dynScaleLowLoadSinceMs = 0;
    float lastLoggedDynScale = 1.0f;

    // Clean 16:9 Desktop Monitor Mirror (0 = Cropped Left Eye, 1 = Cropped Right Eye, 2 = Raw Left Eye)
    uint32_t desktopMirrorMode = 0;
    bool prevMirrorToggleKey = false;
    uint32_t preHudCaptureLogCount = 0;
    bool captureTargetsDirty = false;
    uint32_t desiredCaptureW = 0;
    uint32_t desiredCaptureH = 0;
    DXGI_FORMAT desiredCaptureDepthFmt = DXGI_FORMAT_UNKNOWN;
    ComPtr<ID3D12Resource> candidateDepthRes;
    DXGI_FORMAT candidateDepthFormat = DXGI_FORMAT_D32_FLOAT;
    ComPtr<ID3D12Resource> candidateColorRes;

    // Per-eye intermediate UAV/RTV color + reprojected depth + self-occlusion DSV
    struct EyeTargets {
        ComPtr<ID3D12Resource> color;        // UAV + RTV (non-SRGB)
        ComPtr<ID3D12Resource> reprojDepth;  // UAV + SRV (R32_FLOAT)
        ComPtr<ID3D12Resource> selfDsv;      // DSV (D32_FLOAT)
        D3D12_RESOURCE_STATES colorState = D3D12_RESOURCE_STATE_COMMON;
        D3D12_RESOURCE_STATES reprojDepthState = D3D12_RESOURCE_STATE_COMMON;
    };
    std::array<EyeTargets, 2> eyeTargets{};
    uint32_t eyeWidth = 1832;
    uint32_t eyeHeight = 1920;
    DXGI_FORMAT eyeTargetFormat = DXGI_FORMAT_UNKNOWN;
    ULONGLONG lastXrRetryTickMs = 0;
    uint32_t cmdListRecoveryCount = 0;

    // Descriptor heaps
    // Shader-visible CBV_SRV_UAV heap (18 descriptors):
    //   [0]=SrcColor SRV, [1]=SrcDepth SRV,
    //   [2]=Eye0 DstColor UAV, [3]=Eye0 DstDepth UAV, [4]=Eye0 ReprojDepth SRV,
    //   [5]=Eye1 DstColor UAV, [6]=Eye1 DstDepth UAV, [7]=Eye1 ReprojDepth SRV,
    //   [8]=Eye0 CapturedColor SRV, [9]=SrcDepth SRV,
    //   [10]=Eye1 CapturedColor SRV, [11]=SrcDepth SRV,
    //   [12]=PreHudWorldColor SRV, [13]=SrcDepth SRV,
    //   [14]=SrcColor SRV (HUD diff t0), [15]=PreHudWorldColor SRV (HUD diff t2),
    //   [16]=HudQuadIntermediate UAV (HUD diff u2), [17]=DesktopMirrorEye0 SRV (mirror crop t0)
    ComPtr<ID3D12DescriptorHeap> srvUavHeap;
    uint32_t srvDescInc = 0;

    // Non-shader-visible RTV heap for Eye0/Eye1 color targets: [0]=Eye0, [1]=Eye1
    ComPtr<ID3D12DescriptorHeap> rtvHeap;
    uint32_t rtvDescInc = 0;

    // Non-shader-visible DSV heap for Eye0/Eye1 self-occlusion DSV: [0]=Eye0, [1]=Eye1
    ComPtr<ID3D12DescriptorHeap> dsvHeap;
    uint32_t dsvDescInc = 0;

    // Compute & Graphics pipelines
    ComPtr<ID3D12RootSignature> reprojectRootSig;
    ComPtr<ID3D12PipelineState> reprojectPso;
    ComPtr<ID3D12RootSignature> hudDiffRootSig;
    ComPtr<ID3D12PipelineState> hudDiffPso;
    ComPtr<ID3D12RootSignature> mirrorCropRootSig;
    ComPtr<ID3D12PipelineState> mirrorCropPso;
    ComPtr<ID3D12RootSignature> handsRootSig;
    ComPtr<ID3D12PipelineState> handsPso;

    // Upload CBV ring buffer (kCbSlotsPerFrame = 32 slots of 256B per frame-in-flight)
    ComPtr<ID3D12Resource> cbUploadBuffer;
    uint8_t* cbMappedPtr = nullptr;

    // Minimal stereo pointer laser + virtual-screen reticle dot (zero procedural 3D hand geometry)
    ComPtr<ID3D12Resource> handVb;
    ComPtr<ID3D12Resource> handIb;
    D3D12_VERTEX_BUFFER_VIEW vbView{};
    D3D12_INDEX_BUFFER_VIEW ibView{};
    MeshRange laserMesh{};
    MeshRange dotMesh{};

    OpenXRFrameData currentXrFrame{};
    bool xrFrameBegun = false;

    // Bounded trace logging & state-change tracking
    uint32_t presentLogCount = 0;
    uint32_t vrTraceCount = 0;
    uint32_t captureLogCount = 0;
    uint32_t pollFailLogCount = 0;
    std::atomic<uint32_t> reentrantPresentLogCount{0};
    bool lastTraceValid = false;
    bool lastPollOk = false;
    bool lastSessionRunning = false;
    bool lastSessionFocused = false;
    bool lastShouldRender = false;
    bool lastViewsLocated = false;
    bool lastWorldCaptured = false;
    bool lastFallbackCaptured = false;
    bool lastBothEyesAcquired = false;
    bool loggedEyeFov = false;
    bool loggedCtrlValid = false;
    bool loggedVrActive = false;
    bool loggedUpscalerWarning = false;
    bool loggedStereoTelemetry = false;
    uint32_t telemetryFrames = 0;
    uint32_t telemetryEye0Count = 0;
    uint32_t telemetryEye1Count = 0;
    uint32_t telemetryRepeatEyeCount = 0;
    int32_t telemetryPrevEye = -1;
    ULONGLONG telemetryStartMs = 0;

    // Menu / lobby world-locked virtual screen & VR pointer -> Windows mouse input state
    HWND swapChainHwnd = nullptr;
    bool menuAnchorValid = false;
    Vec3 menuAnchorPos{};
    Quat menuAnchorRot{0.0f, 0.0f, 0.0f, 1.0f};
    bool prevMenuRecenterClick = false;
    bool menuRecenterFiredForHold = false;
    ULONGLONG menuRecenterPressStartMs = 0;
    ULONGLONG lastMenuRecenterMs = 0;
    uint32_t menuExitGameplayFrames = 0;
    bool menuLeftMouseDown = false;
    bool menuRightMouseDown = false;
    int32_t lastMenuCursorX = -1;
    int32_t lastMenuCursorY = -1;
    float menuLaserHitDist = 5.0f;
    bool menuLaserHitValid = false;
    bool menuLaserInTargetRect = true;
    bool prevMenuLaserHitValid = false;
    Pose6DoF menuLaserHitPose{};
    uint32_t menuClickLogCount = 0;

    // Closed-loop 3D <screen> (campaign hub PC / terminals) VR laser -> Teardown software cursor sync
    bool wsActivePrev = false;
    int32_t wsPrevHandle = 0;
    bool wsWinPosValid = false;
    LONG wsWinX = 0;
    LONG wsWinY = 0;
    bool wsHasPrevSample = false;
    uint32_t wsLastSampleSeq = 0;
    float wsPrevCurX = 0.0f;
    float wsPrevCurY = 0.0f;
    float wsLastSentDx = 0.0f;
    float wsLastSentDy = 0.0f;
    float wsInFlightX = 0.0f;
    float wsInFlightY = 0.0f;
    float wsGainX = 1.0f;
    float wsGainY = 1.0f;
    bool wsSkipGainNextSample = false;
    uint32_t wsSyncLogCount = 0;
    ULONGLONG wsLastSyncLogMs = 0;
    uint32_t wsStallFramesX = 0;
    uint32_t wsStallFramesY = 0;
    bool wsWaitExitTrigRelease = true;
    bool wsWaitExitBtnRelease = true;
    bool wsExitKeyDown = false;
    bool prevIsUiMode = false;

    // Native gameplay VR -> Windows input bridge state (real LMB, RMB, E key, mouse wheel)
    bool gameLmbDown = false;
    bool gameRmbDown = false;
    bool gameInteractKeyDown = false;
    bool prevGameLeftPrimaryBtn = false;
    bool prevGameLeftSecondaryBtn = false;
    bool gameWaitTriggerReleaseAfterUi = false;
    bool gameWaitGripReleaseAfterUi = false;
    bool gameWaitInteractReleaseAfterUi = false;
    uint32_t gameInputLogCount = 0;

    void ReleaseGameplayInputs(bool releaseLmb = true, bool releaseRmb = true, bool releaseInteract = true);
    void ReleaseAllInjectedInputs();

    bool EnsureDeviceResources(ID3D12Device* dev, ID3D12CommandQueue* queue, IDXGISwapChain3* sc);
    bool CreatePipelines();
    bool CreateProceduralMeshes();
    bool EnsureCaptureTargets(uint32_t w, uint32_t h, DXGI_FORMAT colorFmt, DXGI_FORMAT depthFmt);
    bool EnsureEyeTargets(uint32_t w, uint32_t h, DXGI_FORMAT colorFmt);
    void RefreshSwapchainBackbufPtrs();
    bool RecreateCommandList();
    void UpdateCaptureDescriptors();
    void WaitForGpu();
    void RenderVrFrame();
    void ShutdownResources();
};

namespace {

// Hooked function pointers
using PFN_CreateSwapChain = HRESULT(STDMETHODCALLTYPE*)(IDXGIFactory*, IUnknown*, DXGI_SWAP_CHAIN_DESC*, IDXGISwapChain**);
using PFN_CreateSwapChainForHwnd = HRESULT(STDMETHODCALLTYPE*)(
    IDXGIFactory2*, IUnknown*, HWND, const DXGI_SWAP_CHAIN_DESC1*,
    const DXGI_SWAP_CHAIN_FULLSCREEN_DESC*, IDXGIOutput*, IDXGISwapChain1**);
using PFN_Present = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT);
using PFN_Present1 = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain1*, UINT, UINT, const DXGI_PRESENT_PARAMETERS*);
using PFN_ResizeBuffers = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT, UINT, DXGI_FORMAT, UINT);
using PFN_CreateDepthStencilView = void(STDMETHODCALLTYPE*)(
    ID3D12Device*, ID3D12Resource*, const D3D12_DEPTH_STENCIL_VIEW_DESC*, D3D12_CPU_DESCRIPTOR_HANDLE);
using PFN_CreateRenderTargetView = void(STDMETHODCALLTYPE*)(
    ID3D12Device*, ID3D12Resource*, const D3D12_RENDER_TARGET_VIEW_DESC*, D3D12_CPU_DESCRIPTOR_HANDLE);
using PFN_OMSetRenderTargets = void(STDMETHODCALLTYPE*)(
    ID3D12GraphicsCommandList*, UINT, const D3D12_CPU_DESCRIPTOR_HANDLE*, BOOL, const D3D12_CPU_DESCRIPTOR_HANDLE*);
using PFN_ResourceBarrier = void(STDMETHODCALLTYPE*)(
    ID3D12GraphicsCommandList*, UINT, const D3D12_RESOURCE_BARRIER*);

PFN_CreateSwapChain g_origCreateSwapChain = nullptr;
PFN_CreateSwapChainForHwnd g_origCreateSwapChainForHwnd = nullptr;
PFN_Present g_origPresent = nullptr;
PFN_Present1 g_origPresent1 = nullptr;
PFN_ResizeBuffers g_origResizeBuffers = nullptr;
PFN_CreateDepthStencilView g_origCreateDSV = nullptr;
PFN_CreateRenderTargetView g_origCreateRTV = nullptr;
PFN_OMSetRenderTargets g_origOMSetRenderTargets = nullptr;
PFN_ResourceBarrier g_origResourceBarrier = nullptr;

D3D12Hook::Impl* g_impl = nullptr;
thread_local bool t_inPresent = false;

struct ScopedThreadBool {
    bool& flag;
    bool entered = false;

    explicit ScopedThreadBool(bool& f) : flag(f) {
        if (!flag) {
            flag = true;
            entered = true;
        }
    }

    ~ScopedThreadBool() {
        if (entered) {
            flag = false;
        }
    }
};

void TransitionResource(ID3D12GraphicsCommandList* cmdList,
                        ID3D12Resource* res,
                        D3D12_RESOURCE_STATES before,
                        D3D12_RESOURCE_STATES after) {
    if (!cmdList || !res || before == after) return;
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    b.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    b.Transition.pResource = res;
    b.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    b.Transition.StateBefore = before;
    b.Transition.StateAfter = after;
    if (g_origResourceBarrier) {
        g_origResourceBarrier(cmdList, 1, &b);
    } else {
        cmdList->ResourceBarrier(1, &b);
    }
}

void UavBarrier(ID3D12GraphicsCommandList* cmdList, ID3D12Resource* res) {
    if (!cmdList || !res) return;
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    b.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    b.UAV.pResource = res;
    if (g_origResourceBarrier) {
        g_origResourceBarrier(cmdList, 1, &b);
    } else {
        cmdList->ResourceBarrier(1, &b);
    }
}

void LogDeviceRemovedReason(ID3D12Device* dev, const char* context, HRESULT hr) {
    const DWORD tid = GetCurrentThreadId();
    if (!dev) {
        if (FAILED(hr)) {
            LogError("[tid=%lu] D3D12 %s failed (hr=0x%08lX)",
                     tid, context, static_cast<unsigned long>(hr));
        }
        return;
    }
    const HRESULT reason = dev->GetDeviceRemovedReason();
    if (reason != S_OK) {
        LogError("[tid=%lu] D3D12 %s failed (hr=0x%08lX, DeviceRemovedReason=0x%08lX)",
                 tid, context,
                 static_cast<unsigned long>(hr),
                 static_cast<unsigned long>(reason));
    } else if (FAILED(hr)) {
        LogError("[tid=%lu] D3D12 %s failed (hr=0x%08lX)",
                 tid, context, static_cast<unsigned long>(hr));
    }
}

void LogSwapChainFailureDeviceReason(IUnknown* pDevice, const char* context, HRESULT hr) {
    ComPtr<ID3D12Device> dev;
    if (pDevice) {
        ComPtr<ID3D12CommandQueue> queue;
        if (SUCCEEDED(pDevice->QueryInterface(IID_PPV_ARGS(&queue)))) {
            queue->GetDevice(IID_PPV_ARGS(&dev));
        } else {
            pDevice->QueryInterface(IID_PPV_ARGS(&dev));
        }
    }
    LogDeviceRemovedReason(dev.Get(), context, hr);
}

void HookDeviceAndCommandListVtables(ID3D12Device* dev);
void HookSwapChainVtable(IDXGISwapChain* sc);

void OnSwapChainCreated(IUnknown* pDevice, IDXGISwapChain* sc) {
    if (!pDevice || !sc) return;
    ComPtr<ID3D12CommandQueue> queue;
    if (SUCCEEDED(pDevice->QueryInterface(IID_PPV_ARGS(&queue)))) {
        ComPtr<ID3D12Device> dev;
        if (SUCCEEDED(queue->GetDevice(IID_PPV_ARGS(&dev)))) {
            HookDeviceAndCommandListVtables(dev.Get());
            HookSwapChainVtable(sc);
            ComPtr<IDXGISwapChain3> sc3;
            if (g_impl && SUCCEEDED(sc->QueryInterface(IID_PPV_ARGS(&sc3)))) {
                std::lock_guard<std::mutex> lock(g_impl->pipelineMutex);
                g_impl->EnsureDeviceResources(dev.Get(), queue.Get(), sc3.Get());
            }
        }
    }
}

HRESULT STDMETHODCALLTYPE Hook_CreateSwapChain(
    IDXGIFactory* self, IUnknown* pDevice, DXGI_SWAP_CHAIN_DESC* pDesc, IDXGISwapChain** ppSwapChain) {
    const DWORD tid = GetCurrentThreadId();
    LogInfo("[tid=%lu] Hook_CreateSwapChain entry (%ux%u, fmt=%d)",
            tid,
            pDesc ? pDesc->BufferDesc.Width : 0u,
            pDesc ? pDesc->BufferDesc.Height : 0u,
            pDesc ? static_cast<int>(pDesc->BufferDesc.Format) : -1);
    HRESULT hr = g_origCreateSwapChain(self, pDevice, pDesc, ppSwapChain);
    LogInfo("[tid=%lu] Hook_CreateSwapChain exit (hr=0x%08lX, sc=%p)",
            tid, static_cast<unsigned long>(hr),
            (ppSwapChain && *ppSwapChain) ? static_cast<void*>(*ppSwapChain) : nullptr);
    if (FAILED(hr)) {
        LogSwapChainFailureDeviceReason(pDevice, "CreateSwapChain", hr);
    } else if (ppSwapChain && *ppSwapChain) {
        OnSwapChainCreated(pDevice, *ppSwapChain);
    }
    return hr;
}

HRESULT STDMETHODCALLTYPE Hook_CreateSwapChainForHwnd(
    IDXGIFactory2* self, IUnknown* pDevice, HWND hWnd, const DXGI_SWAP_CHAIN_DESC1* pDesc,
    const DXGI_SWAP_CHAIN_FULLSCREEN_DESC* pFsDesc, IDXGIOutput* pRestrict, IDXGISwapChain1** ppSwapChain) {
    const DWORD tid = GetCurrentThreadId();
    LogInfo("[tid=%lu] Hook_CreateSwapChainForHwnd entry (hwnd=%p, %ux%u, fmt=%d)",
            tid, static_cast<void*>(hWnd),
            pDesc ? pDesc->Width : 0u,
            pDesc ? pDesc->Height : 0u,
            pDesc ? static_cast<int>(pDesc->Format) : -1);
    HRESULT hr = g_origCreateSwapChainForHwnd(self, pDevice, hWnd, pDesc, pFsDesc, pRestrict, ppSwapChain);
    LogInfo("[tid=%lu] Hook_CreateSwapChainForHwnd exit (hr=0x%08lX, sc=%p)",
            tid, static_cast<unsigned long>(hr),
            (ppSwapChain && *ppSwapChain) ? static_cast<void*>(*ppSwapChain) : nullptr);
    if (FAILED(hr)) {
        LogSwapChainFailureDeviceReason(pDevice, "CreateSwapChainForHwnd", hr);
    } else if (ppSwapChain && *ppSwapChain) {
        OnSwapChainCreated(pDevice, *ppSwapChain);
    }
    return hr;
}

void STDMETHODCALLTYPE Hook_CreateDepthStencilView(
    ID3D12Device* self, ID3D12Resource* pResource,
    const D3D12_DEPTH_STENCIL_VIEW_DESC* pDesc, D3D12_CPU_DESCRIPTOR_HANDLE dest) {
    g_origCreateDSV(self, pResource, pDesc, dest);
    if (g_impl && pResource) {
        std::lock_guard<std::mutex> lock(g_impl->mapMutex);
        g_impl->dsvResourceMap[dest.ptr] = pResource;
        DXGI_FORMAT fmt = pDesc ? pDesc->Format : pResource->GetDesc().Format;
        g_impl->dsvFormatMap[dest.ptr] = fmt;
    }
}

void STDMETHODCALLTYPE Hook_CreateRenderTargetView(
    ID3D12Device* self, ID3D12Resource* pResource,
    const D3D12_RENDER_TARGET_VIEW_DESC* pDesc, D3D12_CPU_DESCRIPTOR_HANDLE dest) {
    g_origCreateRTV(self, pResource, pDesc, dest);
    if (g_impl && pResource) {
        std::lock_guard<std::mutex> lock(g_impl->mapMutex);
        g_impl->rtvResourceMap[dest.ptr] = pResource;
    }
}

void STDMETHODCALLTYPE Hook_ResourceBarrier(
    ID3D12GraphicsCommandList* self, UINT numBarriers, const D3D12_RESOURCE_BARRIER* pBarriers) {
    g_origResourceBarrier(self, numBarriers, pBarriers);
    if (!g_impl || !g_impl->pipelineReady.load(std::memory_order_acquire) ||
        !g_impl->vrSessionActiveFast.load(std::memory_order_relaxed) ||
        self == g_impl->cmdList.Get() || self->GetType() == D3D12_COMMAND_LIST_TYPE_BUNDLE || !pBarriers) {
        return;
    }
    std::lock_guard<std::mutex> lock(g_impl->mapMutex);
    for (UINT i = 0; i < numBarriers; ++i) {
        const auto& b = pBarriers[i];
        if (b.Type != D3D12_RESOURCE_BARRIER_TYPE_TRANSITION || !b.Transition.pResource ||
            (b.Flags & D3D12_RESOURCE_BARRIER_FLAG_BEGIN_ONLY) != 0) {
            continue;
        }
        if (b.Transition.Subresource != D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES && b.Transition.Subresource != 0) {
            continue;
        }
        const D3D12_RESOURCE_DESC desc = b.Transition.pResource->GetDesc();
        if (desc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE2D &&
            desc.Width == g_impl->backbufferWidth && desc.Height == g_impl->backbufferHeight &&
            desc.SampleDesc.Count == 1) {
            g_impl->resourceStates[b.Transition.pResource] = b.Transition.StateAfter;
            if (b.Transition.StateBefore == D3D12_RESOURCE_STATE_COPY_DEST &&
                b.Transition.StateAfter == D3D12_RESOURCE_STATE_RENDER_TARGET) {
                const auto& bbs = g_impl->swapchainBackbufPtrs;
                if (std::find(bbs.begin(), bbs.end(), b.Transition.pResource) != bbs.end()) {
                    g_impl->backbufCopiedToThisFrame = true;
                }
            }
        }
    }
}

void STDMETHODCALLTYPE Hook_OMSetRenderTargets(
    ID3D12GraphicsCommandList* self, UINT numRtvs,
    const D3D12_CPU_DESCRIPTOR_HANDLE* pRtvs, BOOL singleHandle,
    const D3D12_CPU_DESCRIPTOR_HANDLE* pDsv) {
    (void)singleHandle;
    bool doDepthCapture = false;
    bool logCapture = false;
    ComPtr<ID3D12Resource> copySrcDepth;
    ComPtr<ID3D12Resource> copyDstDepth;
    D3D12_RESOURCE_STATES srcDepthState = D3D12_RESOURCE_STATE_DEPTH_WRITE;
    uint32_t capW = 0;
    uint32_t capH = 0;
    DXGI_FORMAT capDepthFmt = DXGI_FORMAT_UNKNOWN;

    bool doPreHudCapture = false;
    bool logPreHudCapture = false;
    ComPtr<ID3D12Resource> copySrcPreHud;
    ComPtr<ID3D12Resource> copyDstPreHud;

    if (g_impl && g_impl->pipelineReady.load(std::memory_order_acquire) &&
        g_impl->vrSessionActiveFast.load(std::memory_order_relaxed) &&
        self != g_impl->cmdList.Get() && self->GetType() != D3D12_COMMAND_LIST_TYPE_BUNDLE) {
        std::lock_guard<std::mutex> lock(g_impl->mapMutex);

        // Pre-HUD world color capture: safely snapshot swapchain backbuffer right before HUD pass
        if (numRtvs > 0 && pRtvs && pRtvs[0].ptr != 0) {
            auto itRtv = g_impl->rtvResourceMap.find(pRtvs[0].ptr);
            if (itRtv != g_impl->rtvResourceMap.end() && itRtv->second) {
                ID3D12Resource* rtvPtr = itRtv->second.Get();
                const auto& bbs = g_impl->swapchainBackbufPtrs;
                const bool isSwapchainBackbuf =
                    std::find(bbs.begin(), bbs.end(), rtvPtr) != bbs.end();
                if (isSwapchainBackbuf) {
                    const bool noDsv = (!pDsv || pDsv->ptr == 0);
                    const bool worldAlreadyWritten =
                        (g_impl->backbufRtvBindCountThisFrame > 0u) || g_impl->backbufCopiedToThisFrame;
                    if (g_impl->hudQuadCaptureWanted.load(std::memory_order_relaxed) &&
                        g_impl->sawFullResDepthThisFrame &&
                        !g_impl->preHudColorCapturedThisFrame &&
                        noDsv &&
                        worldAlreadyWritten &&
                        g_impl->preHudWorldColor &&
                        CanCopyTexture2D(g_impl->preHudWorldColor.Get(), rtvPtr, false)) {
                        auto rtvStateIt = g_impl->resourceStates.find(rtvPtr);
                        if (rtvStateIt != g_impl->resourceStates.end() &&
                            rtvStateIt->second == D3D12_RESOURCE_STATE_RENDER_TARGET) {
                            copySrcPreHud = itRtv->second;
                            copyDstPreHud = g_impl->preHudWorldColor;
                            g_impl->preHudColorCapturedThisFrame = true;
                            doPreHudCapture = true;
                            if (g_impl->preHudCaptureLogCount < 5u) {
                                ++g_impl->preHudCaptureLogCount;
                                logPreHudCapture = true;
                            }
                        }
                    }
                    ++g_impl->backbufRtvBindCountThisFrame;
                }
            }
        }

        if (pDsv && pDsv->ptr != 0) {
            auto itDsv = g_impl->dsvResourceMap.find(pDsv->ptr);
            if (itDsv != g_impl->dsvResourceMap.end() && itDsv->second) {
                const D3D12_RESOURCE_DESC dDesc = itDsv->second->GetDesc();
                if (dDesc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE2D &&
                    dDesc.Width == g_impl->backbufferWidth && dDesc.Height == g_impl->backbufferHeight &&
                    dDesc.SampleDesc.Count == 1 && dDesc.MipLevels == 1 && dDesc.DepthOrArraySize == 1) {
                    g_impl->candidateDepthRes = itDsv->second;
                    auto fmtIt = g_impl->dsvFormatMap.find(pDsv->ptr);
                    g_impl->candidateDepthFormat = (fmtIt != g_impl->dsvFormatMap.end())
                                                       ? fmtIt->second
                                                       : dDesc.Format;
                    g_impl->sawFullResDepthThisFrame = true;
                    if (g_impl->resourceStates.find(itDsv->second.Get()) == g_impl->resourceStates.end()) {
                        g_impl->resourceStates[itDsv->second.Get()] = D3D12_RESOURCE_STATE_DEPTH_WRITE;
                    }
                }
            }
        } else if (g_impl->depthCaptureWanted.load(std::memory_order_relaxed) &&
                   g_impl->sawFullResDepthThisFrame && !g_impl->depthCapturedThisFrame &&
                   g_impl->candidateDepthRes && numRtvs > 0 && pRtvs && pRtvs[0].ptr != 0) {
            // Capture the completed full-res 3D scene depth buffer as soon as Teardown transitions
            // to its first post-3D pass (no DSV). Color is always captured reliably from the
            // swapchain backbuffer at Present (guaranteed final tonemapped LDR frame).
            const D3D12_RESOURCE_DESC dDesc = g_impl->candidateDepthRes->GetDesc();
            const DXGI_FORMAT typelessDepthFmt = DepthFormatToTypeless(g_impl->candidateDepthFormat);
            const bool depthTargetMatches =
                g_impl->capturedWorldDepth &&
                g_impl->capturedDepthTypelessFormat == typelessDepthFmt &&
                CanCopyTexture2D(g_impl->capturedWorldDepth.Get(), g_impl->candidateDepthRes.Get(), true);

            if (!depthTargetMatches) {
                if (!g_impl->captureTargetsDirty ||
                    g_impl->desiredCaptureW != static_cast<uint32_t>(dDesc.Width) ||
                    g_impl->desiredCaptureH != dDesc.Height ||
                    g_impl->desiredCaptureDepthFmt != g_impl->candidateDepthFormat) {
                    LogInfo("[tid=%lu] Hook_OMSetRenderTargets scheduling depth target rebuild (%ux%u, depthFmt=%d)",
                            GetCurrentThreadId(),
                            static_cast<uint32_t>(dDesc.Width), dDesc.Height,
                            static_cast<int>(g_impl->candidateDepthFormat));
                }
                g_impl->desiredCaptureW = static_cast<uint32_t>(dDesc.Width);
                g_impl->desiredCaptureH = dDesc.Height;
                g_impl->desiredCaptureDepthFmt = g_impl->candidateDepthFormat;
                g_impl->captureTargetsDirty = true;
            } else {
                auto depthStateIt = g_impl->resourceStates.find(g_impl->candidateDepthRes.Get());
                if (depthStateIt != g_impl->resourceStates.end()) {
                    srcDepthState = depthStateIt->second;
                    copySrcDepth = g_impl->candidateDepthRes;
                    copyDstDepth = g_impl->capturedWorldDepth;
                    g_impl->depthCapturedThisFrame = true;
                    doDepthCapture = true;
                    if (g_impl->captureLogCount < 5) {
                        ++g_impl->captureLogCount;
                        logCapture = true;
                        capW = static_cast<uint32_t>(dDesc.Width);
                        capH = dDesc.Height;
                        capDepthFmt = g_impl->candidateDepthFormat;
                    }
                }
            }
        }
    }

    if (doDepthCapture && copySrcDepth && copyDstDepth) {
        if (logCapture) {
            LogInfo("[tid=%lu] Hook_OMSetRenderTargets depth capture (%ux%u, depthFmt=%d, depthState=0x%X)",
                    GetCurrentThreadId(), capW, capH,
                    static_cast<int>(capDepthFmt),
                    static_cast<unsigned int>(srcDepthState));
        }
        TransitionResource(self, copySrcDepth.Get(), srcDepthState, D3D12_RESOURCE_STATE_COPY_SOURCE);
        TransitionResource(self, copyDstDepth.Get(),
                           D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
        self->CopyResource(copyDstDepth.Get(), copySrcDepth.Get());
        TransitionResource(self, copyDstDepth.Get(),
                           D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        TransitionResource(self, copySrcDepth.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, srcDepthState);
    }

    if (doPreHudCapture && copySrcPreHud && copyDstPreHud) {
        if (logPreHudCapture) {
            const auto pDesc = copySrcPreHud->GetDesc();
            LogInfo("[tid=%lu] Hook_OMSetRenderTargets pre-HUD color capture (%llux%u, fmt=%d)",
                    GetCurrentThreadId(),
                    static_cast<unsigned long long>(pDesc.Width), pDesc.Height,
                    static_cast<int>(pDesc.Format));
        }
        TransitionResource(self, copySrcPreHud.Get(),
                           D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_COPY_SOURCE);
        TransitionResource(self, copyDstPreHud.Get(),
                           D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
        self->CopyResource(copyDstPreHud.Get(), copySrcPreHud.Get());
        TransitionResource(self, copyDstPreHud.Get(),
                           D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        TransitionResource(self, copySrcPreHud.Get(),
                           D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
    }

    g_origOMSetRenderTargets(self, numRtvs, pRtvs, singleHandle, pDsv);
}

template <typename PresentFn>
HRESULT HandlePresentHook(const char* hookName, const char* origName, IDXGISwapChain* self,
                          UINT syncInterval, UINT flags, PresentFn&& callOrig) {
    const DWORD tid = GetCurrentThreadId();
    ScopedThreadBool reentrancyGuard(t_inPresent);
    if (!reentrancyGuard.entered) {
        if (g_impl && g_impl->reentrantPresentLogCount.fetch_add(1, std::memory_order_relaxed) < 5) {
            LogInfo("[tid=%lu] %s re-entrant call bypassed (sc=%p)",
                    tid, hookName, static_cast<void*>(self));
        }
        return callOrig();
    }

    bool shouldLogTrace = false;
    uint32_t traceId = 0;
    ComPtr<ID3D12Device> dev;
    if (g_impl) {
        std::lock_guard<std::mutex> lock(g_impl->pipelineMutex);
        dev = g_impl->device;
        const bool isTargetSc = (g_impl->swapChain.Get() == self);
        const bool ready = g_impl->pipelineReady.load(std::memory_order_acquire);
        if (isTargetSc && g_impl->presentLogCount < 5) {
            shouldLogTrace = true;
            traceId = g_impl->presentLogCount++;
            LogInfo("[tid=%lu] %s entry #%u (sc=%p, sync=%u, flags=0x%X, ready=%d)",
                    tid, hookName, traceId, static_cast<void*>(self), syncInterval, flags, ready ? 1 : 0);
        }
        if (isTargetSc && ready) {
            g_impl->RenderVrFrame();
        }
    }

    HRESULT hr = callOrig();
    if (shouldLogTrace) {
        LogInfo("[tid=%lu] %s return #%u (hr=0x%08lX)",
                tid, origName, traceId, static_cast<unsigned long>(hr));
    }
    if (FAILED(hr)) {
        if (!dev && self) {
            self->GetDevice(IID_PPV_ARGS(&dev));
        }
        LogDeviceRemovedReason(dev.Get(), hookName, hr);
    }
    return hr;
}

HRESULT STDMETHODCALLTYPE Hook_Present(IDXGISwapChain* self, UINT syncInterval, UINT flags) {
    const auto& xr = OpenXRBridge::Instance();
    const bool vrFocusedActive = xr.IsSessionRunning() && xr.IsSessionFocused() && !xr.IsStandby();
    const UINT effectiveSync = vrFocusedActive ? 0u : syncInterval;
    return HandlePresentHook("Hook_Present", "g_origPresent", self, syncInterval, flags, [&]() {
        return g_origPresent(self, effectiveSync, flags);
    });
}

HRESULT STDMETHODCALLTYPE Hook_Present1(
    IDXGISwapChain1* self, UINT syncInterval, UINT flags, const DXGI_PRESENT_PARAMETERS* pParams) {
    const auto& xr = OpenXRBridge::Instance();
    const bool vrFocusedActive = xr.IsSessionRunning() && xr.IsSessionFocused() && !xr.IsStandby();
    const UINT effectiveSync = vrFocusedActive ? 0u : syncInterval;
    return HandlePresentHook("Hook_Present1", "g_origPresent1", self, syncInterval, flags, [&]() {
        return g_origPresent1(self, effectiveSync, flags, pParams);
    });
}

HRESULT STDMETHODCALLTYPE Hook_ResizeBuffers(
    IDXGISwapChain* self, UINT bufferCount, UINT width, UINT height, DXGI_FORMAT newFormat, UINT flags) {
    const DWORD tid = GetCurrentThreadId();
    bool isTargetSc = false;
    ComPtr<ID3D12Device> dev;
    if (g_impl) {
        std::lock_guard<std::mutex> lock(g_impl->pipelineMutex);
        isTargetSc = (g_impl->swapChain.Get() == self);
        dev = g_impl->device;
        if (isTargetSc) {
            LogInfo("[tid=%lu] Hook_ResizeBuffers entry (buf=%u, %ux%u, fmt=%d, flags=0x%X)",
                    tid, bufferCount, width, height, static_cast<int>(newFormat), flags);
            g_impl->WaitForGpu();
            {
                // Release every ComPtr reference to swapchain backbuffers held in rtvResourceMap so
                // IDXGISwapChain::ResizeBuffers cannot fail with DXGI_ERROR_INVALID_CALL (0x887A0001).
                std::vector<ID3D12Resource*> backbufPtrs;
                DXGI_SWAP_CHAIN_DESC1 oldDesc{};
                if (g_impl->swapChain && SUCCEEDED(g_impl->swapChain->GetDesc1(&oldDesc))) {
                    for (UINT bi = 0; bi < oldDesc.BufferCount; ++bi) {
                        ComPtr<ID3D12Resource> bb;
                        if (SUCCEEDED(g_impl->swapChain->GetBuffer(bi, IID_PPV_ARGS(&bb))) && bb) {
                            backbufPtrs.push_back(bb.Get());
                        }
                    }
                }
                std::lock_guard<std::mutex> mapLock(g_impl->mapMutex);
                for (auto it = g_impl->rtvResourceMap.begin(); it != g_impl->rtvResourceMap.end(); ) {
                    ID3D12Resource* resPtr = it->second.Get();
                    const bool isBackbuf = std::find(backbufPtrs.begin(), backbufPtrs.end(), resPtr) != backbufPtrs.end();
                    if (isBackbuf || !resPtr) {
                        it = g_impl->rtvResourceMap.erase(it);
                    } else {
                        ++it;
                    }
                }
                g_impl->capturedWorldColor.Reset();
                g_impl->capturedWorldDepth.Reset();
                g_impl->preHudWorldColor.Reset();
                g_impl->hudQuadIntermediate.Reset();
                g_impl->hudQuadState = D3D12_RESOURCE_STATE_COMMON;
                g_impl->swapchainBackbufPtrs.clear();
                g_impl->eyeCapturedColor[0].Reset();
                g_impl->eyeCapturedColor[1].Reset();
                g_impl->desktopMirrorEye0.Reset();
                g_impl->eyeCapturedValid = {false, false};
                g_impl->eyeCapturedFrameSeq = {0, 0};
                g_impl->desktopMirrorValid = false;
                g_impl->capturedColorFormat = DXGI_FORMAT_UNKNOWN;
                g_impl->capturedDepthTypelessFormat = DXGI_FORMAT_UNKNOWN;
                g_impl->candidateDepthRes.Reset();
                g_impl->candidateColorRes.Reset();
                g_impl->resourceStates.clear();
                g_impl->sawFullResDepthThisFrame = false;
                g_impl->depthCapturedThisFrame = false;
                g_impl->preHudColorCapturedThisFrame = false;
                g_impl->backbufRtvBindCountThisFrame = 0;
                g_impl->backbufCopiedToThisFrame = false;
                g_impl->captureTargetsDirty = false;
            }
        }
    }
    HRESULT hr = g_origResizeBuffers(self, bufferCount, width, height, newFormat, flags);
    if (isTargetSc) {
        LogInfo("[tid=%lu] Hook_ResizeBuffers exit (hr=0x%08lX)",
                tid, static_cast<unsigned long>(hr));
    }
    if (FAILED(hr)) {
        if (!dev && self) {
            self->GetDevice(IID_PPV_ARGS(&dev));
        }
        LogDeviceRemovedReason(dev.Get(), "ResizeBuffers", hr);
    }
    if (SUCCEEDED(hr) && g_impl) {
        std::lock_guard<std::mutex> lock(g_impl->pipelineMutex);
        if (g_impl->swapChain.Get() == self) {
            DXGI_SWAP_CHAIN_DESC1 desc{};
            if (SUCCEEDED(g_impl->swapChain->GetDesc1(&desc))) {
                std::lock_guard<std::mutex> mapLock(g_impl->mapMutex);
                g_impl->backbufferWidth = desc.Width;
                g_impl->backbufferHeight = desc.Height;
                g_impl->backbufferFormat = desc.Format;
            }
            g_impl->RefreshSwapchainBackbufPtrs();
        }
    }
    return hr;
}

std::once_flag g_hookDeviceOnce;
std::once_flag g_hookSwapChainOnce;

void HookDeviceAndCommandListVtables(ID3D12Device* dev) {
    std::call_once(g_hookDeviceOnce, [dev]() {
#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
        void** devVt = *reinterpret_cast<void***>(dev);
        // ID3D12Device::CreateRenderTargetView = slot 20, CreateDepthStencilView = slot 21
        if (MH_CreateHook(devVt[20], reinterpret_cast<void*>(&Hook_CreateRenderTargetView),
                          reinterpret_cast<void**>(&g_origCreateRTV)) == MH_OK) {
            MH_EnableHook(devVt[20]);
        }
        if (MH_CreateHook(devVt[21], reinterpret_cast<void*>(&Hook_CreateDepthStencilView),
                          reinterpret_cast<void**>(&g_origCreateDSV)) == MH_OK) {
            MH_EnableHook(devVt[21]);
        }

        ComPtr<ID3D12CommandAllocator> tmpAlloc;
        ComPtr<ID3D12GraphicsCommandList> tmpCmd;
        if (SUCCEEDED(dev->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&tmpAlloc))) &&
            SUCCEEDED(dev->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, tmpAlloc.Get(), nullptr,
                                             IID_PPV_ARGS(&tmpCmd)))) {
            void** clVt = *reinterpret_cast<void***>(tmpCmd.Get());
            // ID3D12GraphicsCommandList::ResourceBarrier = slot 26, OMSetRenderTargets = slot 46
            if (MH_CreateHook(clVt[26], reinterpret_cast<void*>(&Hook_ResourceBarrier),
                              reinterpret_cast<void**>(&g_origResourceBarrier)) == MH_OK) {
                MH_EnableHook(clVt[26]);
            }
            if (MH_CreateHook(clVt[46], reinterpret_cast<void*>(&Hook_OMSetRenderTargets),
                              reinterpret_cast<void**>(&g_origOMSetRenderTargets)) == MH_OK) {
                MH_EnableHook(clVt[46]);
            }
            tmpCmd->Close();
        }
        LogInfo("Hooked ID3D12Device RTV/DSV and ID3D12GraphicsCommandList ResourceBarrier/OMSetRenderTargets");
#else
        (void)dev;
#endif
    });
}

void HookSwapChainVtable(IDXGISwapChain* sc) {
    std::call_once(g_hookSwapChainOnce, [sc]() {
#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
        void** scVt = *reinterpret_cast<void***>(sc);
        // IDXGISwapChain::Present = 8, ResizeBuffers = 13, IDXGISwapChain1::Present1 = 22
        if (MH_CreateHook(scVt[8], reinterpret_cast<void*>(&Hook_Present),
                          reinterpret_cast<void**>(&g_origPresent)) == MH_OK) {
            MH_EnableHook(scVt[8]);
        }
        if (MH_CreateHook(scVt[13], reinterpret_cast<void*>(&Hook_ResizeBuffers),
                          reinterpret_cast<void**>(&g_origResizeBuffers)) == MH_OK) {
            MH_EnableHook(scVt[13]);
        }
        ComPtr<IDXGISwapChain1> sc1;
        if (SUCCEEDED(sc->QueryInterface(IID_PPV_ARGS(&sc1)))) {
            void** sc1Vt = *reinterpret_cast<void***>(sc1.Get());
            if (MH_CreateHook(sc1Vt[22], reinterpret_cast<void*>(&Hook_Present1),
                              reinterpret_cast<void**>(&g_origPresent1)) == MH_OK) {
                MH_EnableHook(sc1Vt[22]);
            }
        }
        LogInfo("Hooked IDXGISwapChain Present/Present1/ResizeBuffers");
#else
        (void)sc;
#endif
    });
}

} // namespace

void D3D12Hook::Impl::RefreshSwapchainBackbufPtrs() {
    std::vector<ID3D12Resource*> ptrs;
    if (swapChain) {
        DXGI_SWAP_CHAIN_DESC1 scDesc{};
        if (SUCCEEDED(swapChain->GetDesc1(&scDesc))) {
            ptrs.reserve(scDesc.BufferCount);
            for (UINT bi = 0; bi < scDesc.BufferCount; ++bi) {
                ComPtr<ID3D12Resource> bb;
                if (SUCCEEDED(swapChain->GetBuffer(bi, IID_PPV_ARGS(&bb))) && bb) {
                    ptrs.push_back(bb.Get());
                }
            }
        }
    }
    std::lock_guard<std::mutex> mapLock(mapMutex);
    swapchainBackbufPtrs = std::move(ptrs);
}

bool D3D12Hook::Impl::EnsureDeviceResources(ID3D12Device* dev, ID3D12CommandQueue* queue, IDXGISwapChain3* sc) {
    // Hook Teardown's statically linked Lua 5.1 base_open early (before level/mod Lua VMs are created)
    LuaBridge::Instance().TryHookInternalLua51Once();

    if (pipelineReady.load(std::memory_order_acquire)) {
        if (device.Get() == dev) {
            if (swapChain.Get() != sc) {
                WaitForGpu();
                swapChain = sc;
                commandQueue = queue;
                DXGI_SWAP_CHAIN_DESC1 scDesc{};
                if (SUCCEEDED(sc->GetDesc1(&scDesc))) {
                    std::lock_guard<std::mutex> mapLock(mapMutex);
                    backbufferWidth = scDesc.Width;
                    backbufferHeight = scDesc.Height;
                    backbufferFormat = scDesc.Format;
                }
                {
                    std::lock_guard<std::mutex> mapLock(mapMutex);
                    capturedWorldColor.Reset();
                    capturedWorldDepth.Reset();
                    preHudWorldColor.Reset();
                    hudQuadIntermediate.Reset();
                    hudQuadState = D3D12_RESOURCE_STATE_COMMON;
                    swapchainBackbufPtrs.clear();
                    eyeCapturedColor[0].Reset();
                    eyeCapturedColor[1].Reset();
                    desktopMirrorEye0.Reset();
                    eyeCapturedValid = {false, false};
                    eyeCapturedFrameSeq = {0, 0};
                    desktopMirrorValid = false;
                    capturedColorFormat = DXGI_FORMAT_UNKNOWN;
                    capturedDepthTypelessFormat = DXGI_FORMAT_UNKNOWN;
                    candidateDepthRes.Reset();
                    candidateColorRes.Reset();
                    resourceStates.clear();
                    sawFullResDepthThisFrame = false;
                    depthCapturedThisFrame = false;
                    preHudColorCapturedThisFrame = false;
                    backbufRtvBindCountThisFrame = 0;
                    backbufCopiedToThisFrame = false;
                    captureTargetsDirty = false;
                }
                RefreshSwapchainBackbufPtrs();
                LogInfo("[tid=%lu] Updated active swapchain (%ux%u)",
                        GetCurrentThreadId(), backbufferWidth, backbufferHeight);
            }
            return true;
        }
        ShutdownResources();
    }

    device = dev;
    commandQueue = queue;
    swapChain = sc;

    DXGI_SWAP_CHAIN_DESC1 scDesc{};
    if (SUCCEEDED(sc->GetDesc1(&scDesc))) {
        std::lock_guard<std::mutex> mapLock(mapMutex);
        backbufferWidth = scDesc.Width;
        backbufferHeight = scDesc.Height;
        backbufferFormat = scDesc.Format;
    }

    HRESULT hr = device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence));
    if (FAILED(hr)) {
        LogDeviceRemovedReason(device.Get(), "CreateFence", hr);
        return false;
    }
    fenceEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);

    for (uint32_t i = 0; i < kNumFramesInFlight; ++i) {
        hr = device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&cmdAllocators[i]));
        if (FAILED(hr)) {
            LogDeviceRemovedReason(device.Get(), "CreateCommandAllocator", hr);
            return false;
        }
        fenceValues[i] = 0;
    }
    hr = device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, cmdAllocators[0].Get(),
                                   nullptr, IID_PPV_ARGS(&cmdList));
    if (FAILED(hr)) {
        LogDeviceRemovedReason(device.Get(), "CreateCommandList", hr);
        return false;
    }
    hr = cmdList->Close();
    if (FAILED(hr)) {
        LogDeviceRemovedReason(device.Get(), "Initial cmdList->Close", hr);
        return false;
    }

    // Descriptor heaps
    D3D12_DESCRIPTOR_HEAP_DESC srvDesc{};
    srvDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    srvDesc.NumDescriptors = 18;
    srvDesc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    if (FAILED(device->CreateDescriptorHeap(&srvDesc, IID_PPV_ARGS(&srvUavHeap)))) return false;
    srvDescInc = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);

    D3D12_DESCRIPTOR_HEAP_DESC rtvDesc{};
    rtvDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
    rtvDesc.NumDescriptors = 2;
    if (FAILED(device->CreateDescriptorHeap(&rtvDesc, IID_PPV_ARGS(&rtvHeap)))) return false;
    rtvDescInc = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);

    D3D12_DESCRIPTOR_HEAP_DESC dsvDesc{};
    dsvDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV;
    dsvDesc.NumDescriptors = 2;
    if (FAILED(device->CreateDescriptorHeap(&dsvDesc, IID_PPV_ARGS(&dsvHeap)))) return false;
    dsvDescInc = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_DSV);

    // Upload CBV buffer: kCbSlotsPerFrame (32) slots of 256B per frame-in-flight
    const UINT64 cbSize = kNumFramesInFlight * static_cast<UINT64>(kCbSlotsPerFrame) * 256ull;
    D3D12_HEAP_PROPERTIES heapUpload{D3D12_HEAP_TYPE_UPLOAD};
    D3D12_RESOURCE_DESC bufDesc{};
    bufDesc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    bufDesc.Width = cbSize;
    bufDesc.Height = 1;
    bufDesc.DepthOrArraySize = 1;
    bufDesc.MipLevels = 1;
    bufDesc.SampleDesc.Count = 1;
    bufDesc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    if (FAILED(device->CreateCommittedResource(&heapUpload, D3D12_HEAP_FLAG_NONE, &bufDesc,
                                               D3D12_RESOURCE_STATE_GENERIC_READ, nullptr,
                                               IID_PPV_ARGS(&cbUploadBuffer)))) {
        return false;
    }
    HRESULT mapHr = cbUploadBuffer->Map(0, nullptr, reinterpret_cast<void**>(&cbMappedPtr));
    if (FAILED(mapHr) || !cbMappedPtr) {
        LogDeviceRemovedReason(device.Get(), "cbUploadBuffer->Map", mapHr);
        return false;
    }

    QueryPerformanceFrequency(&qpcFreq);
    // Launch lightweight OpenXR runtime/HMD probe on a background thread so flat-screen startup
    // is 100% instant (0 ms stall on xrCreateInstance when no VR runtime/headset is active).
    if (!xrProbeStarted) {
        xrProbeStarted = true;
        xrProbeHandled = false;
        xrProbeState.store(0, std::memory_order_release);
        xrProbeThread = std::thread([this]() {
            const bool ready = OpenXRBridge::ProbeRuntimeAvailable();
            xrProbeState.store(ready ? 1 : -1, std::memory_order_release);
        });
    }
    lastXrRetryTickMs = GetTickCount64();
    const OpenXRConfig xrCfg = OpenXRBridge::Instance().GetConfig();
    eyeWidth = xrCfg.eyeWidth;
    eyeHeight = xrCfg.eyeHeight;
    eyeTargetFormat = NonSrgbFormat(OpenXRBridge::Instance().GetEyeSwapchainFormat());

    if (!CreatePipelines() || !CreateProceduralMeshes() ||
        !EnsureEyeTargets(eyeWidth, eyeHeight, eyeTargetFormat)) {
        LogDeviceRemovedReason(device.Get(), "EnsureDeviceResources pipeline/targets", E_FAIL);
        return false;
    }

    if (!EnsureCaptureTargets(backbufferWidth, backbufferHeight, backbufferFormat, DXGI_FORMAT_D32_FLOAT)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(init)", E_FAIL);
    }
    RefreshSwapchainBackbufPtrs();
    pipelineReady.store(true, std::memory_order_release);
    LogInfo("[tid=%lu] D3D12Hook VR pipeline ready (desktop %ux%u -> stereo %ux%u)",
            GetCurrentThreadId(), backbufferWidth, backbufferHeight, eyeWidth, eyeHeight);
    return true;
}

bool D3D12Hook::Impl::CreatePipelines() {
    HMODULE d3dCompiler = LoadLibraryA("d3dcompiler_47.dll");
    if (!d3dCompiler) {
        LogError("d3dcompiler_47.dll not found; cannot compile HLSL shaders");
        return false;
    }
    using PFN_D3DCompileFromFile = HRESULT(WINAPI*)(
        LPCWSTR, const D3D_SHADER_MACRO*, ID3DInclude*, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob**, ID3DBlob**);
    auto pfnD3DCompileFromFile = reinterpret_cast<PFN_D3DCompileFromFile>(
        GetProcAddress(d3dCompiler, "D3DCompileFromFile"));
    auto pD3DSerializeRootSignature = reinterpret_cast<PFN_D3D12_SERIALIZE_ROOT_SIGNATURE>(
        GetProcAddress(GetModuleHandleA("d3d12.dll"), "D3D12SerializeRootSignature"));
    if (!pfnD3DCompileFromFile || !pD3DSerializeRootSignature) {
        return false;
    }

    // 1. depth_reproject.hlsl RootSignature:
    //   [0] RootCBV b0 (ReprojectParams)
    //   [1] DescriptorTable SRV t0..t1 (g_SrcColor, g_SrcDepth)
    //   [2] DescriptorTable UAV u0..u1 (g_DstColor, g_DstDepth)
    //   Static Samplers s0 (LinearClamp), s1 (PointClamp)
    {
        D3D12_DESCRIPTOR_RANGE srvRange{};
        srvRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        srvRange.NumDescriptors = 2;
        srvRange.BaseShaderRegister = 0;

        D3D12_DESCRIPTOR_RANGE uavRange{};
        uavRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
        uavRange.NumDescriptors = 2;
        uavRange.BaseShaderRegister = 0;

        D3D12_ROOT_PARAMETER params[3]{};
        params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
        params[0].Descriptor.ShaderRegister = 0;

        params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[1].DescriptorTable.NumDescriptorRanges = 1;
        params[1].DescriptorTable.pDescriptorRanges = &srvRange;

        params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[2].DescriptorTable.NumDescriptorRanges = 1;
        params[2].DescriptorTable.pDescriptorRanges = &uavRange;

        D3D12_STATIC_SAMPLER_DESC samplers[2]{};
        for (int i = 0; i < 2; ++i) {
            samplers[i].Filter = (i == 0) ? D3D12_FILTER_MIN_MAG_MIP_LINEAR : D3D12_FILTER_MIN_MAG_MIP_POINT;
            samplers[i].AddressU = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
            samplers[i].AddressV = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
            samplers[i].AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
            samplers[i].MaxLOD = D3D12_FLOAT32_MAX;
            samplers[i].ShaderRegister = static_cast<UINT>(i);
            samplers[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        }

        D3D12_ROOT_SIGNATURE_DESC rsDesc{};
        rsDesc.NumParameters = 3;
        rsDesc.pParameters = params;
        rsDesc.NumStaticSamplers = 2;
        rsDesc.pStaticSamplers = samplers;

        ComPtr<ID3DBlob> sigBlob, errBlob;
        if (FAILED(pD3DSerializeRootSignature(&rsDesc, D3D_ROOT_SIGNATURE_VERSION_1, &sigBlob, &errBlob))) {
            return false;
        }
        if (FAILED(device->CreateRootSignature(0, sigBlob->GetBufferPointer(), sigBlob->GetBufferSize(),
                                               IID_PPV_ARGS(&reprojectRootSig)))) {
            return false;
        }

        const auto csPath = ResolveShaderPath(L"depth_reproject.hlsl");
        ComPtr<ID3DBlob> csBlob, csErr;
        HRESULT hr = pfnD3DCompileFromFile(csPath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
                                           "CSMain", "cs_5_1", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                           &csBlob, &csErr);
        if (FAILED(hr)) {
            LogError("Compile depth_reproject.hlsl failed: %s",
                     csErr ? static_cast<const char*>(csErr->GetBufferPointer()) : "file not found");
            return false;
        }

        D3D12_COMPUTE_PIPELINE_STATE_DESC psoDesc{};
        psoDesc.pRootSignature = reprojectRootSig.Get();
        psoDesc.CS = {csBlob->GetBufferPointer(), csBlob->GetBufferSize()};
        if (FAILED(device->CreateComputePipelineState(&psoDesc, IID_PPV_ARGS(&reprojectPso)))) {
            return false;
        }

        // 1b. depth_reproject.hlsl CSHudDiff RootSignature & Compute PSO:
        //   [0] RootCBV b0 (ReprojectParams - reads g_SrcResolution)
        //   [1] DescriptorTable SRV: t0 (g_SrcColor, offset 0) + t2 (g_PreHudColor, offset 1)
        //   [2] DescriptorTable UAV: u2 (g_HudOut, offset 0)
        D3D12_DESCRIPTOR_RANGE hudSrvRanges[2]{};
        hudSrvRanges[0].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        hudSrvRanges[0].NumDescriptors = 1;
        hudSrvRanges[0].BaseShaderRegister = 0;
        hudSrvRanges[0].OffsetInDescriptorsFromTableStart = 0;

        hudSrvRanges[1].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        hudSrvRanges[1].NumDescriptors = 1;
        hudSrvRanges[1].BaseShaderRegister = 2;
        hudSrvRanges[1].OffsetInDescriptorsFromTableStart = 1;

        D3D12_DESCRIPTOR_RANGE hudUavRange{};
        hudUavRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
        hudUavRange.NumDescriptors = 1;
        hudUavRange.BaseShaderRegister = 2;
        hudUavRange.OffsetInDescriptorsFromTableStart = 0;

        D3D12_ROOT_PARAMETER hudParams[3]{};
        hudParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
        hudParams[0].Descriptor.ShaderRegister = 0;

        hudParams[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        hudParams[1].DescriptorTable.NumDescriptorRanges = 2;
        hudParams[1].DescriptorTable.pDescriptorRanges = hudSrvRanges;

        hudParams[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        hudParams[2].DescriptorTable.NumDescriptorRanges = 1;
        hudParams[2].DescriptorTable.pDescriptorRanges = &hudUavRange;

        D3D12_ROOT_SIGNATURE_DESC hudRsDesc{};
        hudRsDesc.NumParameters = 3;
        hudRsDesc.pParameters = hudParams;

        ComPtr<ID3DBlob> hudSigBlob, hudErrBlob;
        if (FAILED(pD3DSerializeRootSignature(&hudRsDesc, D3D_ROOT_SIGNATURE_VERSION_1, &hudSigBlob, &hudErrBlob))) {
            return false;
        }
        if (FAILED(device->CreateRootSignature(0, hudSigBlob->GetBufferPointer(), hudSigBlob->GetBufferSize(),
                                               IID_PPV_ARGS(&hudDiffRootSig)))) {
            return false;
        }

        ComPtr<ID3DBlob> hudCsBlob, hudCsErr;
        HRESULT hudHr = pfnD3DCompileFromFile(csPath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
                                              "CSHudDiff", "cs_5_1", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                              &hudCsBlob, &hudCsErr);
        if (FAILED(hudHr)) {
            LogError("Compile depth_reproject.hlsl CSHudDiff failed: %s",
                     hudCsErr ? static_cast<const char*>(hudCsErr->GetBufferPointer()) : "file not found");
            return false;
        }

        D3D12_COMPUTE_PIPELINE_STATE_DESC hudPsoDesc{};
        hudPsoDesc.pRootSignature = hudDiffRootSig.Get();
        hudPsoDesc.CS = {hudCsBlob->GetBufferPointer(), hudCsBlob->GetBufferSize()};
        if (FAILED(device->CreateComputePipelineState(&hudPsoDesc, IID_PPV_ARGS(&hudDiffPso)))) {
            return false;
        }

        // 1c. depth_reproject.hlsl CSMirrorCrop RootSignature & Compute PSO (clean 16:9 desktop mirror):
        //   [0] RootCBV b0 (ReprojectParams - reads g_SrcResolution, g_FovScaleX as crop scale)
        //   [1] DescriptorTable SRV t0 (desktopMirrorEye0, slot 17)
        //   [2] DescriptorTable UAV u2 (hudQuadIntermediate, slot 16)
        //   Static Sampler s0 (LinearClamp)
        D3D12_DESCRIPTOR_RANGE mirSrvRange{};
        mirSrvRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        mirSrvRange.NumDescriptors = 1;
        mirSrvRange.BaseShaderRegister = 0;

        D3D12_DESCRIPTOR_RANGE mirUavRange{};
        mirUavRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
        mirUavRange.NumDescriptors = 1;
        mirUavRange.BaseShaderRegister = 2;

        D3D12_ROOT_PARAMETER mirParams[3]{};
        mirParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
        mirParams[0].Descriptor.ShaderRegister = 0;
        mirParams[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        mirParams[1].DescriptorTable.NumDescriptorRanges = 1;
        mirParams[1].DescriptorTable.pDescriptorRanges = &mirSrvRange;
        mirParams[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        mirParams[2].DescriptorTable.NumDescriptorRanges = 1;
        mirParams[2].DescriptorTable.pDescriptorRanges = &mirUavRange;

        D3D12_STATIC_SAMPLER_DESC mirSampler{};
        mirSampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
        mirSampler.AddressU = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
        mirSampler.AddressV = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
        mirSampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
        mirSampler.ShaderRegister = 0;
        mirSampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        mirSampler.MaxLOD = D3D12_FLOAT32_MAX;

        D3D12_ROOT_SIGNATURE_DESC mirRsDesc{};
        mirRsDesc.NumParameters = 3;
        mirRsDesc.pParameters = mirParams;
        mirRsDesc.NumStaticSamplers = 1;
        mirRsDesc.pStaticSamplers = &mirSampler;

        ComPtr<ID3DBlob> mirSigBlob, mirErrBlob;
        if (SUCCEEDED(pD3DSerializeRootSignature(&mirRsDesc, D3D_ROOT_SIGNATURE_VERSION_1, &mirSigBlob, &mirErrBlob)) &&
            SUCCEEDED(device->CreateRootSignature(0, mirSigBlob->GetBufferPointer(), mirSigBlob->GetBufferSize(),
                                                  IID_PPV_ARGS(&mirrorCropRootSig)))) {
            ComPtr<ID3DBlob> mirCsBlob, mirCsErr;
            if (SUCCEEDED(pfnD3DCompileFromFile(csPath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
                                                "CSMirrorCrop", "cs_5_1", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                                &mirCsBlob, &mirCsErr))) {
                D3D12_COMPUTE_PIPELINE_STATE_DESC mirPsoDesc{};
                mirPsoDesc.pRootSignature = mirrorCropRootSig.Get();
                mirPsoDesc.CS = {mirCsBlob->GetBufferPointer(), mirCsBlob->GetBufferSize()};
                if (FAILED(device->CreateComputePipelineState(&mirPsoDesc, IID_PPV_ARGS(&mirrorCropPso)))) {
                    LogError("CreateComputePipelineState(CSMirrorCrop) failed; falling back to raw mirror");
                }
            } else {
                LogError("Compile depth_reproject.hlsl CSMirrorCrop failed: %s",
                         mirCsErr ? static_cast<const char*>(mirCsErr->GetBufferPointer()) : "not found");
            }
        }
    }

    // 2. stereo_hands.hlsl RootSignature & Graphics PSO:
    //   [0] RootCBV b0 (HandPassParams)
    //   [1] DescriptorTable SRV t0 (g_ReprojectedEyeDepth)
    {
        D3D12_DESCRIPTOR_RANGE srvRange{};
        srvRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        srvRange.NumDescriptors = 1;
        srvRange.BaseShaderRegister = 0;

        D3D12_ROOT_PARAMETER params[2]{};
        params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
        params[0].Descriptor.ShaderRegister = 0;
        params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

        params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[1].DescriptorTable.NumDescriptorRanges = 1;
        params[1].DescriptorTable.pDescriptorRanges = &srvRange;
        params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

        D3D12_ROOT_SIGNATURE_DESC rsDesc{};
        rsDesc.NumParameters = 2;
        rsDesc.pParameters = params;
        rsDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;

        ComPtr<ID3DBlob> sigBlob, errBlob;
        if (FAILED(pD3DSerializeRootSignature(&rsDesc, D3D_ROOT_SIGNATURE_VERSION_1, &sigBlob, &errBlob))) {
            return false;
        }
        if (FAILED(device->CreateRootSignature(0, sigBlob->GetBufferPointer(), sigBlob->GetBufferSize(),
                                               IID_PPV_ARGS(&handsRootSig)))) {
            return false;
        }

        const auto handsPath = ResolveShaderPath(L"stereo_hands.hlsl");
        ComPtr<ID3DBlob> vsBlob, psBlob, err;
        if (FAILED(pfnD3DCompileFromFile(handsPath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
                                         "VSMain", "vs_5_1", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                         &vsBlob, &err))) {
            LogError("Compile stereo_hands.hlsl VS failed: %s",
                     err ? static_cast<const char*>(err->GetBufferPointer()) : "file not found");
            return false;
        }
        if (FAILED(pfnD3DCompileFromFile(handsPath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
                                         "PSMain", "ps_5_1", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                         &psBlob, &err))) {
            LogError("Compile stereo_hands.hlsl PS failed: %s",
                     err ? static_cast<const char*>(err->GetBufferPointer()) : "file not found");
            return false;
        }

        D3D12_INPUT_ELEMENT_DESC layout[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 24, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 40, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        };

        D3D12_GRAPHICS_PIPELINE_STATE_DESC gpso{};
        gpso.pRootSignature = handsRootSig.Get();
        gpso.VS = {vsBlob->GetBufferPointer(), vsBlob->GetBufferSize()};
        gpso.PS = {psBlob->GetBufferPointer(), psBlob->GetBufferSize()};
        gpso.InputLayout = {layout, _countof(layout)};
        gpso.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        gpso.NumRenderTargets = 1;
        gpso.RTVFormats[0] = NonSrgbFormat(OpenXRBridge::Instance().GetEyeSwapchainFormat());
        gpso.DSVFormat = DXGI_FORMAT_D32_FLOAT;
        gpso.SampleDesc.Count = 1;
        gpso.SampleMask = UINT_MAX;

        gpso.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
        gpso.RasterizerState.CullMode = D3D12_CULL_MODE_BACK;
        gpso.RasterizerState.FrontCounterClockwise = TRUE;
        gpso.RasterizerState.DepthClipEnable = TRUE;

        gpso.BlendState.RenderTarget[0].BlendEnable = TRUE;
        gpso.BlendState.RenderTarget[0].SrcBlend = D3D12_BLEND_SRC_ALPHA;
        gpso.BlendState.RenderTarget[0].DestBlend = D3D12_BLEND_INV_SRC_ALPHA;
        gpso.BlendState.RenderTarget[0].BlendOp = D3D12_BLEND_OP_ADD;
        gpso.BlendState.RenderTarget[0].SrcBlendAlpha = D3D12_BLEND_ONE;
        gpso.BlendState.RenderTarget[0].DestBlendAlpha = D3D12_BLEND_INV_SRC_ALPHA;
        gpso.BlendState.RenderTarget[0].BlendOpAlpha = D3D12_BLEND_OP_ADD;
        gpso.BlendState.RenderTarget[0].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;

        // Hardware DSV handles hand/tool self-occlusion; PSMain tests reprojected scene depth
        gpso.DepthStencilState.DepthEnable = TRUE;
        gpso.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
        gpso.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_LESS_EQUAL;

        if (FAILED(device->CreateGraphicsPipelineState(&gpso, IID_PPV_ARGS(&handsPso)))) {
            return false;
        }
    }

    return true;
}

bool D3D12Hook::Impl::CreateProceduralMeshes() {
    std::vector<HandVertex> verts;
    std::vector<uint16_t> indices;

    // 1. Sleek thin unit-length laser pointer beam (-Z from 0 to -1m, shifted ~0.12m ahead at draw time)
    laserMesh.startIndex = static_cast<uint32_t>(indices.size());
    const float laserCol[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    AppendLaserBeamMesh(verts, indices, 0.0014f, laserCol);
    laserMesh.indexCount = static_cast<uint32_t>(indices.size()) - laserMesh.startIndex;

    // 2. Crisp anti-aliased glowing circular reticle dot for virtual lobby/menu screen hit point
    dotMesh.startIndex = static_cast<uint32_t>(indices.size());
    const float dotCol[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    AppendReticleQuadMesh(verts, indices, 0.022f, 0.003f, dotCol);
    dotMesh.indexCount = static_cast<uint32_t>(indices.size()) - dotMesh.startIndex;

    D3D12_HEAP_PROPERTIES uploadHeap{D3D12_HEAP_TYPE_UPLOAD};
    auto createUploadBuffer = [&](const void* data, UINT bytes, ComPtr<ID3D12Resource>& outRes) -> bool {
        D3D12_RESOURCE_DESC bd{};
        bd.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
        bd.Width = bytes;
        bd.Height = 1;
        bd.DepthOrArraySize = 1;
        bd.MipLevels = 1;
        bd.SampleDesc.Count = 1;
        bd.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
        if (FAILED(device->CreateCommittedResource(&uploadHeap, D3D12_HEAP_FLAG_NONE, &bd,
                                                   D3D12_RESOURCE_STATE_GENERIC_READ, nullptr,
                                                   IID_PPV_ARGS(&outRes)))) {
            return false;
        }
        void* mapped = nullptr;
        outRes->Map(0, nullptr, &mapped);
        std::memcpy(mapped, data, bytes);
        outRes->Unmap(0, nullptr);
        return true;
    };

    const UINT vbBytes = static_cast<UINT>(verts.size() * sizeof(HandVertex));
    const UINT ibBytes = static_cast<UINT>(indices.size() * sizeof(uint16_t));
    if (!createUploadBuffer(verts.data(), vbBytes, handVb) ||
        !createUploadBuffer(indices.data(), ibBytes, handIb)) {
        return false;
    }

    vbView = {handVb->GetGPUVirtualAddress(), vbBytes, sizeof(HandVertex)};
    ibView = {handIb->GetGPUVirtualAddress(), ibBytes, DXGI_FORMAT_R16_UINT};
    return true;
}

bool D3D12Hook::Impl::EnsureCaptureTargets(uint32_t w, uint32_t h, DXGI_FORMAT colorFmt, DXGI_FORMAT depthFmt) {
    const DXGI_FORMAT typedColorFmt = ColorFormatToTypedSrv(colorFmt);
    const DXGI_FORMAT typelessDepthFmt = DepthFormatToTypeless(depthFmt);
    const DXGI_FORMAT srvDepthFmt = DepthResourceToSrvFormat(depthFmt);
    if (capturedWorldColor && capturedWorldDepth && preHudWorldColor && hudQuadIntermediate &&
        eyeCapturedColor[0] && eyeCapturedColor[1] && desktopMirrorEye0) {
        const auto cDesc = capturedWorldColor->GetDesc();
        const auto dDesc = capturedWorldDepth->GetDesc();
        if (cDesc.Width == w && cDesc.Height == h && cDesc.Format == typedColorFmt &&
            dDesc.Format == typelessDepthFmt && capturedDepthSrvFormat == srvDepthFmt) {
            return true;
        }
    }

    if (capturedWorldColor || capturedWorldDepth || preHudWorldColor || hudQuadIntermediate ||
        eyeCapturedColor[0] || eyeCapturedColor[1] || desktopMirrorEye0) {
        WaitForGpu();
    }

    ComPtr<ID3D12Resource> newColor;
    ComPtr<ID3D12Resource> newDepth;
    ComPtr<ID3D12Resource> newPreHudColor;
    ComPtr<ID3D12Resource> newHudQuad;
    std::array<ComPtr<ID3D12Resource>, 2> newEyeColors;
    ComPtr<ID3D12Resource> newDesktopMirror;

    D3D12_HEAP_PROPERTIES defHeap{D3D12_HEAP_TYPE_DEFAULT};
    D3D12_RESOURCE_DESC td{};
    td.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    td.Width = w;
    td.Height = h;
    td.DepthOrArraySize = 1;
    td.MipLevels = 1;
    td.Format = typedColorFmt;
    td.SampleDesc.Count = 1;

    HRESULT hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &td,
                                                  D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                                  nullptr, IID_PPV_ARGS(&newColor));
    if (FAILED(hrRes)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(color)", hrRes);
        return false;
    }

    hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &td,
                                            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                            nullptr, IID_PPV_ARGS(&newPreHudColor));
    if (FAILED(hrRes)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(preHudColor)", hrRes);
        return false;
    }

    for (uint32_t e = 0; e < 2; ++e) {
        hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &td,
                                                D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                                nullptr, IID_PPV_ARGS(&newEyeColors[e]));
        if (FAILED(hrRes)) {
            LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(eyeColor)", hrRes);
            return false;
        }
    }

    hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &td,
                                            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                            nullptr, IID_PPV_ARGS(&newDesktopMirror));
    if (FAILED(hrRes)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(desktopMirror)", hrRes);
        return false;
    }

    D3D12_RESOURCE_DESC hudDesc = td;
    hudDesc.Format = typedColorFmt;
    hudDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
    hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &hudDesc,
                                            D3D12_RESOURCE_STATE_COMMON,
                                            nullptr, IID_PPV_ARGS(&newHudQuad));
    if (FAILED(hrRes) && hudDesc.Format != DXGI_FORMAT_R8G8B8A8_UNORM) {
        hudDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &hudDesc,
                                                D3D12_RESOURCE_STATE_COMMON,
                                                nullptr, IID_PPV_ARGS(&newHudQuad));
    }
    if (FAILED(hrRes)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(hudQuadIntermediate)", hrRes);
        return false;
    }

    td.Format = typelessDepthFmt;
    hrRes = device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &td,
                                            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                            nullptr, IID_PPV_ARGS(&newDepth));
    if (FAILED(hrRes)) {
        LogDeviceRemovedReason(device.Get(), "EnsureCaptureTargets(depth)", hrRes);
        return false;
    }

    {
        std::lock_guard<std::mutex> mapLock(mapMutex);
        capturedWorldColor = std::move(newColor);
        capturedWorldDepth = std::move(newDepth);
        preHudWorldColor = std::move(newPreHudColor);
        hudQuadIntermediate = std::move(newHudQuad);
        hudQuadState = D3D12_RESOURCE_STATE_COMMON;
        eyeCapturedColor[0] = std::move(newEyeColors[0]);
        eyeCapturedColor[1] = std::move(newEyeColors[1]);
        desktopMirrorEye0 = std::move(newDesktopMirror);
        eyeCapturedValid = {false, false};
        eyeCapturedFrameSeq = {0, 0};
        eyeCapturedPlayspaceQuat = {Quat{}, Quat{}};
        eyeCapturedFov = {120.0f, 120.0f};
        desktopMirrorValid = false;
        capturedColorFormat = typedColorFmt;
        capturedDepthTypelessFormat = typelessDepthFmt;
        capturedDepthSrvFormat = srvDepthFmt;
    }

    UpdateCaptureDescriptors();
    return true;
}

void D3D12Hook::Impl::UpdateCaptureDescriptors() {
    auto cpuHandle = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE h = srvUavHeap->GetCPUDescriptorHandleForHeapStart();
        h.ptr += static_cast<SIZE_T>(idx) * srvDescInc;
        return h;
    };

    if (capturedWorldColor) {
        D3D12_SHADER_RESOURCE_VIEW_DESC srv{};
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Format = capturedWorldColor->GetDesc().Format;
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(capturedWorldColor.Get(), &srv, cpuHandle(0));
        device->CreateShaderResourceView(capturedWorldColor.Get(), &srv, cpuHandle(14));
    }
    if (preHudWorldColor) {
        D3D12_SHADER_RESOURCE_VIEW_DESC srv{};
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Format = preHudWorldColor->GetDesc().Format;
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(preHudWorldColor.Get(), &srv, cpuHandle(12));
        device->CreateShaderResourceView(preHudWorldColor.Get(), &srv, cpuHandle(15));
    }
    if (hudQuadIntermediate) {
        D3D12_UNORDERED_ACCESS_VIEW_DESC uav{};
        uav.Format = hudQuadIntermediate->GetDesc().Format;
        uav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
        device->CreateUnorderedAccessView(hudQuadIntermediate.Get(), nullptr, &uav, cpuHandle(16));
    }
    if (capturedWorldDepth) {
        D3D12_SHADER_RESOURCE_VIEW_DESC srv{};
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Format = capturedDepthSrvFormat;
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(capturedWorldDepth.Get(), &srv, cpuHandle(1));
        device->CreateShaderResourceView(capturedWorldDepth.Get(), &srv, cpuHandle(9));
        device->CreateShaderResourceView(capturedWorldDepth.Get(), &srv, cpuHandle(11));
        device->CreateShaderResourceView(capturedWorldDepth.Get(), &srv, cpuHandle(13));
    }
    for (uint32_t e = 0; e < 2; ++e) {
        if (eyeCapturedColor[e]) {
            D3D12_SHADER_RESOURCE_VIEW_DESC srv{};
            srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
            srv.Format = eyeCapturedColor[e]->GetDesc().Format;
            srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
            srv.Texture2D.MipLevels = 1;
            device->CreateShaderResourceView(eyeCapturedColor[e].Get(), &srv, cpuHandle(8 + e * 2));
        }
    }
    if (desktopMirrorEye0) {
        D3D12_SHADER_RESOURCE_VIEW_DESC srv{};
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Format = desktopMirrorEye0->GetDesc().Format;
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(desktopMirrorEye0.Get(), &srv, cpuHandle(17));
    }
}

bool D3D12Hook::Impl::EnsureEyeTargets(uint32_t w, uint32_t h, DXGI_FORMAT colorFmt) {
    D3D12_HEAP_PROPERTIES defHeap{D3D12_HEAP_TYPE_DEFAULT};
    auto cpuSrv = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE hdl = srvUavHeap->GetCPUDescriptorHandleForHeapStart();
        hdl.ptr += static_cast<SIZE_T>(idx) * srvDescInc;
        return hdl;
    };
    if (swapChain && !swapChainHwnd) {
        swapChain->GetHwnd(&swapChainHwnd);
    }

    auto cpuRtv = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE hdl = rtvHeap->GetCPUDescriptorHandleForHeapStart();
        hdl.ptr += static_cast<SIZE_T>(idx) * rtvDescInc;
        return hdl;
    };
    auto cpuDsv = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE hdl = dsvHeap->GetCPUDescriptorHandleForHeapStart();
        hdl.ptr += static_cast<SIZE_T>(idx) * dsvDescInc;
        return hdl;
    };

    for (uint32_t eye = 0; eye < 2; ++eye) {
        auto& et = eyeTargets[eye];
        et.color.Reset();
        et.reprojDepth.Reset();
        et.selfDsv.Reset();

        D3D12_RESOURCE_DESC cDesc{};
        cDesc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        cDesc.Width = w;
        cDesc.Height = h;
        cDesc.DepthOrArraySize = 1;
        cDesc.MipLevels = 1;
        cDesc.Format = colorFmt;
        cDesc.SampleDesc.Count = 1;
        cDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS | D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET;
        if (FAILED(device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &cDesc,
                                                   D3D12_RESOURCE_STATE_COMMON, nullptr,
                                                   IID_PPV_ARGS(&et.color)))) {
            return false;
        }
        et.colorState = D3D12_RESOURCE_STATE_COMMON;

        D3D12_RESOURCE_DESC dDesc = cDesc;
        dDesc.Format = DXGI_FORMAT_R32_FLOAT;
        dDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
        if (FAILED(device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &dDesc,
                                                   D3D12_RESOURCE_STATE_COMMON, nullptr,
                                                   IID_PPV_ARGS(&et.reprojDepth)))) {
            return false;
        }
        et.reprojDepthState = D3D12_RESOURCE_STATE_COMMON;

        D3D12_RESOURCE_DESC sDesc = cDesc;
        sDesc.Format = DXGI_FORMAT_D32_FLOAT;
        sDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL;
        D3D12_CLEAR_VALUE dsvClear{};
        dsvClear.Format = DXGI_FORMAT_D32_FLOAT;
        dsvClear.DepthStencil.Depth = 1.0f;
        if (FAILED(device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &sDesc,
                                                   D3D12_RESOURCE_STATE_DEPTH_WRITE, &dsvClear,
                                                   IID_PPV_ARGS(&et.selfDsv)))) {
            return false;
        }

        const uint32_t baseSlot = 2 + eye * 3;
        D3D12_UNORDERED_ACCESS_VIEW_DESC uavColor{};
        uavColor.Format = colorFmt;
        uavColor.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
        device->CreateUnorderedAccessView(et.color.Get(), nullptr, &uavColor, cpuSrv(baseSlot + 0));

        D3D12_UNORDERED_ACCESS_VIEW_DESC uavDepth{};
        uavDepth.Format = DXGI_FORMAT_R32_FLOAT;
        uavDepth.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
        device->CreateUnorderedAccessView(et.reprojDepth.Get(), nullptr, &uavDepth, cpuSrv(baseSlot + 1));

        D3D12_SHADER_RESOURCE_VIEW_DESC srvDepth{};
        srvDepth.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srvDepth.Format = DXGI_FORMAT_R32_FLOAT;
        srvDepth.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srvDepth.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(et.reprojDepth.Get(), &srvDepth, cpuSrv(baseSlot + 2));

        if (g_origCreateRTV) {
            g_origCreateRTV(device.Get(), et.color.Get(), nullptr, cpuRtv(eye));
        } else {
            device->CreateRenderTargetView(et.color.Get(), nullptr, cpuRtv(eye));
        }
        if (g_origCreateDSV) {
            g_origCreateDSV(device.Get(), et.selfDsv.Get(), nullptr, cpuDsv(eye));
        } else {
            device->CreateDepthStencilView(et.selfDsv.Get(), nullptr, cpuDsv(eye));
        }
    }
    eyeWidth = w;
    eyeHeight = h;
    eyeTargetFormat = colorFmt;
    return true;
}

bool D3D12Hook::Impl::RecreateCommandList() {
    if (!device || !cmdAllocators[frameIdx]) return false;
    WaitForGpu();
    cmdList.Reset();
    for (uint32_t i = 0; i < kNumFramesInFlight; ++i) {
        if (cmdAllocators[i]) {
            cmdAllocators[i]->Reset();
        }
        fenceValues[i] = 0;
    }
    HRESULT hr = device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT,
                                           cmdAllocators[frameIdx].Get(), nullptr,
                                           IID_PPV_ARGS(&cmdList));
    if (FAILED(hr)) {
        LogDeviceRemovedReason(device.Get(), "RecreateCommandList CreateCommandList", hr);
        return false;
    }
    hr = cmdList->Close();
    if (FAILED(hr)) {
        LogDeviceRemovedReason(device.Get(), "RecreateCommandList Close", hr);
        cmdList.Reset();
        return false;
    }
    ++cmdListRecoveryCount;
    LogInfo("[tid=%lu] D3D12 command list recovered cleanly (#%u)", GetCurrentThreadId(), cmdListRecoveryCount);
    return true;
}

void D3D12Hook::Impl::WaitForGpu() {
    if (!commandQueue || !fence || !fenceEvent) return;
    const uint64_t val = ++nextFenceValue;
    fenceValues[frameIdx] = val;
    const HRESULT sigHr = commandQueue->Signal(fence.Get(), val);
    if (FAILED(sigHr)) {
        LogDeviceRemovedReason(device.Get(), "WaitForGpu Signal", sigHr);
        return;
    }
    const uint64_t completed = fence->GetCompletedValue();
    if (completed == UINT64_MAX) {
        LogDeviceRemovedReason(device.Get(), "WaitForGpu GetCompletedValue", E_FAIL);
        return;
    }
    if (completed < val) {
        const HRESULT evHr = fence->SetEventOnCompletion(val, fenceEvent);
        if (FAILED(evHr)) {
            LogDeviceRemovedReason(device.Get(), "WaitForGpu SetEventOnCompletion", evHr);
            return;
        }
        const DWORD waitRes = WaitForSingleObject(fenceEvent, 2000);
        if (waitRes != WAIT_OBJECT_0) {
            LogError("[tid=%lu] WaitForGpu timeout/failed (waitRes=%lu, completed=%llu, target=%llu)",
                     GetCurrentThreadId(), waitRes,
                     static_cast<unsigned long long>(fence->GetCompletedValue()),
                     static_cast<unsigned long long>(val));
            LogDeviceRemovedReason(device.Get(), "WaitForGpu timeout", S_OK);
        }
    }
}

void D3D12Hook::Impl::ReleaseGameplayInputs(bool releaseLmb, bool releaseRmb, bool releaseInteract) {
    if (releaseLmb && gameLmbDown) {
        INPUT inp{};
        inp.type = INPUT_MOUSE;
        inp.mi.dwFlags = MOUSEEVENTF_LEFTUP;
        SendInput(1, &inp, sizeof(INPUT));
        gameLmbDown = false;
    }
    if (releaseRmb && gameRmbDown) {
        INPUT inp{};
        inp.type = INPUT_MOUSE;
        inp.mi.dwFlags = MOUSEEVENTF_RIGHTUP;
        SendInput(1, &inp, sizeof(INPUT));
        gameRmbDown = false;
    }
    if (releaseInteract && gameInteractKeyDown) {
        INPUT inp{};
        inp.type = INPUT_KEYBOARD;
        inp.ki.wVk = 'E';
        inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
        inp.ki.dwFlags = KEYEVENTF_KEYUP;
        SendInput(1, &inp, sizeof(INPUT));
        gameInteractKeyDown = false;
    }
}

void D3D12Hook::Impl::ReleaseAllInjectedInputs() {
    if (menuLeftMouseDown) {
        INPUT inp{};
        inp.type = INPUT_MOUSE;
        inp.mi.dwFlags = MOUSEEVENTF_LEFTUP;
        SendInput(1, &inp, sizeof(INPUT));
        menuLeftMouseDown = false;
    }
    if (menuRightMouseDown) {
        INPUT inp{};
        inp.type = INPUT_MOUSE;
        inp.mi.dwFlags = MOUSEEVENTF_RIGHTUP;
        SendInput(1, &inp, sizeof(INPUT));
        menuRightMouseDown = false;
    }
    if (wsExitKeyDown) {
        INPUT inp{};
        inp.type = INPUT_KEYBOARD;
        inp.ki.wVk = 'E';
        inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
        inp.ki.dwFlags = KEYEVENTF_KEYUP;
        SendInput(1, &inp, sizeof(INPUT));
        wsExitKeyDown = false;
    }
    ReleaseGameplayInputs(true, true, true);
}

void D3D12Hook::Impl::RenderVrFrame() {
    const DWORD tid = GetCurrentThreadId();
    const uint32_t traceFrame = vrTraceCount++;
    const bool firstFive = (traceFrame < 5);

    // Ensure Teardown's statically linked Lua 5.1 base_open hook is installed once
    LuaBridge::Instance().TryHookInternalLua51Once();

    auto& xr = OpenXRBridge::Instance();

    // Auto-reconnect OpenXR if an active VR session was lost, or manually via Ctrl+Shift+V in flat-screen mode.
    // Never block the D3D12 Present thread repeatedly when no headset/runtime is running!
    if (xr.NeedsReconnect()) {
        LogInfo("[tid=%lu] OpenXR session ended/lost; resetting OpenXRBridge", tid);
        ReleaseAllInjectedInputs();
        WaitForGpu();
        xr.Shutdown();
        vrSessionActiveFast.store(false, std::memory_order_relaxed);
        depthCaptureWanted.store(false, std::memory_order_relaxed);
        hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
        lastXrRetryTickMs = GetTickCount64();
        xrReconnectFailCount = 0;
        openXrAutoRetrySuppressed = false;
    }
    if (!xr.IsInitialized()) {
        // Check background startup OpenXR probe result (zero Present-thread blocking!)
        bool probeTriggeredConnect = false;
        if (!xrProbeHandled) {
            const int probeRes = xrProbeState.load(std::memory_order_acquire);
            if (probeRes == 0) {
                vrSessionActiveFast.store(false, std::memory_order_relaxed);
                depthCaptureWanted.store(false, std::memory_order_relaxed);
                hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
                return;
            }
            xrProbeHandled = true;
            if (xrProbeThread.joinable()) {
                xrProbeThread.join();
            }
            if (probeRes > 0) {
                probeTriggeredConnect = true;
                LogInfo("[tid=%lu] Background OpenXR probe detected active VR runtime/HMD; connecting...", tid);
            } else {
                openXrAutoRetrySuppressed = true;
                LogInfo("[tid=%lu] Background OpenXR probe: no VR headset/runtime active; running in flat-screen pass-through "
                        "(press Ctrl+Shift+V to connect VR)", tid);
            }
        }

        const bool ctrlDown  = (GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0;
        const bool shiftDown = (GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0;
        const bool vDown     = (GetAsyncKeyState('V') & 0x8000) != 0;
        const bool manualCombo = ctrlDown && shiftDown && vDown;
        const bool manualPressed = manualCombo && !prevManualReconnectKey;
        prevManualReconnectKey = manualCombo;

        const ULONGLONG nowMs = GetTickCount64();
        const bool autoDue = (!openXrAutoRetrySuppressed) && xrProbeHandled && (nowMs - lastXrRetryTickMs >= 5000ull);
        if (autoDue && !probeTriggeredConnect && !manualPressed) {
            // Probe on a background thread so Present() never stalls if the runtime/HMD is still off
            if (xrProbeThread.joinable()) {
                xrProbeThread.join();
            }
            xrProbeHandled = false;
            xrProbeState.store(0, std::memory_order_release);
            lastXrRetryTickMs = nowMs;
            xrProbeThread = std::thread([this]() {
                const bool ready = OpenXRBridge::ProbeRuntimeAvailable();
                xrProbeState.store(ready ? 1 : -1, std::memory_order_release);
            });
        }
        if (probeTriggeredConnect || manualPressed) {
            if (manualPressed) {
                LogInfo("[tid=%lu] Manual VR reconnect requested (Ctrl+Shift+V)", tid);
            }
            const bool okInit = xr.Initialize(device.Get(), commandQueue.Get());
            // Always stamp retry timer AFTER xr.Initialize() returns so a slow timeout never loops every frame
            lastXrRetryTickMs = GetTickCount64();
            if (okInit) {
                openXrAutoRetrySuppressed = false;
                xrReconnectFailCount = 0;
                dynamicResScale = 1.0f;
                lastLoggedDynScale = 1.0f;
                hasLastVrFrameQpc = false;
                dynScaleLowLoadSinceMs = 0;
                loggedEyeFov = false;
                loggedCtrlValid = false;
                loggedVrActive = false;
                loggedUpscalerWarning = false;
                loggedStereoTelemetry = false;
                telemetryFrames = 0;
                telemetryEye0Count = 0;
                telemetryEye1Count = 0;
                telemetryRepeatEyeCount = 0;
                telemetryPrevEye = -1;
                telemetryStartMs = 0;
                lastTraceValid = false;
                pollFailLogCount = 0;
                menuAnchorValid = false;
                prevMenuRecenterClick = false;
                menuRecenterFiredForHold = false;
                prevMenuLaserHitValid = false;
                menuLaserInTargetRect = true;
                menuExitGameplayFrames = 0;
                wsActivePrev = false;
                wsPrevHandle = 0;
                wsWinPosValid = false;
                wsHasPrevSample = false;
                wsInFlightX = 0.0f;
                wsInFlightY = 0.0f;
                const OpenXRConfig newCfg = xr.GetConfig();
                const DXGI_FORMAT newEyeFmt = NonSrgbFormat(xr.GetEyeSwapchainFormat());
                if (newCfg.eyeWidth != eyeWidth || newCfg.eyeHeight != eyeHeight || newEyeFmt != eyeTargetFormat) {
                    WaitForGpu();
                    if (newEyeFmt != eyeTargetFormat) {
                        CreatePipelines();
                    }
                    EnsureEyeTargets(newCfg.eyeWidth, newCfg.eyeHeight, newEyeFmt);
                }
                LogInfo("[tid=%lu] OpenXR connected (%ux%u per eye)", tid, eyeWidth, eyeHeight);
            } else if (!manualPressed) {
                ++xrReconnectFailCount;
                if (xrReconnectFailCount >= 2u) {
                    openXrAutoRetrySuppressed = true;
                    LogInfo("[tid=%lu] OpenXR unavailable; staying in flat-screen pass-through (press Ctrl+Shift+V to retry)", tid);
                }
            }
        }
    }

    auto resetFrameFlags = [&]() {
        std::lock_guard<std::mutex> mapLock(mapMutex);
        sawFullResDepthThisFrame = false;
        depthCapturedThisFrame = false;
        preHudColorCapturedThisFrame = false;
        backbufRtvBindCountThisFrame = 0;
        backbufCopiedToThisFrame = false;
    };

    if (!xr.IsInitialized()) {
        vrSessionActiveFast.store(false, std::memory_order_relaxed);
        depthCaptureWanted.store(false, std::memory_order_relaxed);
        hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
        return;
    }

    const bool pollOk = xr.PollEvents();
    // Allow Ctrl+Shift+V to wake from HMD standby if a runtime doesn't re-emit FOCUSED on wake
    if (xr.IsStandby()) {
        const bool ctrlDown  = (GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0;
        const bool shiftDown = (GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0;
        const bool vDown     = (GetAsyncKeyState('V') & 0x8000) != 0;
        const bool manualCombo = ctrlDown && shiftDown && vDown;
        const bool manualPressed = manualCombo && !prevManualReconnectKey;
        prevManualReconnectKey = manualCombo;
        if (manualPressed) {
            xr.WakeFromStandby();
        }
    }
    const bool hmdStandby = xr.IsStandby();
    const bool sessionRunning = xr.IsSessionRunning() && !hmdStandby;
    const bool sessionFocused = xr.IsSessionFocused() && !hmdStandby;
    vrSessionActiveFast.store(pollOk && sessionRunning, std::memory_order_relaxed);
    if (!pollOk || !sessionRunning || !sessionFocused) {
        depthCaptureWanted.store(false, std::memory_order_relaxed);
        hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
    }

    const bool pollStateChanged = !lastTraceValid ||
                                  (pollOk != lastPollOk) ||
                                  (sessionRunning != lastSessionRunning) ||
                                  (sessionFocused != lastSessionFocused);
    const bool logPollFailure = (!pollOk && pollFailLogCount < 3);
    if (firstFive || pollStateChanged || logPollFailure) {
        if (!pollOk) {
            ++pollFailLogCount;
        }
        LogInfo("[tid=%lu] RenderVrFrame #%u PollEvents (ok=%d, running=%d, focused=%d, standby=%d)",
                tid, traceFrame, pollOk ? 1 : 0, sessionRunning ? 1 : 0, sessionFocused ? 1 : 0, hmdStandby ? 1 : 0);
    }

    if (!pollOk || hmdStandby) {
        ReleaseAllInjectedInputs();
        hasLastVrFrameQpc = false;
        if (hmdStandby) {
            const float publishAspect = static_cast<float>(backbufferWidth) / std::max(1.0f, static_cast<float>(backbufferHeight));
            LuaBridge::Instance().PublishNativeState(
                false,
                false,
                xr.GetConfig(),
                Pose6DoF{},
                std::array<EyeRenderInfo, 2>{},
                std::array<ControllerState, 2>{},
                nextRenderEye,
                publishAspect);
        }
        lastTraceValid = true;
        lastPollOk = pollOk;
        lastSessionRunning = sessionRunning;
        lastSessionFocused = sessionFocused;
        resetFrameFlags();
        return;
    }

    // Begin next OpenXR frame & publish poses + next eye index to LuaBridge
    xrFrameBegun = xr.BeginFrame(currentXrFrame);
    const OpenXRConfig xrCfg = xr.GetConfig();
    const DXGI_FORMAT desiredEyeFmt = NonSrgbFormat(xr.GetEyeSwapchainFormat());
    if (xrCfg.eyeWidth > 0 && xrCfg.eyeHeight > 0 &&
        (xrCfg.eyeWidth != eyeWidth || xrCfg.eyeHeight != eyeHeight || desiredEyeFmt != eyeTargetFormat)) {
        WaitForGpu();
        if (desiredEyeFmt != eyeTargetFormat) {
            CreatePipelines();
        }
        EnsureEyeTargets(xrCfg.eyeWidth, xrCfg.eyeHeight, desiredEyeFmt);
    }
    const float publishAspect = static_cast<float>(backbufferWidth) / std::max(1.0f, static_cast<float>(backbufferHeight));
    const VRGameToNativeState gameState = LuaBridge::Instance().ReadGameState();
    // Gameplay 2D HUD Quad layer disabled: keep in-game VR clean without separate 2D HUD quad clutter.
    hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
    const float stereoStrength = std::isfinite(gameState.stereoStrength)
        ? std::clamp(gameState.stereoStrength, 0.0f, 1.5f)
        : 1.0f;
    const bool monoBypass = gameState.vrActive && (stereoStrength <= 0.01f);
    const int32_t rEye = (gameState.vrActive && !monoBypass &&
                          (gameState.renderedEye == 0 || gameState.renderedEye == 1))
        ? gameState.renderedEye
        : -1;
    nextRenderEye = (rEye >= 0) ? static_cast<uint32_t>(1 - rEye) : (nextRenderEye ^ 1u);
    LuaBridge::Instance().PublishNativeState(
        sessionRunning,
        sessionFocused,
        xrCfg,
        currentXrFrame.centerEyePose,
        currentXrFrame.eyes,
        currentXrFrame.controllers,
        nextRenderEye,
        publishAspect);

    if (firstFive || !lastTraceValid ||
        currentXrFrame.shouldRender != lastShouldRender ||
        currentXrFrame.viewsLocated != lastViewsLocated ||
        sessionRunning != lastSessionRunning) {
        LogInfo("[tid=%lu] RenderVrFrame #%u BeginFrame (begun=%d, shouldRender=%d, viewsLocated=%d)",
                tid, traceFrame,
                xrFrameBegun ? 1 : 0,
                currentXrFrame.shouldRender ? 1 : 0,
                currentXrFrame.viewsLocated ? 1 : 0);
    }

    if (!xrFrameBegun) {
        ReleaseAllInjectedInputs();
        hasLastVrFrameQpc = false;
        if (xr.IsStandby()) {
            LuaBridge::Instance().PublishNativeState(
                false,
                false,
                xrCfg,
                Pose6DoF{},
                std::array<EyeRenderInfo, 2>{},
                std::array<ControllerState, 2>{},
                nextRenderEye,
                publishAspect);
        }
        lastTraceValid = true;
        lastPollOk = pollOk;
        lastSessionRunning = sessionRunning && !xr.IsStandby();
        lastSessionFocused = sessionFocused && !xr.IsStandby();
        lastShouldRender = currentXrFrame.shouldRender;
        lastViewsLocated = currentXrFrame.viewsLocated;
        resetFrameFlags();
        return;
    }

    // SteamVR Dashboard / Settings overlay open (VISIBLE / SYNCHRONIZED, not FOCUSED):
    // Skip heavy D3D12 backbuffer/depth copies & 2-eye stereo shaders and submit 0 layers so
    // SteamVR's compositor and Settings UI stay silky smooth without GPU queue contention.
    if (!sessionFocused) {
        xr.EndFrame(currentXrFrame, false, false);
        xrFrameBegun = false;
        ReleaseAllInjectedInputs();
        depthCaptureWanted.store(false, std::memory_order_relaxed);
        hudQuadCaptureWanted.store(false, std::memory_order_relaxed);
        hasLastVrFrameQpc = false;
        // If xrWaitFrame returned immediately without pacing an empty layer, yield briefly
        // so Teardown's background desktop pass doesn't spin 100% GPU and starve SteamVR Settings.
        if (xr.GetLastWaitFrameMs() < 4.0f) {
            Sleep(12);
        }
        lastTraceValid = true;
        lastPollOk = pollOk;
        lastSessionRunning = sessionRunning;
        lastSessionFocused = sessionFocused;
        lastShouldRender = currentXrFrame.shouldRender;
        lastViewsLocated = currentXrFrame.viewsLocated;
        resetFrameFlags();
        return;
    }

    bool capturedDepthThisFrame = false;
    bool needRefreshBackbufPtrs = false;
    bool needRebuildCapture = false;
    uint32_t rebuildW = 0, rebuildH = 0;
    DXGI_FORMAT rebuildDepthFmt = DXGI_FORMAT_UNKNOWN;
    ComPtr<ID3D12Resource> depthCandidate;
    DXGI_FORMAT depthCandidateFmt = DXGI_FORMAT_D32_FLOAT;
    D3D12_RESOURCE_STATES depthCandidateState = D3D12_RESOURCE_STATE_DEPTH_WRITE;
    bool depthCandidateStateKnown = false;

    {
        std::lock_guard<std::mutex> mapLock(mapMutex);
        capturedDepthThisFrame = depthCapturedThisFrame;
        needRefreshBackbufPtrs = swapchainBackbufPtrs.empty();
        needRebuildCapture = captureTargetsDirty;
        rebuildW = desiredCaptureW;
        rebuildH = desiredCaptureH;
        rebuildDepthFmt = desiredCaptureDepthFmt;
        captureTargetsDirty = false;

        depthCandidate = candidateDepthRes;
        depthCandidateFmt = candidateDepthFormat;
        if (depthCandidate) {
            auto stIt = resourceStates.find(depthCandidate.Get());
            if (stIt != resourceStates.end()) {
                depthCandidateState = stIt->second;
                depthCandidateStateKnown = true;
            }
        }
    }
    if (needRefreshBackbufPtrs && swapChain) {
        RefreshSwapchainBackbufPtrs();
    }

    const DXGI_FORMAT targetDepthFmt = (needRebuildCapture && rebuildDepthFmt != DXGI_FORMAT_UNKNOWN)
        ? rebuildDepthFmt
        : (depthCandidate ? depthCandidateFmt : DXGI_FORMAT_D32_FLOAT);
    const uint32_t targetW = (rebuildW > 0 && needRebuildCapture) ? rebuildW : backbufferWidth;
    const uint32_t targetH = (rebuildH > 0 && needRebuildCapture) ? rebuildH : backbufferHeight;

    if (needRebuildCapture || !capturedWorldColor || !capturedWorldDepth ||
        !preHudWorldColor || !hudQuadIntermediate ||
        capturedWorldColor->GetDesc().Width != backbufferWidth ||
        capturedWorldColor->GetDesc().Height != backbufferHeight) {
        EnsureCaptureTargets(backbufferWidth, backbufferHeight, backbufferFormat, targetDepthFmt);
        (void)targetW;
        (void)targetH;
        // Recreating targets allocates fresh empty textures, so force fresh capture in this frame too.
        capturedDepthThisFrame = false;
    }

    // Always capture the final tonemapped swapchain backbuffer at Present (spec-guaranteed PRESENT state).
    ComPtr<ID3D12Resource> presentBackbuf;
    bool canCopyBackbuf = false;
    if (swapChain && capturedWorldColor) {
        const HRESULT bufHr = swapChain->GetBuffer(swapChain->GetCurrentBackBufferIndex(), IID_PPV_ARGS(&presentBackbuf));
        if (FAILED(bufHr)) {
            LogDeviceRemovedReason(device.Get(), "RenderVrFrame swapChain->GetBuffer", bufHr);
        } else if (CanCopyTexture2D(capturedWorldColor.Get(), presentBackbuf.Get(), false)) {
            canCopyBackbuf = true;
        }
    }
    bool capturedThisFrame = canCopyBackbuf;

    if (!currentXrFrame.shouldRender || !currentXrFrame.viewsLocated ||
        !capturedWorldColor || !capturedWorldDepth || !canCopyBackbuf) {
        if (firstFive || !lastTraceValid ||
            currentXrFrame.shouldRender != lastShouldRender ||
            currentXrFrame.viewsLocated != lastViewsLocated ||
            capturedThisFrame != lastWorldCaptured) {
            LogInfo("[tid=%lu] RenderVrFrame #%u EndFrame(empty) (shouldRender=%d, viewsLocated=%d, hasColor=%d, hasDepth=%d, backbuf=%d)",
                    tid, traceFrame,
                    currentXrFrame.shouldRender ? 1 : 0,
                    currentXrFrame.viewsLocated ? 1 : 0,
                    capturedWorldColor ? 1 : 0,
                    capturedWorldDepth ? 1 : 0,
                    canCopyBackbuf ? 1 : 0);
        }
        xr.EndFrame(currentXrFrame, false, false);
        xrFrameBegun = false;
        ReleaseAllInjectedInputs();
        lastTraceValid = true;
        lastPollOk = pollOk;
        lastSessionRunning = sessionRunning;
        lastSessionFocused = sessionFocused;
        lastShouldRender = currentXrFrame.shouldRender;
        lastViewsLocated = currentXrFrame.viewsLocated;
        lastWorldCaptured = capturedThisFrame;
        lastFallbackCaptured = canCopyBackbuf;
        resetFrameFlags();
        return;
    }

    // Late Latching: refresh HMD/eye & controller poses right before GPU reprojection + hands,
    // and re-publish the freshest poses so Lua's next render frame starts with lowest latency.
    xr.RefreshLatePoses(currentXrFrame);
    LuaBridge::Instance().PublishNativeState(
        sessionRunning,
        sessionFocused,
        xrCfg,
        currentXrFrame.centerEyePose,
        currentXrFrame.eyes,
        currentXrFrame.controllers,
        nextRenderEye,
        publishAspect);

    // Wait for current ring-buffer frame slot
    const uint64_t completedVal = fence->GetCompletedValue();
    if (completedVal == UINT64_MAX) {
        LogDeviceRemovedReason(device.Get(), "RenderVrFrame GetCompletedValue", E_FAIL);
        xr.EndFrame(currentXrFrame, false, false);
        xrFrameBegun = false;
        resetFrameFlags();
        return;
    }
    if (completedVal < fenceValues[frameIdx]) {
        const HRESULT evHr = fence->SetEventOnCompletion(fenceValues[frameIdx], fenceEvent);
        if (FAILED(evHr)) {
            LogDeviceRemovedReason(device.Get(), "RenderVrFrame SetEventOnCompletion", evHr);
        } else {
            const DWORD waitRes = WaitForSingleObject(fenceEvent, 2000);
            if (waitRes != WAIT_OBJECT_0) {
                LogError("[tid=%lu] RenderVrFrame fence wait timeout/failed (waitRes=%lu, completed=%llu, target=%llu)",
                         tid, waitRes,
                         static_cast<unsigned long long>(fence->GetCompletedValue()),
                         static_cast<unsigned long long>(fenceValues[frameIdx]));
                LogDeviceRemovedReason(device.Get(), "RenderVrFrame fence timeout", S_OK);
            }
        }
    }

    HRESULT resetHr = cmdAllocators[frameIdx]->Reset();
    if (FAILED(resetHr)) {
        LogDeviceRemovedReason(device.Get(), "CommandAllocator::Reset", resetHr);
        RecreateCommandList();
        xr.EndFrame(currentXrFrame, false, false);
        xrFrameBegun = false;
        resetFrameFlags();
        return;
    }
    if (!cmdList) {
        if (!RecreateCommandList()) {
            xr.EndFrame(currentXrFrame, false, false);
            xrFrameBegun = false;
            resetFrameFlags();
            return;
        }
    }
    resetHr = cmdList->Reset(cmdAllocators[frameIdx].Get(), nullptr);
    if (FAILED(resetHr)) {
        LogDeviceRemovedReason(device.Get(), "GraphicsCommandList::Reset", resetHr);
        if (!RecreateCommandList() || FAILED(cmdList->Reset(cmdAllocators[frameIdx].Get(), nullptr))) {
            xr.EndFrame(currentXrFrame, false, false);
            xrFrameBegun = false;
            resetFrameFlags();
            return;
        }
    }

    const bool isUiMode = (!gameState.vrActive || gameState.uiOverlayVisible);

    // World anchor maps playspace-relative OpenXR poses into rendering coordinates.
    // In UI mode, render directly in real OpenXR playspace (Identity anchor) so hands, laser, and the
    // world-locked menu screen are 100% stable in physical 3D space.
    Quat worldAnchorRot{0.0f, 0.0f, 0.0f, 1.0f};
    Vec3 worldAnchorPos{0.0f, 0.0f, 0.0f};
    if (!isUiMode) {
        if (gameState.vrActive && gameState.hmdPoseAtLuaTick.valid) {
            const Pose6DoF& headWorld = gameState.hmdWorldPose.valid
                ? gameState.hmdWorldPose
                : gameState.cameraWorldPose;
            worldAnchorRot = MulQuat(headWorld.quat, ConjQuat(gameState.hmdPoseAtLuaTick.quat));
            const Vec3 rotatedLuaCenter = RotateVecByQuat(worldAnchorRot, gameState.hmdPoseAtLuaTick.pos);
            worldAnchorPos = {
                headWorld.pos.x - rotatedLuaCenter.x,
                headWorld.pos.y - rotatedLuaCenter.y,
                headWorld.pos.z - rotatedLuaCenter.z
            };
        } else if (currentXrFrame.centerEyePose.valid) {
            worldAnchorRot = MulQuat(gameState.cameraWorldPose.quat, ConjQuat(currentXrFrame.centerEyePose.quat));
            const Vec3 rotatedCenterOffset = RotateVecByQuat(worldAnchorRot, currentXrFrame.centerEyePose.pos);
            worldAnchorPos = {
                gameState.cameraWorldPose.pos.x - rotatedCenterOffset.x,
                gameState.cameraWorldPose.pos.y - rotatedCenterOffset.y,
                gameState.cameraWorldPose.pos.z - rotatedCenterOffset.z
            };
        }
    }

    // Copy current swapchain backbuffer (guaranteed final tonemapped frame) -> capturedWorldColor
    // and directly -> eyeCapturedColor[rEye] when rendering Alternate-Eye Direct Stereo in VR gameplay.
    TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                       D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_SOURCE);
    TransitionResource(cmdList.Get(), capturedWorldColor.Get(),
                       D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
    cmdList->CopyResource(capturedWorldColor.Get(), presentBackbuf.Get());
    TransitionResource(cmdList.Get(), capturedWorldColor.Get(),
                       D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

    if (!isUiMode && rEye >= 0 && eyeCapturedColor[rEye] &&
        CanCopyTexture2D(eyeCapturedColor[rEye].Get(), presentBackbuf.Get(), false)) {
        TransitionResource(cmdList.Get(), eyeCapturedColor[rEye].Get(),
                           D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
        cmdList->CopyResource(eyeCapturedColor[rEye].Get(), presentBackbuf.Get());
        TransitionResource(cmdList.Get(), eyeCapturedColor[rEye].Get(),
                           D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

        eyeCapturedPose[rEye] = gameState.cameraWorldPose;
        // Extract exact OpenXR playspace eye orientation from the same-frame anchor so ATW deltaQ
        // operates purely in OpenXR playspace and is 100% immune to cross-frame world-anchor yaw jitter.
        eyeCapturedPlayspaceQuat[rEye] = (gameState.vrActive && gameState.hmdPoseAtLuaTick.valid && gameState.cameraWorldPose.valid)
            ? NormalizeQuat(MulQuat(ConjQuat(worldAnchorRot), gameState.cameraWorldPose.quat))
            : currentXrFrame.eyes[rEye].pose.quat;
        eyeCapturedFov[rEye] = std::isfinite(gameState.cameraFovDeg)
            ? std::clamp(gameState.cameraFovDeg, 60.0f, 150.0f)
            : 132.0f;
        eyeCapturedFrameSeq[rEye] = static_cast<uint64_t>(traceFrame) + 1ull;
        eyeCapturedValid[rEye] = true;
    } else if (isUiMode) {
        eyeCapturedValid = {false, false};
        eyeCapturedFrameSeq = {0, 0};
        eyeCapturedPlayspaceQuat = {Quat{}, Quat{}};
        eyeCapturedFov = {120.0f, 120.0f};
        desktopMirrorValid = false;
    }

    TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                       D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_PRESENT);

    // Skip redundant full-res depth copy during Direct-Eye / Mono gameplay (frees GPU bandwidth & raises FPS).
    const bool directEyeGameplay = !isUiMode && gameState.vrActive && (monoBypass || rEye >= 0);
    const bool needSceneDepthThisFrame = !directEyeGameplay;
    depthCaptureWanted.store(needSceneDepthThisFrame, std::memory_order_relaxed);

    // If depth wasn't already copied in Hook_OMSetRenderTargets, copy it safely here if needed
    if (needSceneDepthThisFrame && !capturedDepthThisFrame && depthCandidate && depthCandidateStateKnown &&
        CanCopyTexture2D(capturedWorldDepth.Get(), depthCandidate.Get(), true)) {
        TransitionResource(cmdList.Get(), depthCandidate.Get(),
                           depthCandidateState, D3D12_RESOURCE_STATE_COPY_SOURCE);
        TransitionResource(cmdList.Get(), capturedWorldDepth.Get(),
                           D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
        cmdList->CopyResource(capturedWorldDepth.Get(), depthCandidate.Get());
        TransitionResource(cmdList.Get(), capturedWorldDepth.Get(),
                           D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        TransitionResource(cmdList.Get(), depthCandidate.Get(),
                           D3D12_RESOURCE_STATE_COPY_SOURCE, depthCandidateState);
        capturedDepthThisFrame = true;
    }

    const bool needFallbackCapture = !capturedDepthThisFrame;

    ID3D12DescriptorHeap* heaps[] = {srvUavHeap.Get()};
    cmdList->SetDescriptorHeaps(1, heaps);

    auto gpuSrv = [&](uint32_t idx) {
        D3D12_GPU_DESCRIPTOR_HANDLE h = srvUavHeap->GetGPUDescriptorHandleForHeapStart();
        h.ptr += static_cast<SIZE_T>(idx) * srvDescInc;
        return h;
    };
    if (swapChain && !swapChainHwnd) {
        swapChain->GetHwnd(&swapChainHwnd);
    }

    auto cpuRtv = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE h = rtvHeap->GetCPUDescriptorHandleForHeapStart();
        h.ptr += static_cast<SIZE_T>(idx) * rtvDescInc;
        return h;
    };
    auto cpuDsv = [&](uint32_t idx) {
        D3D12_CPU_DESCRIPTOR_HANDLE h = dsvHeap->GetCPUDescriptorHandleForHeapStart();
        h.ptr += static_cast<SIZE_T>(idx) * dsvDescInc;
        return h;
    };

    const UINT64 frameCbOffset = static_cast<UINT64>(frameIdx) * static_cast<UINT64>(kCbSlotsPerFrame) * 256ull;
    const D3D12_GPU_VIRTUAL_ADDRESS cbBaseGpu = cbUploadBuffer->GetGPUVirtualAddress() + frameCbOffset;
    uint8_t* cbBaseCpu = cbMappedPtr + frameCbOffset;
    uint32_t nextCbSlot = 0;

    const float srcAspect = static_cast<float>(backbufferWidth) / std::max(1.0f, static_cast<float>(backbufferHeight));
    const float eye0TanX = std::max(0.1f, 0.5f * (std::tan(currentXrFrame.eyes[0].fov.angleRight) - std::tan(currentXrFrame.eyes[0].fov.angleLeft)));
    const float eye1TanX = std::max(0.1f, 0.5f * (std::tan(currentXrFrame.eyes[1].fov.angleRight) - std::tan(currentXrFrame.eyes[1].fov.angleLeft)));
    const float maxEyeTanX = std::max(eye0TanX, eye1TanX);

    float centerTanHalfFovX = 1.0f;
    float centerTanHalfFovY = 1.0f;
    if (gameState.vrActive) {
        // Teardown's SetCameraFov supports 10..170 deg; clamp cleanly to [60, 150] for exact 1:1 ATW
        const float safeCenterFovDeg = std::isfinite(gameState.cameraFovDeg)
            ? std::clamp(gameState.cameraFovDeg, 60.0f, 150.0f)
            : 132.0f;
        const float centerHFovRad = safeCenterFovDeg * kDegToRad;
        centerTanHalfFovX = std::tan(0.5f * centerHFovRad);
        centerTanHalfFovY = centerTanHalfFovX / std::max(0.5f, srcAspect);
        if (!loggedVrActive) {
            loggedVrActive = true;
            LogInfo("[tid=%lu] Lua _G.TeardownVR ACTIVE! renderedEye=%d cameraFovDeg=%.2f (H) centerTan=(%.3f,%.3f) camPos=(%.2f,%.2f,%.2f)",
                    tid, rEye, safeCenterFovDeg, centerTanHalfFovX, centerTanHalfFovY,
                    gameState.cameraWorldPose.pos.x, gameState.cameraWorldPose.pos.y, gameState.cameraWorldPose.pos.z);
        }
    } else {
        // Desktop / menu fallback (no Lua bridge active): fit ~105 deg horizontal FOV
        // clamped to headset FOV margin so the 16:9 screen maps cleanly without zoom-in or stretching.
        constexpr float kDesktopFallbackHFovDeg = 105.0f;
        centerTanHalfFovX = std::min(std::tan(0.5f * kDesktopFallbackHFovDeg * kDegToRad),
                                     std::max(0.5f, maxEyeTanX * 1.05f));
        centerTanHalfFovY = centerTanHalfFovX / std::max(0.5f, srcAspect);
    }

    // Adaptive Dynamic Resolution Scaling: smoothly lowers OpenXR eye extent during heavy explosion
    // frame-time spikes to protect headset refresh rate, then gradually recovers when headroom returns.
    {
        LARGE_INTEGER nowQpc{};
        QueryPerformanceCounter(&nowQpc);
        if (!isUiMode && gameState.vrActive && sessionRunning && sessionFocused && qpcFreq.QuadPart > 0) {
            if (hasLastVrFrameQpc) {
                const float rawDtMs = static_cast<float>(nowQpc.QuadPart - lastVrFrameQpc.QuadPart) *
                                      1000.0f / static_cast<float>(qpcFreq.QuadPart);
                if (rawDtMs >= 1.5f && rawDtMs <= 120.0f) {
                    smoothedFrameMs += (rawDtMs - smoothedFrameMs) * 0.14f;
                    const float targetMs = (currentXrFrame.predictedDisplayPeriodNs > 3000000ll &&
                                            currentXrFrame.predictedDisplayPeriodNs < 30000000ll)
                        ? (static_cast<float>(currentXrFrame.predictedDisplayPeriodNs) * 1e-6f)
                        : 11.11f;
                    const ULONGLONG nowMs = GetTickCount64();
                    if (smoothedFrameMs > targetMs * 1.10f) {
                        dynScaleLowLoadSinceMs = 0;
                        if (nowMs - lastDynScaleAdjustMs >= 200ull) {
                            lastDynScaleAdjustMs = nowMs;
                            const float step = (smoothedFrameMs > targetMs * 1.35f) ? 0.07f : 0.04f;
                            dynamicResScale = std::max(0.58f, dynamicResScale - step);
                        }
                    } else if (smoothedFrameMs < targetMs * 0.88f && dynamicResScale < 0.999f) {
                        if (dynScaleLowLoadSinceMs == 0) {
                            dynScaleLowLoadSinceMs = nowMs;
                        } else if (nowMs - dynScaleLowLoadSinceMs >= 1200ull &&
                                   nowMs - lastDynScaleAdjustMs >= 350ull) {
                            lastDynScaleAdjustMs = nowMs;
                            dynamicResScale = std::min(1.0f, dynamicResScale + 0.02f);
                        }
                    } else {
                        dynScaleLowLoadSinceMs = 0;
                    }
                    if (std::abs(dynamicResScale - lastLoggedDynScale) >= 0.08f) {
                        lastLoggedDynScale = dynamicResScale;
                        LogInfo("[tid=%lu] Dynamic Resolution scale -> %.0f%% (frame=%.1fms, budget=%.1fms)",
                                tid, dynamicResScale * 100.0f, smoothedFrameMs, targetMs);
                    }
                }
            }
            lastVrFrameQpc = nowQpc;
            hasLastVrFrameQpc = true;
        } else {
            dynamicResScale = 1.0f;
            lastLoggedDynScale = 1.0f;
            hasLastVrFrameQpc = false;
            dynScaleLowLoadSinceMs = 0;
        }
    }

    // Dynamic FPS resolution scale + high-clarity eye extent + comfort vignette.
    // Keep OpenXR swapchain near native (0.88..1.0x) so headset lens warp never blurs the bicubic+RCAS output.
    const float safeRenderScale = std::isfinite(gameState.renderScale)
        ? std::clamp(gameState.renderScale, 0.25f, 1.0f)
        : 1.0f;
    float optimalSourceScale = 1.0f;
    if (eyeWidth > 0u && backbufferWidth > 0u) {
        const float eyeCoverageRatio = std::clamp(maxEyeTanX / std::max(0.25f, centerTanHalfFovX), 0.45f, 1.0f);
        const float srcEyeCoveredW = static_cast<float>(backbufferWidth) * eyeCoverageRatio;
        const float desiredMaxEyeW = srcEyeCoveredW * (isUiMode ? 1.95f : 1.78f);
        const float minFloor = isUiMode ? 0.92f : 0.88f;
        optimalSourceScale = std::clamp(desiredMaxEyeW / static_cast<float>(eyeWidth), minFloor, 1.0f);
    }
    const float effectiveRenderScale = std::clamp(safeRenderScale * optimalSourceScale * dynamicResScale, 0.48f, 1.0f);
    auto computeScaledDim = [](uint32_t fullDim, float scale) -> uint32_t {
        if (fullDim <= 512u || scale >= 0.999f) {
            return fullDim;
        }
        const float raw = std::round(static_cast<float>(fullDim) * scale);
        const uint32_t clamped = std::clamp(static_cast<uint32_t>(std::max(0.0f, raw)), 512u, fullDim);
        uint32_t aligned = ((clamped + 4u) / 8u) * 8u;
        if (aligned > fullDim) {
            aligned = (fullDim >= 8u) ? (fullDim & ~7u) : fullDim;
        }
        return std::clamp(aligned, 512u, fullDim);
    };
    const uint32_t scaledW = computeScaledDim(eyeWidth, effectiveRenderScale);
    const uint32_t scaledH = computeScaledDim(eyeHeight, effectiveRenderScale);
    xr.SetEyeRenderExtent(scaledW, scaledH);

    const float comfortVignette = (!isUiMode && std::isfinite(gameState.comfortVignette))
        ? std::clamp(gameState.comfortVignette, 0.0f, 1.0f)
        : 0.0f;

    // Warn once in log if DLSS/FSR temporal upscaling DLL is loaded during VR gameplay,
    // and capture a compact 120-frame stereo cadence/FPS/IPD telemetry line for diagnostics.
    if (!isUiMode && gameState.vrActive) {
        if (!loggedUpscalerWarning) {
            loggedUpscalerWarning = true;
            const bool hasDlss = (GetModuleHandleA("nvngx_dlss.dll") != nullptr);
            const bool hasFsr = (GetModuleHandleA("amd_fidelityfx_dx12.dll") != nullptr) ||
                                (GetModuleHandleA("ffx_fsr2_api_dx12_x64.dll") != nullptr);
            if (hasDlss || hasFsr) {
                LogError("[tid=%lu] WARNING: Temporal upscaler DLL detected (%s%s%s)! "
                         "Disable Upscaling (set to Default/Off) in Teardown Graphics Settings to eliminate close-range VR flicker.",
                         tid,
                         hasDlss ? "DLSS" : "",
                         (hasDlss && hasFsr) ? "+" : "",
                         hasFsr ? "FSR" : "");
            }
        }
        if (!loggedStereoTelemetry) {
            if (telemetryFrames == 0u) {
                telemetryStartMs = GetTickCount64();
            }
            ++telemetryFrames;
            if (rEye == 0) {
                ++telemetryEye0Count;
            } else if (rEye == 1) {
                ++telemetryEye1Count;
            }
            if (rEye >= 0 && rEye == telemetryPrevEye) {
                ++telemetryRepeatEyeCount;
            }
            telemetryPrevEye = rEye;
            if (telemetryFrames >= 120u) {
                loggedStereoTelemetry = true;
                const ULONGLONG elapsedMs = std::max<ULONGLONG>(1ull, GetTickCount64() - telemetryStartMs);
                const float avgMs = static_cast<float>(elapsedMs) / static_cast<float>(telemetryFrames);
                const float fps = 1000.0f / std::max(0.1f, avgMs);
                float ipdSep = xrCfg.ipdMeters * stereoStrength;
                const char* stereoModeStr = monoBypass ? "mono" : ((rEye >= 0) ? "alt-eye" : "depth");
                if (rEye >= 0 && eyeCapturedValid[0] && eyeCapturedValid[1]) {
                    const float dx = eyeCapturedPose[1].pos.x - eyeCapturedPose[0].pos.x;
                    const float dy = eyeCapturedPose[1].pos.y - eyeCapturedPose[0].pos.y;
                    const float dz = eyeCapturedPose[1].pos.z - eyeCapturedPose[0].pos.z;
                    ipdSep = std::sqrt(dx * dx + dy * dy + dz * dz);
                }
                LogInfo("[tid=%lu] VR Stereo Telemetry (120f): mode=%s avg=%.2fms (%.1f FPS) eyes=(%u/%u, repeats=%u) ipdSep=%.4fm extent=%ux%u (src=%ux%u, scale=%.2f) stereo=%.2f",
                        tid, stereoModeStr, avgMs, fps, telemetryEye0Count, telemetryEye1Count, telemetryRepeatEyeCount,
                        ipdSep, scaledW, scaledH, backbufferWidth, backbufferHeight, effectiveRenderScale, stereoStrength);
            }
        }
    }

    if (!loggedEyeFov) {
        loggedEyeFov = true;
        constexpr float kRadToDeg = 57.29577951308232f;
        for (uint32_t e = 0; e < 2; ++e) {
            const auto& f = currentXrFrame.eyes[e].fov;
            LogInfo("[tid=%lu] OpenXR Eye %u FOV (deg): L=%.2f R=%.2f (H=%.2f) D=%.2f U=%.2f (V=%.2f)",
                    tid, e,
                    f.angleLeft * kRadToDeg, f.angleRight * kRadToDeg,
                    (f.angleRight - f.angleLeft) * kRadToDeg,
                    f.angleDown * kRadToDeg, f.angleUp * kRadToDeg,
                    (f.angleUp - f.angleDown) * kRadToDeg);
        }
        LogInfo("[tid=%lu] Reproject FOV fit: vrActive=%d src=%ux%u (aspect=%.3f) centerTan=(%.3f,%.3f) maxEyeTanX=%.3f ctrlValid=(%d,%d)",
                tid, gameState.vrActive ? 1 : 0, backbufferWidth, backbufferHeight, srcAspect,
                centerTanHalfFovX, centerTanHalfFovY, maxEyeTanX,
                currentXrFrame.controllers[0].pose.valid ? 1 : 0,
                currentXrFrame.controllers[1].pose.valid ? 1 : 0);
    }

    // World-locked virtual screen for Lobby / Menu / Pause:
    // Lock the screen to a fixed upright 3D point in playspace when entering UI mode so turning your head
    // does not drag the menu with your face. Click either thumbstick to recenter the panel in front of you.
    constexpr float kMenuDepthM = 2.0f;
    const float menuPanelHalfW = 1.15f;
    const float menuPanelHalfH = menuPanelHalfW / std::max(0.5f, srcAspect);

    constexpr ULONGLONG kMenuRecenterHoldMs = 80ull;
    constexpr ULONGLONG kMenuRecenterCooldownMs = 500ull;
    constexpr uint32_t kMenuExitResetFrames = 8u;

    if (isUiMode) {
        menuExitGameplayFrames = 0u;
        const ULONGLONG nowMs = GetTickCount64();
        const bool recenterClick =
            sessionFocused &&
            (currentXrFrame.controllers[0].thumbstickClick ||
             currentXrFrame.controllers[1].thumbstickClick);
        bool recenterTriggered = false;
        if (recenterClick) {
            if (!prevMenuRecenterClick) {
                menuRecenterPressStartMs = nowMs;
                menuRecenterFiredForHold = false;
            } else if (!menuRecenterFiredForHold &&
                       (nowMs - menuRecenterPressStartMs) >= kMenuRecenterHoldMs &&
                       (nowMs - lastMenuRecenterMs) >= kMenuRecenterCooldownMs) {
                recenterTriggered = true;
                menuRecenterFiredForHold = true;
            }
        } else {
            menuRecenterFiredForHold = false;
        }
        prevMenuRecenterClick = recenterClick;

        if ((!menuAnchorValid || recenterTriggered) && currentXrFrame.centerEyePose.valid) {
            const char* anchorReason = !menuAnchorValid ? "init" : "recenter";
            menuAnchorPos = currentXrFrame.centerEyePose.pos;
            const Vec3 hmdFwd = RotateVecByQuat(currentXrFrame.centerEyePose.quat, {0.0f, 0.0f, -1.0f});
            const float flatLen = std::sqrt(hmdFwd.x * hmdFwd.x + hmdFwd.z * hmdFwd.z);
            float yawRad = 0.0f;
            if (flatLen > 1e-4f) {
                yawRad = std::atan2(-hmdFwd.x, -hmdFwd.z);
            }
            menuAnchorRot = NormalizeQuat({0.0f, std::sin(0.5f * yawRad), 0.0f, std::cos(0.5f * yawRad)});
            menuAnchorValid = true;
            lastMenuRecenterMs = nowMs;
            if (recenterTriggered) {
                xr.QueueHapticPulse(2, 0.28f, 0.035f, 180.0f);
            }
            LogInfo("[tid=%lu] Menu screen anchored (%s) at pos=(%.2f,%.2f,%.2f) yaw=%.1f deg",
                    tid, anchorReason, menuAnchorPos.x, menuAnchorPos.y, menuAnchorPos.z, yawRad * 57.2957795f);
        }
    } else {
        if (menuExitGameplayFrames < kMenuExitResetFrames) {
            ++menuExitGameplayFrames;
        }
        if (menuExitGameplayFrames >= kMenuExitResetFrames) {
            menuAnchorValid = false;
        }
        prevMenuRecenterClick = false;
        menuRecenterFiredForHold = false;
    }

    auto playspaceToWorldPose = [&](const Pose6DoF& psPose) -> Pose6DoF {
        const Vec3 rp = RotateVecByQuat(worldAnchorRot, psPose.pos);
        return Pose6DoF{
            {worldAnchorPos.x + rp.x, worldAnchorPos.y + rp.y, worldAnchorPos.z + rp.z},
            MulQuat(worldAnchorRot, psPose.quat),
            psPose.valid
        };
    };

    // Menu / lobby world-locked virtual screen pointer -> Windows cursor & mouse clicks when UI is active
    bool bothEyesAcquired = true;
    std::array<ID3D12Resource*, 2> xrEyeTextures{nullptr, nullptr};
    std::array<uint32_t, 2> xrEyeIndices{0, 0};

    menuLaserHitValid = false;
    menuLaserInTargetRect = true;
    menuLaserHitDist = 5.0f;
    menuLaserHitPose = Pose6DoF{};
    auto releaseMouseBtn = [](bool& isDown, DWORD upFlag) {
        if (!isDown) return;
        INPUT inp{};
        inp.type = INPUT_MOUSE;
        inp.mi.dwFlags = upFlag;
        SendInput(1, &inp, sizeof(INPUT));
        isDown = false;
    };

    const bool isWorldScreen = isUiMode && gameState.worldScreenActive;
    auto resetWorldScreenSync = [&]() {
        wsActivePrev = false;
        wsPrevHandle = 0;
        wsWinPosValid = false;
        wsHasPrevSample = false;
        wsLastSampleSeq = 0;
        wsPrevCurX = 0.0f;
        wsPrevCurY = 0.0f;
        wsLastSentDx = 0.0f;
        wsLastSentDy = 0.0f;
        wsInFlightX = 0.0f;
        wsInFlightY = 0.0f;
        wsGainX = 1.0f;
        wsGainY = 1.0f;
        wsSkipGainNextSample = false;
        wsSyncLogCount = 0;
        wsLastSyncLogMs = 0;
        wsStallFramesX = 0;
        wsStallFramesY = 0;
        wsWaitExitTrigRelease = true;
        wsWaitExitBtnRelease = true;
        if (wsExitKeyDown) {
            INPUT inp{};
            inp.type = INPUT_KEYBOARD;
            inp.ki.wVk = 'E';
            inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
            inp.ki.dwFlags = KEYEVENTF_KEYUP;
            SendInput(1, &inp, sizeof(INPUT));
            wsExitKeyDown = false;
        }
    };
    if (!isWorldScreen || (wsActivePrev && gameState.worldScreenHandle != wsPrevHandle)) {
        if (wsActivePrev) {
            resetWorldScreenSync();
        }
    }

    if (isUiMode && menuAnchorValid && sessionFocused) {
        const Pose6DoF rightAim = currentXrFrame.controllers[1].pose;
        if (rightAim.valid) {
            const Quat invAnchor = ConjQuat(menuAnchorRot);
            const Vec3 diffPos{
                rightAim.pos.x - menuAnchorPos.x,
                rightAim.pos.y - menuAnchorPos.y,
                rightAim.pos.z - menuAnchorPos.z
            };
            const Vec3 relPos = RotateVecByQuat(invAnchor, diffPos);
            const Vec3 aimDir = RotateVecByQuat(rightAim.quat, {0.0f, 0.0f, -1.0f});
            const Vec3 relDir = RotateVecByQuat(invAnchor, aimDir);

            if (relDir.z < -0.05f) {
                const float t = (-kMenuDepthM - relPos.z) / relDir.z;
                if (t > 0.05f && t < 12.0f) {
                    const float hitX = relPos.x + t * relDir.x;
                    const float hitY = relPos.y + t * relDir.y;
                    const float u = 0.5f + hitX / (2.0f * menuPanelHalfW);
                    const float v = 0.5f - hitY / (2.0f * menuPanelHalfH);

                    if (u >= 0.0f && u <= 1.0f && v >= 0.0f && v <= 1.0f) {
                        menuLaserHitValid = true;
                        menuLaserHitDist = t;
                        const Vec3 worldHitOffset = RotateVecByQuat(menuAnchorRot, {hitX, hitY, -kMenuDepthM});
                        menuLaserHitPose = Pose6DoF{
                            {menuAnchorPos.x + worldHitOffset.x,
                             menuAnchorPos.y + worldHitOffset.y,
                             menuAnchorPos.z + worldHitOffset.z},
                            menuAnchorRot,
                            true
                        };

                        if (!swapChainHwnd && swapChain) {
                            swapChain->GetHwnd(&swapChainHwnd);
                        }
                        const HWND fgWnd = GetForegroundWindow();
                        const bool fgMatch = (swapChainHwnd != nullptr) &&
                            (fgWnd == swapChainHwnd ||
                             GetAncestor(swapChainHwnd, GA_ROOT) == fgWnd ||
                             GetAncestor(fgWnd, GA_ROOT) == swapChainHwnd);
                        if (fgMatch && !IsIconic(swapChainHwnd)) {
                            RECT rc{};
                            if (GetClientRect(swapChainHwnd, &rc) && (rc.right > rc.left) && (rc.bottom > rc.top)) {
                                auto sendAbsCursor = [&](LONG targetX, LONG targetY) {
                                    const int vx = GetSystemMetrics(SM_XVIRTUALSCREEN);
                                    const int vy = GetSystemMetrics(SM_YVIRTUALSCREEN);
                                    const int vw = std::max(1, GetSystemMetrics(SM_CXVIRTUALSCREEN) - 1);
                                    const int vh = std::max(1, GetSystemMetrics(SM_CYVIRTUALSCREEN) - 1);
                                    const LONG absX = static_cast<LONG>(
                                        std::clamp(((targetX - vx) * 65535LL + (vw / 2)) / vw, 0LL, 65535LL));
                                    const LONG absY = static_cast<LONG>(
                                        std::clamp(((targetY - vy) * 65535LL + (vh / 2)) / vh, 0LL, 65535LL));

                                    INPUT moveInp{};
                                    moveInp.type = INPUT_MOUSE;
                                    moveInp.mi.dx = absX;
                                    moveInp.mi.dy = absY;
                                    moveInp.mi.dwFlags = MOUSEEVENTF_MOVE | MOUSEEVENTF_ABSOLUTE | MOUSEEVENTF_VIRTUALDESK;
                                    SendInput(1, &moveInp, sizeof(INPUT));
                                    SetCursorPos(targetX, targetY);
                                    lastMenuCursorX = targetX;
                                    lastMenuCursorY = targetY;
                                };

                                const auto& rCtrl = currentXrFrame.controllers[1];
                                const bool lDown = (rCtrl.trigger > 0.60f) || rCtrl.primaryBtn;
                                const bool rDown = isWorldScreen
                                    ? (rCtrl.grip > 0.65f)
                                    : ((rCtrl.grip > 0.65f) || rCtrl.secondaryBtn);
                                bool allowClicks = true;
                                POINT logPt{};

                                if (isWorldScreen) {
                                    POINT topLeft{rc.left, rc.top};
                                    POINT botRight{rc.right, rc.bottom};
                                    ClientToScreen(swapChainHwnd, &topLeft);
                                    ClientToScreen(swapChainHwnd, &botRight);
                                    const LONG clientW = std::max<LONG>(1, botRight.x - topLeft.x);
                                    const LONG clientH = std::max<LONG>(1, botRight.y - topLeft.y);
                                    const LONG marginX = std::min<LONG>(24, clientW / 8);
                                    const LONG marginY = std::min<LONG>(24, clientH / 8);
                                    const LONG safeL = topLeft.x + marginX;
                                    const LONG safeR = botRight.x - marginX;
                                    const LONG safeT = topLeft.y + marginY;
                                    const LONG safeB = botRight.y - marginY;
                                    const LONG centerX = topLeft.x + clientW / 2;
                                    const LONG centerY = topLeft.y + clientH / 2;

                                    const WorldScreenCursorSnapshot wsSnap = LuaBridge::Instance().ReadWorldScreenCursor();
                                    const ULONGLONG nowMs = GetTickCount64();
                                    const bool wsCursorFresh =
                                        wsSnap.valid &&
                                        (wsSnap.width > 1.0f) && (wsSnap.height > 1.0f) &&
                                        (gameState.worldScreenHandle <= 0 || wsSnap.screenHandle == gameState.worldScreenHandle) &&
                                        (nowMs >= wsSnap.timestampMs) && ((nowMs - wsSnap.timestampMs) <= 300ull);

                                    float u0 = gameState.worldScreenRectValid ? gameState.worldScreenRect[0] : 0.14f;
                                    float v0 = gameState.worldScreenRectValid ? gameState.worldScreenRect[1] : 0.14f;
                                    float u1 = gameState.worldScreenRectValid ? gameState.worldScreenRect[2] : 0.86f;
                                    float v1 = gameState.worldScreenRectValid ? gameState.worldScreenRect[3] : 0.86f;

                                    // Refine projected voxel-shape rect with exact <screen> aspect ratio if a stand/housing is attached
                                    if (wsCursorFresh) {
                                        const float scrAspect = wsSnap.width / std::max(1.0f, wsSnap.height);
                                        const float expectedUvAspect = scrAspect / std::max(0.5f, srcAspect);
                                        const float uvW = std::max(0.05f, u1 - u0);
                                        const float uvH = std::max(0.05f, v1 - v0);
                                        const float expectedH = uvW / std::max(0.25f, expectedUvAspect);
                                        const float expectedW = uvH * std::max(0.25f, expectedUvAspect);
                                        if (uvH > expectedH * 1.08f) {
                                            if ((v1 - 0.5f) > (0.5f - v0) + 0.02f) {
                                                v1 = std::min(1.0f, v0 + expectedH);
                                            } else {
                                                const float cv = 0.5f * (v0 + v1);
                                                v0 = std::max(0.0f, cv - 0.5f * expectedH);
                                                v1 = std::min(1.0f, cv + 0.5f * expectedH);
                                            }
                                        } else if (uvW > expectedW * 1.08f) {
                                            const float cu = 0.5f * (u0 + u1);
                                            u0 = std::max(0.0f, cu - 0.5f * expectedW);
                                            u1 = std::min(1.0f, cu + 0.5f * expectedW);
                                        }
                                    }

                                    const float rectW = std::max(0.08f, u1 - u0);
                                    const float rectH = std::max(0.08f, v1 - v0);
                                    menuLaserInTargetRect =
                                        (u >= u0 - 0.02f && u <= u1 + 0.02f &&
                                         v >= v0 - 0.02f && v <= v1 + 0.02f);
                                    allowClicks = menuLaserInTargetRect;

                                    const float targetU = std::clamp((u - u0) / rectW, 0.0f, 1.0f);
                                    const float targetV = std::clamp((v - v0) / rectH, 0.0f, 1.0f);

                                    if (!wsActivePrev) {
                                        wsActivePrev = true;
                                        wsPrevHandle = gameState.worldScreenHandle;
                                        LogInfo("[tid=%lu] WorldScreen enter: handle=%d rect=(%.3f,%.3f)-(%.3f,%.3f) validRect=%d liveCursor=%d res=%.0fx%.0f",
                                                tid, gameState.worldScreenHandle, u0, v0, u1, v1,
                                                gameState.worldScreenRectValid ? 1 : 0,
                                                wsCursorFresh ? 1 : 0, wsSnap.width, wsSnap.height);
                                    }

                                    if (wsCursorFresh) {
                                        // Adopt current OS cursor position without warping via SendInput (which would yank Teardown's PC cursor).
                                        // Exiting UI mode parks the hidden OS cursor at window center, giving full runway in all 4 directions.
                                        if (!wsWinPosValid) {
                                            POINT osPt{};
                                            if (GetCursorPos(&osPt)) {
                                                wsWinX = std::clamp(osPt.x, safeL, safeR);
                                                wsWinY = std::clamp(osPt.y, safeT, safeB);
                                            } else {
                                                wsWinX = centerX;
                                                wsWinY = centerY;
                                            }
                                            wsWinPosValid = true;
                                        }

                                        const float scrW = wsSnap.width;
                                        const float scrH = wsSnap.height;
                                        const float curX = wsSnap.mouseX;
                                        const float curY = wsSnap.mouseY;
                                        const float targetX = targetU * scrW;
                                        const float targetY = targetV * scrH;

                                        bool newSampleArrived = false;
                                        if (wsSnap.seq != wsLastSampleSeq) {
                                            newSampleArrived = true;
                                            if (wsHasPrevSample) {
                                                const float obsDx = curX - wsPrevCurX;
                                                const float obsDy = curY - wsPrevCurY;
                                                if (!wsSkipGainNextSample) {
                                                    const bool awayX = (wsPrevCurX > 16.0f && wsPrevCurX < scrW - 16.0f &&
                                                                        curX > 16.0f && curX < scrW - 16.0f);
                                                    const bool awayY = (wsPrevCurY > 16.0f && wsPrevCurY < scrH - 16.0f &&
                                                                        curY > 16.0f && curY < scrH - 16.0f);
                                                    if (awayX && std::fabs(wsLastSentDx) >= 4.0f && std::fabs(obsDx) >= 2.0f &&
                                                        (obsDx * wsLastSentDx > 0.0f)) {
                                                        const float measGainX = std::clamp(obsDx / wsLastSentDx, 0.25f, 6.0f);
                                                        wsGainX = wsGainX * 0.70f + measGainX * 0.30f;
                                                    }
                                                    if (awayY && std::fabs(wsLastSentDy) >= 4.0f && std::fabs(obsDy) >= 2.0f &&
                                                        (obsDy * wsLastSentDy > 0.0f)) {
                                                        const float measGainY = std::clamp(obsDy / wsLastSentDy, 0.25f, 6.0f);
                                                        wsGainY = wsGainY * 0.70f + measGainY * 0.30f;
                                                    }
                                                }
                                                wsSkipGainNextSample = false;

                                                auto updateInFlight = [](float& inFlight, float obs) {
                                                    const float prev = inFlight;
                                                    inFlight -= obs;
                                                    if (prev * inFlight <= 0.0f) {
                                                        inFlight = 0.0f;
                                                    } else {
                                                        inFlight *= 0.35f;
                                                        if (std::fabs(inFlight) < 1.0f) {
                                                            inFlight = 0.0f;
                                                        }
                                                    }
                                                };
                                                updateInFlight(wsInFlightX, obsDx);
                                                updateInFlight(wsInFlightY, obsDy);
                                                if ((curX <= 1.0f && wsInFlightX < 0.0f) || (curX >= scrW - 1.0f && wsInFlightX > 0.0f)) {
                                                    wsInFlightX = 0.0f;
                                                }
                                                if ((curY <= 1.0f && wsInFlightY < 0.0f) || (curY >= scrH - 1.0f && wsInFlightY > 0.0f)) {
                                                    wsInFlightY = 0.0f;
                                                }
                                                if (std::fabs(obsDx) >= 1.0f) wsStallFramesX = 0;
                                                if (std::fabs(obsDy) >= 1.0f) wsStallFramesY = 0;
                                            }
                                            wsPrevCurX = curX;
                                            wsPrevCurY = curY;
                                            wsHasPrevSample = true;
                                            wsLastSampleSeq = wsSnap.seq;
                                            wsLastSentDx = 0.0f;
                                            wsLastSentDy = 0.0f;
                                        }

                                        {
                                            const float predX = std::clamp(curX + wsInFlightX, 0.0f, scrW);
                                            const float predY = std::clamp(curY + wsInFlightY, 0.0f, scrH);
                                            const float errX = targetX - predX;
                                            const float errY = targetY - predY;

                                            constexpr float kDeadbandPx = 1.25f;
                                            constexpr float kStepAlpha = 0.85f;
                                            constexpr float kMaxMouseStep = 960.0f;

                                            int32_t sendDx = 0;
                                            int32_t sendDy = 0;
                                            if (std::fabs(errX) > kDeadbandPx &&
                                                !((curX <= 0.5f && errX < 0.0f) || (curX >= scrW - 0.5f && errX > 0.0f))) {
                                                const float rawDx = (errX * kStepAlpha) / std::max(0.25f, wsGainX);
                                                sendDx = static_cast<int32_t>(std::lround(std::clamp(rawDx, -kMaxMouseStep, kMaxMouseStep)));
                                                if (sendDx == 0) sendDx = (errX > 0.0f) ? 1 : -1;
                                            }
                                            if (std::fabs(errY) > kDeadbandPx &&
                                                !((curY <= 0.5f && errY < 0.0f) || (curY >= scrH - 0.5f && errY > 0.0f))) {
                                                const float rawDy = (errY * kStepAlpha) / std::max(0.25f, wsGainY);
                                                sendDy = static_cast<int32_t>(std::lround(std::clamp(rawDy, -kMaxMouseStep, kMaxMouseStep)));
                                                if (sendDy == 0) sendDy = (errY > 0.0f) ? 1 : -1;
                                            }

                                            if (sendDx != 0 || sendDy != 0) {
                                                const LONG clampedCandX = std::clamp<LONG>(wsWinX + sendDx, safeL, safeR);
                                                const LONG clampedCandY = std::clamp<LONG>(wsWinY + sendDy, safeT, safeB);
                                                const bool pinnedX = (sendDx != 0) && (clampedCandX == wsWinX);
                                                const bool pinnedY = (sendDy != 0) && (clampedCandY == wsWinY);

                                                if (!pinnedX && !pinnedY) {
                                                    const int32_t actualDx = static_cast<int32_t>(clampedCandX - wsWinX);
                                                    const int32_t actualDy = static_cast<int32_t>(clampedCandY - wsWinY);
                                                    sendAbsCursor(clampedCandX, clampedCandY);
                                                    wsWinX = clampedCandX;
                                                    wsWinY = clampedCandY;
                                                    wsLastSentDx += static_cast<float>(actualDx);
                                                    wsLastSentDy += static_cast<float>(actualDy);
                                                    wsInFlightX += static_cast<float>(actualDx) * wsGainX;
                                                    wsInFlightY += static_cast<float>(actualDy) * wsGainY;
                                                } else {
                                                    // Pinned at window border while pushing outward: recenter that axis once to regain full runway
                                                    const LONG recX = pinnedX ? centerX : clampedCandX;
                                                    const LONG recY = pinnedY ? centerY : clampedCandY;
                                                    sendAbsCursor(recX, recY);
                                                    wsWinX = recX;
                                                    wsWinY = recY;
                                                    wsSkipGainNextSample = true;
                                                    wsInFlightX = 0.0f;
                                                    wsInFlightY = 0.0f;
                                                }

                                                if (wsSyncLogCount < 8 && newSampleArrived &&
                                                    (wsSyncLogCount < 2 || (nowMs - wsLastSyncLogMs) >= 220ull)) {
                                                    ++wsSyncLogCount;
                                                    wsLastSyncLogMs = nowMs;
                                                    LogInfo("[tid=%lu] WorldScreen sync #%u: rect=(%.3f,%.3f)-(%.3f,%.3f) valid=%d uv=(%.3f,%.3f) target=(%.1f,%.1f) cur=(%.1f,%.1f) step=(%d,%d) win=(%ld,%ld) gain=(%.2f,%.2f)",
                                                            tid, wsSyncLogCount, u0, v0, u1, v1,
                                                            gameState.worldScreenRectValid ? 1 : 0,
                                                            u, v, targetX, targetY, curX, curY,
                                                            sendDx, sendDy, wsWinX, wsWinY, wsGainX, wsGainY);
                                                }
                                            }
                                        }
                                        logPt = {wsWinX, wsWinY};
                                    } else {
                                        // Graceful open-loop fallback if UiGetScreen hook isn't active: clamp to TV rect so
                                        // moving outside the monitor borders never feeds drift deltas into Teardown's cursor.
                                        const LONG fallbackX = topLeft.x + static_cast<LONG>(
                                            (u0 + targetU * rectW) * static_cast<float>(clientW));
                                        const LONG fallbackY = topLeft.y + static_cast<LONG>(
                                            (v0 + targetV * rectH) * static_cast<float>(clientH));
                                        const bool cursorMoved =
                                            (std::abs(fallbackX - lastMenuCursorX) >= 1) ||
                                            (std::abs(fallbackY - lastMenuCursorY) >= 1);
                                        if (cursorMoved) {
                                            sendAbsCursor(fallbackX, fallbackY);
                                        }
                                        logPt = {fallbackX, fallbackY};
                                    }
                                } else {
                                    // Standard 2D fullscreen UI (Main Menu, Pause Menu, Map, Mod UI): 1:1 absolute mapping
                                    POINT pt{
                                        static_cast<LONG>(u * static_cast<float>(rc.right - rc.left)),
                                        static_cast<LONG>(v * static_cast<float>(rc.bottom - rc.top))
                                    };
                                    ClientToScreen(swapChainHwnd, &pt);

                                    const bool cursorMoved = (std::abs(pt.x - lastMenuCursorX) >= 1) ||
                                                             (std::abs(pt.y - lastMenuCursorY) >= 1);
                                    if (cursorMoved || (lDown && !menuLeftMouseDown)) {
                                        sendAbsCursor(pt.x, pt.y);
                                    }
                                    logPt = pt;
                                }

                                const bool effLDown = lDown && (allowClicks || menuLeftMouseDown);
                                const bool effRDown = rDown && (allowClicks || menuRightMouseDown);

                                if (effLDown && !menuLeftMouseDown && menuClickLogCount < 8) {
                                    ++menuClickLogCount;
                                    LogInfo("[tid=%lu] MenuLaser click #%u: vr=%d ui=%d ws=%d u=%.3f v=%.3f pt=(%ld,%ld)",
                                            tid, menuClickLogCount, gameState.vrActive ? 1 : 0,
                                            gameState.uiOverlayVisible ? 1 : 0, isWorldScreen ? 1 : 0,
                                            u, v, logPt.x, logPt.y);
                                }

                                if (effLDown != menuLeftMouseDown) {
                                    INPUT inp{};
                                    inp.type = INPUT_MOUSE;
                                    inp.mi.dwFlags = effLDown ? MOUSEEVENTF_LEFTDOWN : MOUSEEVENTF_LEFTUP;
                                    SendInput(1, &inp, sizeof(INPUT));
                                    menuLeftMouseDown = effLDown;
                                    if (effLDown) {
                                        xr.QueueHapticPulse(1, 0.22f, 0.020f, 220.0f);
                                    }
                                }
                                if (effRDown != menuRightMouseDown) {
                                    INPUT inp{};
                                    inp.type = INPUT_MOUSE;
                                    inp.mi.dwFlags = effRDown ? MOUSEEVENTF_RIGHTDOWN : MOUSEEVENTF_RIGHTUP;
                                    SendInput(1, &inp, sizeof(INPUT));
                                    menuRightMouseDown = effRDown;
                                    if (effRDown) {
                                        xr.QueueHapticPulse(1, 0.18f, 0.018f, 190.0f);
                                    }
                                }
                                if (allowClicks && std::fabs(rCtrl.thumbstickY) > 0.25f) {
                                    INPUT inp{};
                                    inp.type = INPUT_MOUSE;
                                    inp.mi.dwFlags = MOUSEEVENTF_WHEEL;
                                    inp.mi.mouseData = static_cast<DWORD>(static_cast<int32_t>(rCtrl.thumbstickY * 36.0f));
                                    SendInput(1, &inp, sizeof(INPUT));
                                }
                            }
                        } else {
                            releaseMouseBtn(menuLeftMouseDown, MOUSEEVENTF_LEFTUP);
                            releaseMouseBtn(menuRightMouseDown, MOUSEEVENTF_RIGHTUP);
                        }
                    }
                }
            }
        }
    }
    if (!menuLaserHitValid && isWorldScreen) {
        wsInFlightX = 0.0f;
        wsInFlightY = 0.0f;
    }
    if (isUiMode && sessionFocused && menuLaserHitValid && !prevMenuLaserHitValid) {
        xr.QueueHapticPulse(1, 0.08f, 0.012f, 240.0f);
    }
    prevMenuLaserHitValid = isUiMode && menuLaserHitValid;
    if (!menuLaserHitValid || (gameState.vrActive && !gameState.uiOverlayVisible) || !sessionFocused) {
        releaseMouseBtn(menuLeftMouseDown, MOUSEEVENTF_LEFTUP);
        releaseMouseBtn(menuRightMouseDown, MOUSEEVENTF_RIGHTUP);
    }

    // Native Gameplay Input Bridge (Real Teardown tools, grab, interact & vanilla tool wheel):
    // Active ONLY in 3D VR gameplay (!isUiMode), never sends MOUSEEVENTF_MOVE so mouse-look never fights HMD tracking.
    {
        if (!swapChainHwnd && swapChain) {
            swapChain->GetHwnd(&swapChainHwnd);
        }
        const HWND fgWnd = GetForegroundWindow();
        const bool fgMatch = (swapChainHwnd != nullptr) &&
            (fgWnd == swapChainHwnd ||
             GetAncestor(swapChainHwnd, GA_ROOT) == fgWnd ||
             GetAncestor(fgWnd, GA_ROOT) == swapChainHwnd);
        const bool windowFocused = fgMatch && !IsIconic(swapChainHwnd);

        const auto& lCtrl = currentXrFrame.controllers[0];
        const auto& rCtrl = currentXrFrame.controllers[1];
        const float rTrig = std::isfinite(rCtrl.trigger) ? rCtrl.trigger : 0.0f;
        const float rGrip = std::isfinite(rCtrl.grip) ? rCtrl.grip : 0.0f;
        const float lTrig = std::isfinite(lCtrl.trigger) ? lCtrl.trigger : 0.0f;

        if (!isUiMode && prevIsUiMode && windowFocused && swapChainHwnd) {
            // Park the hidden OS cursor at window center when returning to gameplay so the next
            // 3D <screen> session starts with maximum symmetric cursor runway in all 4 directions.
            RECT parkRc{};
            if (GetClientRect(swapChainHwnd, &parkRc) && (parkRc.right > parkRc.left) && (parkRc.bottom > parkRc.top)) {
                POINT cPt{(parkRc.left + parkRc.right) / 2, (parkRc.top + parkRc.bottom) / 2};
                ClientToScreen(swapChainHwnd, &cPt);
                SetCursorPos(cPt.x, cPt.y);
                lastMenuCursorX = cPt.x;
                lastMenuCursorY = cPt.y;
            }
        }
        prevIsUiMode = isUiMode;

        if (isUiMode) {
            ReleaseGameplayInputs(true, true, true);
            prevGameLeftPrimaryBtn = lCtrl.primaryBtn;
            prevGameLeftSecondaryBtn = lCtrl.secondaryBtn;
            if (rTrig > 0.35f) {
                gameWaitTriggerReleaseAfterUi = true;
            }
            if (rGrip > 0.40f) {
                gameWaitGripReleaseAfterUi = true;
            }
            if (lTrig > 0.35f) {
                gameWaitInteractReleaseAfterUi = true;
            }

            // While operating a 3D world <screen> (campaign PC / terminals), allow exiting cleanly via
            // Left Trigger or Right B (both send real 'E' -> Teardown terminal isCancelTriggered()),
            // requiring a release first so the Left Trigger press that opened the PC never closes it.
            if (isWorldScreen && sessionFocused && windowFocused) {
                if (lTrig < 0.25f) {
                    wsWaitExitTrigRelease = false;
                }
                if (!rCtrl.secondaryBtn) {
                    wsWaitExitBtnRelease = false;
                }
                const bool wantExitDown =
                    ((!wsWaitExitTrigRelease) && (lTrig > 0.55f)) ||
                    ((!wsWaitExitBtnRelease) && rCtrl.secondaryBtn);
                const bool wantExitHold = wsExitKeyDown &&
                    (((!wsWaitExitTrigRelease) && (lTrig > 0.35f)) ||
                     ((!wsWaitExitBtnRelease) && rCtrl.secondaryBtn));
                const bool nextExitKey = wantExitDown || wantExitHold;
                if (nextExitKey != wsExitKeyDown) {
                    INPUT inp{};
                    inp.type = INPUT_KEYBOARD;
                    inp.ki.wVk = 'E';
                    inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
                    inp.ki.dwFlags = nextExitKey ? 0u : KEYEVENTF_KEYUP;
                    SendInput(1, &inp, sizeof(INPUT));
                    wsExitKeyDown = nextExitKey;
                    if (nextExitKey) {
                        xr.QueueHapticPulse(1, 0.20f, 0.020f, 200.0f);
                        LogInfo("[tid=%lu] WorldScreen exit key 'E' DOWN (lTrig=%.2f rB=%d)",
                                tid, lTrig, rCtrl.secondaryBtn ? 1 : 0);
                    }
                }
            } else if (wsExitKeyDown) {
                INPUT inp{};
                inp.type = INPUT_KEYBOARD;
                inp.ki.wVk = 'E';
                inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
                inp.ki.dwFlags = KEYEVENTF_KEYUP;
                SendInput(1, &inp, sizeof(INPUT));
                wsExitKeyDown = false;
            }
        } else if (gameState.vrActive && sessionFocused && windowFocused) {
            if (wsExitKeyDown) {
                INPUT inp{};
                inp.type = INPUT_KEYBOARD;
                inp.ki.wVk = 'E';
                inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
                inp.ki.dwFlags = KEYEVENTF_KEYUP;
                SendInput(1, &inp, sizeof(INPUT));
                wsExitKeyDown = false;
            }
            if (rTrig < 0.35f) {
                gameWaitTriggerReleaseAfterUi = false;
            }
            if (rGrip < 0.40f) {
                gameWaitGripReleaseAfterUi = false;
            }
            if (lTrig < 0.35f) {
                gameWaitInteractReleaseAfterUi = false;
            }

            // Left Trigger -> real Windows 'E' key (active both on foot and in vehicles for interact / enter-exit)
            bool wantInteract = gameInteractKeyDown;
            if (!gameInteractKeyDown && !gameWaitInteractReleaseAfterUi && lTrig > 0.55f) {
                wantInteract = true;
            } else if (gameInteractKeyDown && lTrig < 0.35f) {
                wantInteract = false;
            }
            if (wantInteract != gameInteractKeyDown) {
                INPUT inp{};
                inp.type = INPUT_KEYBOARD;
                inp.ki.wVk = 'E';
                inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
                inp.ki.dwFlags = wantInteract ? 0u : KEYEVENTF_KEYUP;
                SendInput(1, &inp, sizeof(INPUT));
                gameInteractKeyDown = wantInteract;
                if (wantInteract && gameInputLogCount < 10) {
                    ++gameInputLogCount;
                    LogInfo("[tid=%lu] GameInput #%u: LeftTrigger -> E key DOWN (toolId=%d)", tid, gameInputLogCount, gameState.toolId);
                }
            }

            const bool inVehicle = (gameState.toolId < 0);
            if (inVehicle) {
                // While driving, Right Trigger/Left Grip drive the vehicle in Lua; skip LMB/RMB/wheel synthesis.
                ReleaseGameplayInputs(true, true, false);
                prevGameLeftPrimaryBtn = lCtrl.primaryBtn;
                prevGameLeftSecondaryBtn = lCtrl.secondaryBtn;
            } else {
                // Right Trigger -> real Windows LMB for native tools EXCEPT hand-simulated tools in Lua:
                //   toolId 0 (none), 1 (sledge), 2 (spraycan), 3 (extinguisher), 4 (blowtorch) —
                //   all simulated strictly from the right-hand tool nozzle/head (never screen crosshair).
                const bool suppressNativeLmb =
                    (gameState.toolId == 0 || gameState.toolId == 1 || gameState.toolId == 2 ||
                     gameState.toolId == 3 || gameState.toolId == 4);
                if (suppressNativeLmb) {
                    ReleaseGameplayInputs(true, false, false);
                } else {
                    bool wantLmb = gameLmbDown;
                    if (!gameLmbDown && !gameWaitTriggerReleaseAfterUi && rTrig > 0.55f) {
                        wantLmb = true;
                    } else if (gameLmbDown && rTrig < 0.35f) {
                        wantLmb = false;
                    }
                    if (wantLmb != gameLmbDown) {
                        INPUT inp{};
                        inp.type = INPUT_MOUSE;
                        inp.mi.dwFlags = wantLmb ? MOUSEEVENTF_LEFTDOWN : MOUSEEVENTF_LEFTUP;
                        SendInput(1, &inp, sizeof(INPUT));
                        gameLmbDown = wantLmb;
                        if (wantLmb && gameInputLogCount < 10) {
                            ++gameInputLogCount;
                            LogInfo("[tid=%lu] GameInput #%u: RightTrigger -> LMB DOWN (toolId=%d)", tid, gameInputLogCount, gameState.toolId);
                        }
                    }
                }

                // Right Grip is 100% handled by hand-based VR grab & climbing in Lua (never invokes
                // Teardown's crosshair-centered 1st-person RMB grab).
                // Only map Right B -> RMB for vanilla tools that strictly need secondary detonation/activation
                // (C4 bomb=9, booster=14, turbo=15). Never send RMB for custom tools (99) so crouching with
                // Right B never triggers Teardown's crosshair-centered grab.
                const bool toolUsesSecondaryRmb =
                    (gameState.toolId == 9 || gameState.toolId == 14 || gameState.toolId == 15);
                const bool wantRmb = toolUsesSecondaryRmb && !gameWaitGripReleaseAfterUi && rCtrl.secondaryBtn;
                if (wantRmb != gameRmbDown) {
                    INPUT inp{};
                    inp.type = INPUT_MOUSE;
                    inp.mi.dwFlags = wantRmb ? MOUSEEVENTF_RIGHTDOWN : MOUSEEVENTF_RIGHTUP;
                    SendInput(1, &inp, sizeof(INPUT));
                    gameRmbDown = wantRmb;
                    if (wantRmb && gameInputLogCount < 10) {
                        ++gameInputLogCount;
                        LogInfo("[tid=%lu] GameInput #%u: RightB -> RMB DOWN (toolId=%d)", tid, gameInputLogCount, gameState.toolId);
                    }
                }
                (void)rGrip;

                // Left X / Left Y press edge -> real Windows Mouse Wheel (+120 / -120) for vanilla tool bar cycling
                if (lCtrl.primaryBtn && !prevGameLeftPrimaryBtn) {
                    INPUT inp{};
                    inp.type = INPUT_MOUSE;
                    inp.mi.dwFlags = MOUSEEVENTF_WHEEL;
                    inp.mi.mouseData = static_cast<DWORD>(WHEEL_DELTA);
                    SendInput(1, &inp, sizeof(INPUT));
                }
                if (lCtrl.secondaryBtn && !prevGameLeftSecondaryBtn) {
                    INPUT inp{};
                    inp.type = INPUT_MOUSE;
                    inp.mi.dwFlags = MOUSEEVENTF_WHEEL;
                    inp.mi.mouseData = static_cast<DWORD>(-WHEEL_DELTA);
                    SendInput(1, &inp, sizeof(INPUT));
                }
                prevGameLeftPrimaryBtn = lCtrl.primaryBtn;
                prevGameLeftSecondaryBtn = lCtrl.secondaryBtn;
            }
        } else {
            if (wsExitKeyDown) {
                INPUT inp{};
                inp.type = INPUT_KEYBOARD;
                inp.ki.wVk = 'E';
                inp.ki.wScan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
                inp.ki.dwFlags = KEYEVENTF_KEYUP;
                SendInput(1, &inp, sizeof(INPUT));
                wsExitKeyDown = false;
            }
            ReleaseGameplayInputs(true, true, true);
            prevGameLeftPrimaryBtn = lCtrl.primaryBtn;
            prevGameLeftSecondaryBtn = lCtrl.secondaryBtn;
        }
    }

    for (uint32_t eye = 0; eye < 2; ++eye) {
        if (!xr.AcquireEyeImage(eye, &xrEyeTextures[eye], xrEyeIndices[eye])) {
            LogError("[tid=%lu] RenderVrFrame #%u AcquireEyeImage(eye=%u) failed",
                     tid, traceFrame, eye);
            bothEyesAcquired = false;
            break;
        }

        const auto& eyeInfo = currentXrFrame.eyes[eye];
        const float tanL = std::tan(eyeInfo.fov.angleLeft);
        const float tanR = std::tan(eyeInfo.fov.angleRight);
        const float tanU = std::tan(eyeInfo.fov.angleUp);
        const float tanD = std::tan(eyeInfo.fov.angleDown);
        const float eyeTanX = std::max(0.1f, 0.5f * (tanR - tanL));
        const float eyeTanY = std::max(0.1f, 0.5f * (tanU - tanD));

        const uint64_t curSeq = static_cast<uint64_t>(traceFrame) + 1ull;
        const bool thisEyeFresh = eyeCapturedValid[eye] &&
                                  eyeCapturedFrameSeq[eye] > 0ull &&
                                  (curSeq - eyeCapturedFrameSeq[eye]) <= 2ull;
        const bool otherEyeFresh = eyeCapturedValid[1u - eye] &&
                                   eyeCapturedFrameSeq[1u - eye] > 0ull &&
                                   (curSeq - eyeCapturedFrameSeq[1u - eye]) <= 2ull;
        const bool useDirectEye = !isUiMode && gameState.vrActive &&
                                  (monoBypass || (rEye >= 0 && (thisEyeFresh || otherEyeFresh)));
        const uint32_t srcEye = thisEyeFresh ? eye : (1u - eye);
        const float activeEyeFovDeg = (useDirectEye && !monoBypass) ? eyeCapturedFov[srcEye] : gameState.cameraFovDeg;
        const float safeActiveFovDeg = std::isfinite(activeEyeFovDeg)
            ? std::clamp(activeEyeFovDeg, 60.0f, 150.0f)
            : 132.0f;
        const float activeHFovRad = safeActiveFovDeg * kDegToRad;
        const float activeTanX = gameState.vrActive ? std::tan(0.5f * activeHFovRad) : centerTanHalfFovX;
        const float activeTanY = gameState.vrActive ? (activeTanX / std::max(0.5f, srcAspect)) : centerTanHalfFovY;

        // 1. Per-eye ATW / depth reprojection pass (depth_reproject.hlsl)
        ReprojectParamsCB reproj{};
        reproj.srcResolution[0] = backbufferWidth;
        reproj.srcResolution[1] = backbufferHeight;
        reproj.dstResolution[0] = scaledW;
        reproj.dstResolution[1] = scaledH;
        reproj.nearZ = gameState.nearClip;
        reproj.farZ = gameState.farClip;
        reproj.ipd = xrCfg.ipdMeters;
        reproj.eyeOffset = (useDirectEye || isUiMode)
            ? 0.0f
            : (((eye == 0) ? (-0.5f * xrCfg.ipdMeters) : (0.5f * xrCfg.ipdMeters)) * stereoStrength);
        reproj.eyeIndex = eye;
        reproj.fovScaleX = activeTanX / eyeTanX;
        reproj.fovScaleY = activeTanY / eyeTanY;
        reproj.eyeTanHalfFovX = eyeTanX;
        reproj.eyeTanHalfFovY = eyeTanY;
        reproj.maxDisparityPx = 72.0f;
        reproj.disocclusionThresh = 0.06f;
        reproj.flags = useDirectEye
            ? (kReprojEnableRotDelta | kReprojDirectEye)
            : (isUiMode
                ? (kReprojEnableRotDelta | kReprojUiScreen)
                : (kReprojEnableHoleFill | kReprojEnableRotDelta));
        reproj.eyeFovCenterOffset[0] = -(tanR + tanL) / (2.0f * (tanR - tanL));
        reproj.eyeFovCenterOffset[1] = (tanU + tanD) / (2.0f * (tanU - tanD));
        reproj.uiPad[0] = comfortVignette;

        // Late-latched rotation delta from Teardown's rendered camera (or fixed menu panel) to live eye pose.
        // Conjugate OpenXR RH (-Z forward) rotation by diag(1, 1, -1, 1) to match depth_reproject.hlsl +Z rays.
        const Pose6DoF worldEyePose = playspaceToWorldPose(eyeInfo.pose);
        Quat deltaQ{0.0f, 0.0f, 0.0f, 1.0f};
        if (isUiMode && menuAnchorValid) {
            const Quat invAnchor = ConjQuat(menuAnchorRot);
            const Vec3 eyeDiff{
                eyeInfo.pose.pos.x - menuAnchorPos.x,
                eyeInfo.pose.pos.y - menuAnchorPos.y,
                eyeInfo.pose.pos.z - menuAnchorPos.z
            };
            const Vec3 eyeInPanel = RotateVecByQuat(invAnchor, eyeDiff);
            reproj.uiEyePosInPanel[0] = eyeInPanel.x;
            reproj.uiEyePosInPanel[1] = eyeInPanel.y;
            reproj.uiEyePosInPanel[2] = eyeInPanel.z;
            reproj.uiPanelDepth = kMenuDepthM;
            reproj.uiPanelHalfSize[0] = menuPanelHalfW;
            reproj.uiPanelHalfSize[1] = menuPanelHalfH;
            deltaQ = MulQuat(invAnchor, eyeInfo.pose.quat);
        } else if (useDirectEye && !monoBypass) {
            // Pure OpenXR playspace ATW delta: immune to any cross-frame Teardown player-yaw/anchor jitter.
            deltaQ = MulQuat(ConjQuat(eyeCapturedPlayspaceQuat[srcEye]), eyeInfo.pose.quat);
        } else {
            const Quat srcCamPlayspace = (gameState.vrActive && gameState.hmdPoseAtLuaTick.valid)
                ? NormalizeQuat(MulQuat(ConjQuat(worldAnchorRot), gameState.cameraWorldPose.quat))
                : currentXrFrame.centerEyePose.quat;
            deltaQ = MulQuat(ConjQuat(srcCamPlayspace), eyeInfo.pose.quat);
        }
        Mat4 deltaRotMat = ComposeTRS({0.0f, 0.0f, 0.0f}, deltaQ);
        deltaRotMat.m[2] = -deltaRotMat.m[2];
        deltaRotMat.m[6] = -deltaRotMat.m[6];
        deltaRotMat.m[8] = -deltaRotMat.m[8];
        deltaRotMat.m[9] = -deltaRotMat.m[9];
        TransposeToFloat16(deltaRotMat, reproj.deltaRotation);

        const uint32_t reprojCbSlot = nextCbSlot++;
        std::memcpy(cbBaseCpu + reprojCbSlot * 256ull, &reproj, sizeof(reproj));

        auto& et = eyeTargets[eye];
        TransitionResource(cmdList.Get(), et.color.Get(), et.colorState, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        et.colorState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        TransitionResource(cmdList.Get(), et.reprojDepth.Get(), et.reprojDepthState, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        et.reprojDepthState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

        cmdList->SetComputeRootSignature(reprojectRootSig.Get());
        cmdList->SetPipelineState(reprojectPso.Get());
        cmdList->SetComputeRootConstantBufferView(0, cbBaseGpu + reprojCbSlot * 256ull);
        cmdList->SetComputeRootDescriptorTable(
            1, (useDirectEye && !monoBypass) ? gpuSrv(8 + srcEye * 2) : gpuSrv(0));
        cmdList->SetComputeRootDescriptorTable(2, gpuSrv(2 + eye * 3));
        cmdList->Dispatch((scaledW + 7u) / 8u, (scaledH + 7u) / 8u, 1u);

        UavBarrier(cmdList.Get(), et.color.Get());
        UavBarrier(cmdList.Get(), et.reprojDepth.Get());

        if (!loggedCtrlValid &&
            (currentXrFrame.controllers[0].pose.valid || currentXrFrame.controllers[1].pose.valid)) {
            loggedCtrlValid = true;
            const auto& c0 = currentXrFrame.controllers[0].pose;
            const auto& c1 = currentXrFrame.controllers[1].pose;
            const auto& h = currentXrFrame.centerEyePose;
            LogInfo("[tid=%lu] OpenXR poses valid: HMD=(%.3f,%.3f,%.3f) L[%d]=(%.3f,%.3f,%.3f) R[%d]=(%.3f,%.3f,%.3f)",
                    tid,
                    h.pos.x, h.pos.y, h.pos.z,
                    c0.valid ? 1 : 0, c0.pos.x, c0.pos.y, c0.pos.z,
                    c1.valid ? 1 : 0, c1.pos.x, c1.pos.y, c1.pos.z);
        }

        const Pose6DoF rightAimWorld = playspaceToWorldPose(currentXrFrame.controllers[1].pose);

        // 2. Per-eye stereo pointer overlay pass (stereo_hands.hlsl):
        //    - Main Menu / Lobby / Pause (isUiMode): ZERO visual hands (no wrists, palms, fingers, or controller blocks);
        //      renders ONLY a sleek fading minimal laser pointer starting 0.12m ahead + glowing reticle dot on panel hit.
        //    - In-game VR (!isUiMode): completely skipped (Teardown renders real voxel hands, tools, and exact muzzle laser).
        const bool drawUiPointer = isUiMode && rightAimWorld.valid;
        if (drawUiPointer) {
            TransitionResource(cmdList.Get(), et.color.Get(), et.colorState, D3D12_RESOURCE_STATE_RENDER_TARGET);
            et.colorState = D3D12_RESOURCE_STATE_RENDER_TARGET;
            TransitionResource(cmdList.Get(), et.reprojDepth.Get(), et.reprojDepthState, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            et.reprojDepthState = D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE;

            D3D12_VIEWPORT vp{0.0f, 0.0f, static_cast<float>(scaledW), static_cast<float>(scaledH), 0.0f, 1.0f};
            D3D12_RECT scissor{0, 0, static_cast<LONG>(scaledW), static_cast<LONG>(scaledH)};
            cmdList->RSSetViewports(1, &vp);
            cmdList->RSSetScissorRects(1, &scissor);

            const D3D12_CPU_DESCRIPTOR_HANDLE rtv = cpuRtv(eye);
            const D3D12_CPU_DESCRIPTOR_HANDLE dsv = cpuDsv(eye);
            cmdList->ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 1.0f, 0, 0, nullptr);
            if (g_origOMSetRenderTargets) {
                g_origOMSetRenderTargets(cmdList.Get(), 1, &rtv, FALSE, &dsv);
            } else {
                cmdList->OMSetRenderTargets(1, &rtv, FALSE, &dsv);
            }

            cmdList->SetGraphicsRootSignature(handsRootSig.Get());
            cmdList->SetPipelineState(handsPso.Get());
            cmdList->SetGraphicsRootDescriptorTable(1, gpuSrv(2 + eye * 3 + 2));
            cmdList->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            cmdList->IASetVertexBuffers(0, 1, &vbView);
            cmdList->IASetIndexBuffer(&ibView);

            const Mat4 viewMat = ViewMatrixFromPose(worldEyePose);
            const Mat4 projMat = AsymmetricPerspectiveRH(eyeInfo.fov, gameState.nearClip, gameState.farClip);
            const Mat4 viewProj = MultiplyMat4(projMat, viewMat);

            auto drawMesh = [&](const MeshRange& mesh,
                                const Pose6DoF& worldPose,
                                const Vec3& scale,
                                const float (&color)[4],
                                uint32_t handFlags,
                                float eyeWParam = 1.0f) {
                if (nextCbSlot >= kCbSlotsPerFrame) return;
                const uint32_t cbSlot = nextCbSlot++;

                const Mat4 modelMat = ComposeTRS(worldPose.pos, worldPose.quat, scale);
                const Mat4 mvp = MultiplyMat4(viewProj, modelMat);

                HandPassParamsCB hp{};
                TransposeToFloat16(mvp, hp.modelViewProj);
                TransposeToFloat16(modelMat, hp.model);
                std::memcpy(hp.baseColor, color, sizeof(hp.baseColor));
                hp.viewportSize[0] = scaledW;
                hp.viewportSize[1] = scaledH;
                hp.flags = handFlags;
                hp.depthBias = 0.0005f;
                hp.eyeWorldPos[0] = worldEyePose.pos.x;
                hp.eyeWorldPos[1] = worldEyePose.pos.y;
                hp.eyeWorldPos[2] = worldEyePose.pos.z;
                hp.eyeWorldPos[3] = eyeWParam;
                std::memcpy(cbBaseCpu + cbSlot * 256ull, &hp, sizeof(hp));

                cmdList->SetGraphicsRootConstantBufferView(0, cbBaseGpu + cbSlot * 256ull);
                cmdList->DrawIndexedInstanced(mesh.indexCount, 1, mesh.startIndex, 0, 0);
            };

            constexpr float kLaserStartOffsetM = 0.12f;
            const float laserEndDist = menuLaserHitValid
                ? std::max(0.0f, menuLaserHitDist - 0.004f)
                : 1.65f;
            if (laserEndDist > kLaserStartOffsetM + 0.02f) {
                const float beamLen = laserEndDist - kLaserStartOffsetM;
                const Pose6DoF beamStartPose = ComposeLocalChildPose(
                    rightAimWorld, {0.0f, 0.0f, -kLaserStartOffsetM}, {0.0f, 0.0f, 0.0f, 1.0f});
                const bool activeLaserHit = menuLaserHitValid && menuLaserInTargetRect;
                const float hitLaserTint[4] = {0.35f, 0.92f, 1.0f, menuLeftMouseDown ? 0.85f : 0.62f};
                const float idleLaserTint[4] = {0.40f, 0.82f, 0.95f, 0.26f};
                drawMesh(laserMesh, beamStartPose, {1.0f, 1.0f, beamLen},
                         activeLaserHit ? hitLaserTint : idleLaserTint,
                         kHandLaserBeam | kHandDisableDepthTest,
                         activeLaserHit ? 1.0f : 0.0f);
            }
            if (menuLaserHitValid && menuLaserHitPose.valid) {
                const bool activeLaserHit = menuLaserInTargetRect;
                const float dotScale = menuLeftMouseDown ? 0.82f : (activeLaserHit ? 1.0f : 0.65f);
                const float dotTint[4] = {
                    menuLeftMouseDown ? 0.85f : 0.35f,
                    menuLeftMouseDown ? 1.00f : 0.96f,
                    menuLeftMouseDown ? 0.95f : 1.00f,
                    activeLaserHit ? 0.98f : 0.28f
                };
                drawMesh(dotMesh, menuLaserHitPose, {dotScale, dotScale, 1.0f},
                         dotTint, kHandReticleDot | kHandDisableDepthTest, 1.0f);
            }
        }

        // Copy eye output to OpenXR swapchain image (strict format/bounds guard so cmdList never poisons)
        const bool fullResCopy = (scaledW == eyeWidth && scaledH == eyeHeight) &&
                                 CanCopyTexture2D(xrEyeTextures[eye], et.color.Get(), false);
        const bool regionCopy = !fullResCopy &&
                                CanCopyTexture2DRegion(xrEyeTextures[eye], et.color.Get(), scaledW, scaledH);
        if (fullResCopy || regionCopy) {
            TransitionResource(cmdList.Get(), et.color.Get(), et.colorState, D3D12_RESOURCE_STATE_COPY_SOURCE);
            et.colorState = D3D12_RESOURCE_STATE_COPY_SOURCE;
            TransitionResource(cmdList.Get(), xrEyeTextures[eye],
                               D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_COPY_DEST);
            if (fullResCopy) {
                cmdList->CopyResource(xrEyeTextures[eye], et.color.Get());
            } else {
                D3D12_TEXTURE_COPY_LOCATION dstLoc{};
                dstLoc.pResource = xrEyeTextures[eye];
                dstLoc.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
                dstLoc.SubresourceIndex = 0;

                D3D12_TEXTURE_COPY_LOCATION srcLoc{};
                srcLoc.pResource = et.color.Get();
                srcLoc.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
                srcLoc.SubresourceIndex = 0;

                D3D12_BOX srcBox{};
                srcBox.left = 0;
                srcBox.top = 0;
                srcBox.front = 0;
                srcBox.right = scaledW;
                srcBox.bottom = scaledH;
                srcBox.back = 1;

                cmdList->CopyTextureRegion(&dstLoc, 0, 0, 0, &srcLoc, &srcBox);
            }
            TransitionResource(cmdList.Get(), xrEyeTextures[eye],
                               D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_RENDER_TARGET);
        } else {
            const auto xDesc = xrEyeTextures[eye]->GetDesc();
            const auto eDesc = et.color->GetDesc();
            LogError("[tid=%lu] Eye %u copy skipped: mismatch xr=%llux%u(fmt=%d) vs target=%llux%u(fmt=%d) scaled=%ux%u",
                     tid, eye,
                     static_cast<unsigned long long>(xDesc.Width), xDesc.Height, static_cast<int>(xDesc.Format),
                     static_cast<unsigned long long>(eDesc.Width), eDesc.Height, static_cast<int>(eDesc.Format),
                     scaledW, scaledH);
            bothEyesAcquired = false;
        }
    }

    if (firstFive || !lastTraceValid || bothEyesAcquired != lastBothEyesAcquired) {
        LogInfo("[tid=%lu] RenderVrFrame #%u AcquireEyeImage (bothEyes=%d, eye0=%p, eye1=%p)",
                tid, traceFrame, bothEyesAcquired ? 1 : 0,
                static_cast<void*>(xrEyeTextures[0]), static_cast<void*>(xrEyeTextures[1]));
    }

    // Clean 16:9 desktop monitor mirror (Ctrl+Shift+M cycles: Cropped Left Eye -> Cropped Right Eye -> Raw Full-FOV).
    // Stabilizes single-eye output (zero IPD wobble) and crops ultra-wide ~120 deg VR edges into a crisp ~94 deg 16:9 frame.
    {
        const bool ctrlM = ((GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0) &&
                           ((GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0) &&
                           ((GetAsyncKeyState('M') & 0x8000) != 0);
        if (ctrlM && !prevMirrorToggleKey) {
            desktopMirrorMode = (desktopMirrorMode + 1u) % 3u;
            desktopMirrorValid = false;
            const char* modeLbl = (desktopMirrorMode == 0u) ? "16:9 Cropped Left Eye"
                : ((desktopMirrorMode == 1u) ? "16:9 Cropped Right Eye" : "Raw Stabilized Left Eye");
            LogInfo("[tid=%lu] Desktop Mirror mode -> %s (Ctrl+Shift+M)", tid, modeLbl);
        }
        prevMirrorToggleKey = ctrlM;
    }
    if (!isUiMode && desktopMirrorEye0 && presentBackbuf &&
        CanCopyTexture2D(desktopMirrorEye0.Get(), presentBackbuf.Get(), false)) {
        const int targetMirrorEye = (desktopMirrorMode == 1u) ? 1 : 0;
        const bool isCaptureEye = (rEye < 0) || (rEye == targetMirrorEye);
        if (isCaptureEye) {
            TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                               D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_SOURCE);
            TransitionResource(cmdList.Get(), desktopMirrorEye0.Get(),
                               D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_DEST);
            cmdList->CopyResource(desktopMirrorEye0.Get(), presentBackbuf.Get());
            TransitionResource(cmdList.Get(), desktopMirrorEye0.Get(),
                               D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
            TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                               D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_PRESENT);
            desktopMirrorValid = true;
        }

        if (desktopMirrorValid) {
            const bool wantCropped = (desktopMirrorMode < 2u) && mirrorCropPso && mirrorCropRootSig &&
                                     hudQuadIntermediate && (nextCbSlot < kCbSlotsPerFrame) &&
                                     CanCopyTexture2D(presentBackbuf.Get(), hudQuadIntermediate.Get(), false);
            if (wantCropped) {
                ReprojectParamsCB mirCb{};
                mirCb.srcResolution[0] = backbufferWidth;
                mirCb.srcResolution[1] = backbufferHeight;
                mirCb.fovScaleX = 0.78f; // Crops ~120 deg VR FOV cleanly to a ~94 deg 16:9 stream/recording view
                const uint32_t mirCbSlot = nextCbSlot++;
                std::memcpy(cbBaseCpu + mirCbSlot * 256ull, &mirCb, sizeof(mirCb));

                TransitionResource(cmdList.Get(), hudQuadIntermediate.Get(),
                                   hudQuadState, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
                hudQuadState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

                ID3D12DescriptorHeap* heaps[] = {srvUavHeap.Get()};
                cmdList->SetDescriptorHeaps(1, heaps);
                cmdList->SetComputeRootSignature(mirrorCropRootSig.Get());
                cmdList->SetPipelineState(mirrorCropPso.Get());
                cmdList->SetComputeRootConstantBufferView(0, cbBaseGpu + mirCbSlot * 256ull);
                cmdList->SetComputeRootDescriptorTable(1, gpuSrv(17));
                cmdList->SetComputeRootDescriptorTable(2, gpuSrv(16));
                cmdList->Dispatch((backbufferWidth + 7u) / 8u, (backbufferHeight + 7u) / 8u, 1u);
                UavBarrier(cmdList.Get(), hudQuadIntermediate.Get());

                TransitionResource(cmdList.Get(), hudQuadIntermediate.Get(),
                                   hudQuadState, D3D12_RESOURCE_STATE_COPY_SOURCE);
                hudQuadState = D3D12_RESOURCE_STATE_COPY_SOURCE;
                TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                                   D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
                cmdList->CopyResource(presentBackbuf.Get(), hudQuadIntermediate.Get());
                TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                                   D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
            } else if (!isCaptureEye) {
                TransitionResource(cmdList.Get(), desktopMirrorEye0.Get(),
                                   D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_SOURCE);
                TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                                   D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
                cmdList->CopyResource(presentBackbuf.Get(), desktopMirrorEye0.Get());
                TransitionResource(cmdList.Get(), presentBackbuf.Get(),
                                   D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
                TransitionResource(cmdList.Get(), desktopMirrorEye0.Get(),
                                   D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
            }
        }
    }

    // 2D HUD Quad layer disabled: in UI/Pause mode the world-locked 3D virtual screen already renders
    // cleanly in stereo (with 3D hands + laser), and during gameplay no separate 2D HUD quad clutter is submitted.
    const bool quadSubmitted = false;

    const HRESULT closeHr = cmdList->Close();
    if (FAILED(closeHr)) {
        LogDeviceRemovedReason(device.Get(), "GraphicsCommandList::Close", closeHr);
        for (uint32_t eye = 0; eye < 2; ++eye) {
            if (xrEyeTextures[eye]) {
                xr.ReleaseEyeImage(eye);
            }
        }
        xr.EndFrame(currentXrFrame, false, false);
        xrFrameBegun = false;
        // Recreate cmdList immediately so subsequent frames never get stuck in Reset() failure
        RecreateCommandList();
        resetFrameFlags();
        return;
    }

    if (firstFive || !lastTraceValid ||
        capturedThisFrame != lastWorldCaptured ||
        needFallbackCapture != lastFallbackCaptured ||
        bothEyesAcquired != lastBothEyesAcquired) {
        LogInfo("[tid=%lu] RenderVrFrame #%u ExecuteCommandLists (captured=%d, depthFallback=%d, bothEyes=%d, quad=%d)",
                tid, traceFrame,
                capturedThisFrame ? 1 : 0,
                needFallbackCapture ? 1 : 0,
                bothEyesAcquired ? 1 : 0,
                quadSubmitted ? 1 : 0);
    }

    ID3D12CommandList* lists[] = {cmdList.Get()};
    commandQueue->ExecuteCommandLists(1, lists);

    const uint64_t signalVal = ++nextFenceValue;
    fenceValues[frameIdx] = signalVal;
    const HRESULT sigHr = commandQueue->Signal(fence.Get(), signalVal);
    if (FAILED(sigHr)) {
        LogDeviceRemovedReason(device.Get(), "RenderVrFrame Signal", sigHr);
    }

    for (uint32_t eye = 0; eye < 2; ++eye) {
        if (xrEyeTextures[eye]) {
            xr.ReleaseEyeImage(eye);
        }
    }
    if (firstFive || !lastTraceValid || bothEyesAcquired != lastBothEyesAcquired) {
        LogInfo("[tid=%lu] RenderVrFrame #%u EndFrame (stereo=%d, quad=%d)",
                tid, traceFrame, bothEyesAcquired ? 1 : 0, quadSubmitted ? 1 : 0);
    }
    xr.EndFrame(currentXrFrame, bothEyesAcquired, quadSubmitted);

    lastTraceValid = true;
    lastPollOk = pollOk;
    lastSessionRunning = sessionRunning;
    lastSessionFocused = sessionFocused;
    lastShouldRender = currentXrFrame.shouldRender;
    lastViewsLocated = currentXrFrame.viewsLocated;
    lastWorldCaptured = capturedThisFrame;
    lastFallbackCaptured = needFallbackCapture;
    lastBothEyesAcquired = bothEyesAcquired;

    xrFrameBegun = false;
    resetFrameFlags();
    frameIdx = (frameIdx + 1u) % kNumFramesInFlight;
}

void D3D12Hook::Impl::ShutdownResources() {
    pipelineReady.store(false, std::memory_order_release);
    if (xrProbeThread.joinable()) {
        if (IsProcessTerminating()) {
            xrProbeThread.detach();
        } else {
            xrProbeThread.join();
        }
    }
    if (!IsProcessTerminating()) {
        ReleaseAllInjectedInputs();
        WaitForGpu();
        if (cbUploadBuffer && cbMappedPtr) {
            cbUploadBuffer->Unmap(0, nullptr);
            cbMappedPtr = nullptr;
        }
        OpenXRBridge::Instance().Shutdown();
    } else {
        cbMappedPtr = nullptr;
    }
    if (fenceEvent) {
        CloseHandle(fenceEvent);
        fenceEvent = nullptr;
    }
}

D3D12Hook& D3D12Hook::Instance() {
    static D3D12Hook instance;
    return instance;
}

D3D12Hook::~D3D12Hook() {
    Shutdown();
    if (!IsProcessTerminating()) {
        delete impl_;
    }
    impl_ = nullptr;
}

bool D3D12Hook::Initialize() {
    if (!impl_) {
        impl_ = new Impl();
        g_impl = impl_;
    }
    std::lock_guard<std::mutex> lock(impl_->pipelineMutex);
    if (impl_->initialized) {
        return true;
    }

#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
    MH_Initialize();
    impl_->hooked = true;
#endif
    impl_->initialized = true;
    LogInfo("D3D12Hook initialized");
    return true;
}

void D3D12Hook::OnDxgiFactoryCreated(IUnknown* factory) {
    if (!impl_ || !factory) return;
    static std::once_flag s_hookFactoryOnce;
    std::call_once(s_hookFactoryOnce, [factory]() {
#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
        ComPtr<IDXGIFactory> f0;
        if (SUCCEEDED(factory->QueryInterface(IID_PPV_ARGS(&f0)))) {
            void** vt = *reinterpret_cast<void***>(f0.Get());
            // IDXGIFactory::CreateSwapChain = slot 10
            if (MH_CreateHook(vt[10], reinterpret_cast<void*>(&Hook_CreateSwapChain),
                              reinterpret_cast<void**>(&g_origCreateSwapChain)) == MH_OK) {
                MH_EnableHook(vt[10]);
            }
        }
        ComPtr<IDXGIFactory2> f2;
        if (SUCCEEDED(factory->QueryInterface(IID_PPV_ARGS(&f2)))) {
            void** vt2 = *reinterpret_cast<void***>(f2.Get());
            // IDXGIFactory2::CreateSwapChainForHwnd = slot 15
            if (MH_CreateHook(vt2[15], reinterpret_cast<void*>(&Hook_CreateSwapChainForHwnd),
                              reinterpret_cast<void**>(&g_origCreateSwapChainForHwnd)) == MH_OK) {
                MH_EnableHook(vt2[15]);
            }
        }
        LogInfo("Hooked IDXGIFactory CreateSwapChain / CreateSwapChainForHwnd");
#else
        (void)factory;
#endif
    });
}

void D3D12Hook::Shutdown() {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->pipelineMutex);
    impl_->ShutdownResources();
#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
    if (!IsProcessTerminating()) {
        MH_DisableHook(MH_ALL_HOOKS);
    }
#endif
    impl_->initialized = false;
    g_impl = nullptr;
}

bool D3D12Hook::IsHooked() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->pipelineMutex);
    return impl_->hooked;
}

} // namespace tdvr
