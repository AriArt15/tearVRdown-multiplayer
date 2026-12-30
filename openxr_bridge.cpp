#include "openxr_bridge.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
#ifndef XR_USE_PLATFORM_WIN32
#define XR_USE_PLATFORM_WIN32
#endif
#ifndef XR_USE_GRAPHICS_API_D3D12
#define XR_USE_GRAPHICS_API_D3D12
#endif
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#endif

namespace tdvr {

namespace {

constexpr float kRadToDeg = 57.295779513f;
constexpr float kExpandedFovMultiplier = 1.12f; // ~12% FOV expansion for disocclusion margin
constexpr int64_t kSwapchainWaitTimeoutNs = 50000000LL; // 50 ms bounded wait (prevents 200ms+ stalls on dead HMD)
constexpr float kWaitFrameStallUnfocusedMs = 180.0f;
constexpr float kWaitFrameStallAnyMs = 300.0f;
constexpr uint32_t kStallFramesToStandby = 2u;
constexpr uint32_t kSwapTimeoutsToStandby = 2u;

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR

const char* XrSessionStateName(XrSessionState s) {
    switch (s) {
        case XR_SESSION_STATE_UNKNOWN:      return "UNKNOWN";
        case XR_SESSION_STATE_IDLE:         return "IDLE";
        case XR_SESSION_STATE_READY:        return "READY";
        case XR_SESSION_STATE_SYNCHRONIZED: return "SYNCHRONIZED";
        case XR_SESSION_STATE_VISIBLE:      return "VISIBLE";
        case XR_SESSION_STATE_FOCUSED:      return "FOCUSED";
        case XR_SESSION_STATE_STOPPING:     return "STOPPING";
        case XR_SESSION_STATE_LOSS_PENDING: return "LOSS_PENDING";
        case XR_SESSION_STATE_EXITING:      return "EXITING";
        default:                            return "OTHER";
    }
}

Pose6DoF ToPose6DoF(const XrPosef& p, bool valid) {
    Pose6DoF out{};
    out.pos = {p.position.x, p.position.y, p.position.z};
    out.quat = NormalizeQuat({p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w});
    out.valid = valid;
    return out;
}

EyeFov ToEyeFov(const XrFovf& f) {
    return EyeFov{f.angleLeft, f.angleRight, f.angleUp, f.angleDown};
}

bool CheckXr(XrResult res, const char* callName) {
    if (XR_FAILED(res)) {
        LogError("[tid=%lu] OpenXR %s failed (XrResult=%d)",
                 GetCurrentThreadId(), callName, static_cast<int>(res));
        return false;
    }
    return true;
}

bool IsFatalXrResult(XrResult res) {
    return res == XR_ERROR_SESSION_LOST ||
           res == XR_ERROR_INSTANCE_LOST ||
           res == XR_ERROR_RUNTIME_FAILURE ||
           res == XR_ERROR_FORM_FACTOR_UNAVAILABLE ||
           res == XR_ERROR_SYSTEM_INVALID;
}

#endif

Pose6DoF ComputeCenterEyePose(const Pose6DoF& left, const Pose6DoF& right, float& outIpd) {
    const float dx = right.pos.x - left.pos.x;
    const float dy = right.pos.y - left.pos.y;
    const float dz = right.pos.z - left.pos.z;
    outIpd = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (outIpd < 0.03f || outIpd > 0.10f) {
        outIpd = 0.063f;
    }

    Pose6DoF center{};
    center.pos = {
        0.5f * (left.pos.x + right.pos.x),
        0.5f * (left.pos.y + right.pos.y),
        0.5f * (left.pos.z + right.pos.z)
    };
    center.quat = SlerpQuat(left.quat, right.quat, 0.5f);
    center.valid = left.valid && right.valid;
    return center;
}

} // namespace

struct OpenXRBridge::Impl {
    mutable std::mutex mutex;
    bool initialized = false;
    bool sessionRunning = false;
    bool sessionFocused = false;
    bool hmdStandby = false;
    bool needsReconnect = false;
    uint32_t consecutiveStallFrames = 0;
    uint32_t consecutiveSwapTimeouts = 0;
    float lastWaitFrameMs = 0.0f;
    LARGE_INTEGER qpcFreq{};
    OpenXRConfig config{};
    uint32_t activeExtentW = 0;
    uint32_t activeExtentH = 0;
    DXGI_FORMAT eyeFormat = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
    DXGI_FORMAT quadFormat = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XrSession session = XR_NULL_HANDLE;
    XrSessionState sessionState = XR_SESSION_STATE_UNKNOWN;
    XrSpace appSpace = XR_NULL_HANDLE;
    XrSpace viewSpace = XR_NULL_HANDLE;

    PFN_xrGetD3D12GraphicsRequirementsKHR pfnGetD3D12Reqs = nullptr;

    std::array<XrViewConfigurationView, 2> viewConfigs{};
    std::array<XrView, 2> views{};

    struct SwapchainData {
        XrSwapchain handle = XR_NULL_HANDLE;
        std::vector<XrSwapchainImageD3D12KHR> images;
        uint32_t width = 0;
        uint32_t height = 0;
        bool imageAcquired = false;
    };
    std::array<SwapchainData, 2> eyeSwapchains{};
    SwapchainData quadSwapchain{};

    // Input actions
    XrActionSet actionSet = XR_NULL_HANDLE;
    std::array<XrPath, 2> handPaths{};
    XrAction poseAction = XR_NULL_HANDLE;
    XrAction gripPoseAction = XR_NULL_HANDLE;
    XrAction triggerAction = XR_NULL_HANDLE;
    XrAction gripAction = XR_NULL_HANDLE;
    XrAction thumbstickAction = XR_NULL_HANDLE;
    XrAction primaryBtnAction = XR_NULL_HANDLE;
    XrAction secondaryBtnAction = XR_NULL_HANDLE;
    XrAction thumbstickClickAction = XR_NULL_HANDLE;
    XrAction menuBtnAction = XR_NULL_HANDLE;
    XrAction hapticAction = XR_NULL_HANDLE;
    std::array<XrSpace, 2> handSpaces{};
    std::array<XrSpace, 2> gripSpaces{};

    bool frameBegun = false;
    XrTime lastPredictedTime = 0;
    uint32_t frameLogCount = 0;
    bool initErrorLogged = false;

    struct PendingHaptic {
        bool pending = false;
        bool stopOnly = false;
        float amplitude = 0.0f;
        float durationSec = 0.0f;
        float frequencyHz = 0.0f;
    };
    std::mutex hapticMutex;
    std::array<PendingHaptic, 2> pendingHaptics{};
    uint32_t hapticLogCount = 0;
    uint32_t hapticErrLogCount = 0;

    bool CreateInstance();
    bool InitializeSystemAndSession(ID3D12Device* device, ID3D12CommandQueue* queue);
    bool CreateSwapchains();
    bool RecreateQuadSwapchain(uint32_t width, uint32_t height);
    bool CreateActions();
    void DestroyResources();
    void ApplyHapticLocked(uint32_t handIdx, bool stopOnly, float amplitude, float durationSec, float frequencyHz);
    void FlushPendingHapticsLocked();
    void QueryControllers(XrTime time, std::array<ControllerState, 2>& outControllers);
#endif
};

OpenXRBridge& OpenXRBridge::Instance() {
    static OpenXRBridge instance;
    return instance;
}

OpenXRBridge::~OpenXRBridge() {
    Shutdown();
    if (!IsProcessTerminating()) {
        delete impl_;
    }
    impl_ = nullptr;
}

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR

bool OpenXRBridge::Impl::CreateInstance() {
    uint32_t extCount = 0;
    if (!CheckXr(xrEnumerateInstanceExtensionProperties(nullptr, 0, &extCount, nullptr),
                 "xrEnumerateInstanceExtensionProperties(count)")) {
        return false;
    }
    std::vector<XrExtensionProperties> exts(extCount, {XR_TYPE_EXTENSION_PROPERTIES});
    if (!CheckXr(xrEnumerateInstanceExtensionProperties(nullptr, extCount, &extCount, exts.data()),
                 "xrEnumerateInstanceExtensionProperties")) {
        return false;
    }

    bool hasD3D12Ext = false;
    for (const auto& ext : exts) {
        if (std::strcmp(ext.extensionName, XR_KHR_D3D12_ENABLE_EXTENSION_NAME) == 0) {
            hasD3D12Ext = true;
            break;
        }
    }
    if (!hasD3D12Ext) {
        LogError("OpenXR runtime does not support %s", XR_KHR_D3D12_ENABLE_EXTENSION_NAME);
        return false;
    }

    const char* enabledExts[] = {XR_KHR_D3D12_ENABLE_EXTENSION_NAME};
    XrInstanceCreateInfo ici{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(ici.applicationInfo.applicationName, "tearVRdown-multiplayer", XR_MAX_APPLICATION_NAME_SIZE - 1);
    ici.applicationInfo.applicationVersion = 1;
    std::strncpy(ici.applicationInfo.engineName, "Teardown", XR_MAX_ENGINE_NAME_SIZE - 1);
    ici.applicationInfo.engineVersion = 2;
    ici.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    ici.enabledExtensionCount = 1;
    ici.enabledExtensionNames = enabledExts;

    XrResult res = xrCreateInstance(&ici, &instance);
    if (XR_FAILED(res)) {
        if (!initErrorLogged) {
            LogError("[tid=%lu] OpenXR xrCreateInstance failed (XrResult=%d)",
                     GetCurrentThreadId(), static_cast<int>(res));
        }
        return false;
    }

    if (!CheckXr(xrGetInstanceProcAddr(instance, "xrGetD3D12GraphicsRequirementsKHR",
                                       reinterpret_cast<PFN_xrVoidFunction*>(&pfnGetD3D12Reqs)),
                 "xrGetInstanceProcAddr(xrGetD3D12GraphicsRequirementsKHR)")) {
        return false;
    }
    return true;
}

bool OpenXRBridge::Impl::InitializeSystemAndSession(ID3D12Device* device, ID3D12CommandQueue* queue) {
    XrSystemGetInfo sgi{XR_TYPE_SYSTEM_GET_INFO};
    sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    const XrResult sysRes = xrGetSystem(instance, &sgi, &systemId);
    if (XR_FAILED(sysRes)) {
        if (!initErrorLogged) {
            LogError("[tid=%lu] OpenXR xrGetSystem failed (XrResult=%d)",
                     GetCurrentThreadId(), static_cast<int>(sysRes));
        }
        return false;
    }

    XrGraphicsRequirementsD3D12KHR reqs{XR_TYPE_GRAPHICS_REQUIREMENTS_D3D12_KHR};
    if (!CheckXr(pfnGetD3D12Reqs(instance, systemId, &reqs), "xrGetD3D12GraphicsRequirementsKHR")) {
        return false;
    }

    const LUID adapterLuid = device->GetAdapterLuid();
    if (std::memcmp(&adapterLuid, &reqs.adapterLuid, sizeof(LUID)) != 0) {
        LogError("OpenXR D3D12 adapter LUID mismatch with Teardown D3D12Device");
    }

    XrGraphicsBindingD3D12KHR binding{XR_TYPE_GRAPHICS_BINDING_D3D12_KHR};
    binding.device = device;
    binding.queue = queue;

    XrSessionCreateInfo sci{XR_TYPE_SESSION_CREATE_INFO};
    sci.next = &binding;
    sci.systemId = systemId;
    if (!CheckXr(xrCreateSession(instance, &sci, &session), "xrCreateSession")) {
        return false;
    }

    // Prefer STAGE space, fall back to LOCAL space
    uint32_t spaceCount = 0;
    xrEnumerateReferenceSpaces(session, 0, &spaceCount, nullptr);
    std::vector<XrReferenceSpaceType> spaces(spaceCount);
    xrEnumerateReferenceSpaces(session, spaceCount, &spaceCount, spaces.data());

    XrReferenceSpaceType chosenSpace = XR_REFERENCE_SPACE_TYPE_LOCAL;
    for (auto s : spaces) {
        if (s == XR_REFERENCE_SPACE_TYPE_STAGE) {
            chosenSpace = XR_REFERENCE_SPACE_TYPE_STAGE;
            break;
        }
    }

    XrReferenceSpaceCreateInfo rsci{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    rsci.referenceSpaceType = chosenSpace;
    rsci.poseInReferenceSpace = {{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
    if (!CheckXr(xrCreateReferenceSpace(session, &rsci, &appSpace), "xrCreateReferenceSpace(app)")) {
        return false;
    }

    rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    if (!CheckXr(xrCreateReferenceSpace(session, &rsci, &viewSpace), "xrCreateReferenceSpace(view)")) {
        return false;
    }

    return true;
}

bool OpenXRBridge::Impl::CreateSwapchains() {
    uint32_t viewCount = 0;
    viewConfigs = {XrViewConfigurationView{XR_TYPE_VIEW_CONFIGURATION_VIEW},
                   XrViewConfigurationView{XR_TYPE_VIEW_CONFIGURATION_VIEW}};
    if (!CheckXr(xrEnumerateViewConfigurationViews(instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
                                                   2, &viewCount, viewConfigs.data()),
                 "xrEnumerateViewConfigurationViews")) {
        return false;
    }

    uint32_t formatCount = 0;
    xrEnumerateSwapchainFormats(session, 0, &formatCount, nullptr);
    std::vector<int64_t> formats(formatCount);
    xrEnumerateSwapchainFormats(session, formatCount, &formatCount, formats.data());

    auto pickFormat = [&](DXGI_FORMAT preferred, DXGI_FORMAT fallback) -> DXGI_FORMAT {
        for (int64_t f : formats) {
            if (static_cast<DXGI_FORMAT>(f) == preferred) return preferred;
        }
        for (int64_t f : formats) {
            if (static_cast<DXGI_FORMAT>(f) == fallback) return fallback;
        }
        return formats.empty() ? fallback : static_cast<DXGI_FORMAT>(formats[0]);
    };

    eyeFormat = pickFormat(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, DXGI_FORMAT_R8G8B8A8_UNORM);
    quadFormat = pickFormat(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, DXGI_FORMAT_R8G8B8A8_UNORM);

    config.eyeWidth = viewConfigs[0].recommendedImageRectWidth;
    config.eyeHeight = viewConfigs[0].recommendedImageRectHeight;
    activeExtentW = config.eyeWidth;
    activeExtentH = config.eyeHeight;

    for (uint32_t eye = 0; eye < 2; ++eye) {
        auto& sc = eyeSwapchains[eye];
        sc.width = viewConfigs[eye].recommendedImageRectWidth;
        sc.height = viewConfigs[eye].recommendedImageRectHeight;

        XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        sci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                         XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
        sci.format = static_cast<int64_t>(eyeFormat);
        sci.sampleCount = 1;
        sci.width = sc.width;
        sci.height = sc.height;
        sci.faceCount = 1;
        sci.arraySize = 1;
        sci.mipCount = 1;

        if (!CheckXr(xrCreateSwapchain(session, &sci, &sc.handle), "xrCreateSwapchain(eye)")) {
            return false;
        }

        uint32_t imgCount = 0;
        xrEnumerateSwapchainImages(sc.handle, 0, &imgCount, nullptr);
        sc.images.resize(imgCount, {XR_TYPE_SWAPCHAIN_IMAGE_D3D12_KHR});
        if (!CheckXr(xrEnumerateSwapchainImages(sc.handle, imgCount, &imgCount,
                                                reinterpret_cast<XrSwapchainImageBaseHeader*>(sc.images.data())),
                     "xrEnumerateSwapchainImages(eye)")) {
            return false;
        }
    }

    // Create Quad UI swapchain for Teardown HUD/menus
    RecreateQuadSwapchain(config.quadWidth, config.quadHeight);

    views = {XrView{XR_TYPE_VIEW}, XrView{XR_TYPE_VIEW}};
    return true;
}

bool OpenXRBridge::Impl::RecreateQuadSwapchain(uint32_t width, uint32_t height) {
    if (session == XR_NULL_HANDLE || width == 0 || height == 0) {
        return false;
    }
    if (quadSwapchain.handle != XR_NULL_HANDLE &&
        quadSwapchain.width == width && quadSwapchain.height == height) {
        return true;
    }
    if (quadSwapchain.imageAcquired) {
        return false;
    }
    if (quadSwapchain.handle != XR_NULL_HANDLE) {
        xrDestroySwapchain(quadSwapchain.handle);
        quadSwapchain.handle = XR_NULL_HANDLE;
    }
    quadSwapchain.images.clear();

    quadSwapchain.width = width;
    quadSwapchain.height = height;
    config.quadWidth = width;
    config.quadHeight = height;

    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                     XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    sci.format = static_cast<int64_t>(quadFormat);
    sci.sampleCount = 1;
    sci.width = quadSwapchain.width;
    sci.height = quadSwapchain.height;
    sci.faceCount = 1;
    sci.arraySize = 1;
    sci.mipCount = 1;

    if (!CheckXr(xrCreateSwapchain(session, &sci, &quadSwapchain.handle), "xrCreateSwapchain(quad)")) {
        return false;
    }
    uint32_t imgCount = 0;
    xrEnumerateSwapchainImages(quadSwapchain.handle, 0, &imgCount, nullptr);
    quadSwapchain.images.resize(imgCount, {XR_TYPE_SWAPCHAIN_IMAGE_D3D12_KHR});
    if (!CheckXr(xrEnumerateSwapchainImages(quadSwapchain.handle, imgCount, &imgCount,
                                            reinterpret_cast<XrSwapchainImageBaseHeader*>(quadSwapchain.images.data())),
                 "xrEnumerateSwapchainImages(quad)")) {
        xrDestroySwapchain(quadSwapchain.handle);
        quadSwapchain.handle = XR_NULL_HANDLE;
        quadSwapchain.images.clear();
        return false;
    }
    return true;
}

bool OpenXRBridge::Impl::CreateActions() {
    XrActionSetCreateInfo asci{XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(asci.actionSetName, "tdvr_gameplay", XR_MAX_ACTION_SET_NAME_SIZE - 1);
    std::strncpy(asci.localizedActionSetName, "tearVRdown-multiplayer Gameplay", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE - 1);
    asci.priority = 0;
    if (!CheckXr(xrCreateActionSet(instance, &asci, &actionSet), "xrCreateActionSet")) {
        return false;
    }

    xrStringToPath(instance, "/user/hand/left", &handPaths[0]);
    xrStringToPath(instance, "/user/hand/right", &handPaths[1]);

    auto makeAction = [&](const char* name, const char* locName, XrActionType type, XrAction& out) {
        XrActionCreateInfo aci{XR_TYPE_ACTION_CREATE_INFO};
        aci.actionType = type;
        std::strncpy(aci.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
        std::strncpy(aci.localizedActionName, locName, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
        aci.countSubactionPaths = 2;
        aci.subactionPaths = handPaths.data();
        return CheckXr(xrCreateAction(actionSet, &aci, &out), name);
    };

    if (!makeAction("hand_pose", "Hand Pose", XR_ACTION_TYPE_POSE_INPUT, poseAction) ||
        !makeAction("grip_pose", "Grip Pose", XR_ACTION_TYPE_POSE_INPUT, gripPoseAction) ||
        !makeAction("trigger", "Trigger", XR_ACTION_TYPE_FLOAT_INPUT, triggerAction) ||
        !makeAction("grip", "Grip", XR_ACTION_TYPE_FLOAT_INPUT, gripAction) ||
        !makeAction("thumbstick", "Thumbstick", XR_ACTION_TYPE_VECTOR2F_INPUT, thumbstickAction) ||
        !makeAction("primary_btn", "Primary Button", XR_ACTION_TYPE_BOOLEAN_INPUT, primaryBtnAction) ||
        !makeAction("secondary_btn", "Secondary Button", XR_ACTION_TYPE_BOOLEAN_INPUT, secondaryBtnAction) ||
        !makeAction("thumbstick_click", "Thumbstick Click", XR_ACTION_TYPE_BOOLEAN_INPUT, thumbstickClickAction) ||
        !makeAction("menu_btn", "Menu Button", XR_ACTION_TYPE_BOOLEAN_INPUT, menuBtnAction) ||
        !makeAction("haptic", "Haptic", XR_ACTION_TYPE_VIBRATION_OUTPUT, hapticAction)) {
        return false;
    }

    auto suggestProfile = [&](const char* profileStr, const std::vector<std::pair<XrAction, const char*>>& pairs) {
        XrPath profilePath = XR_NULL_PATH;
        xrStringToPath(instance, profileStr, &profilePath);
        std::vector<XrActionSuggestedBinding> bindings;
        bindings.reserve(pairs.size());
        for (const auto& [act, pathStr] : pairs) {
            XrPath p = XR_NULL_PATH;
            if (XR_SUCCEEDED(xrStringToPath(instance, pathStr, &p))) {
                bindings.push_back({act, p});
            }
        }
        XrInteractionProfileSuggestedBinding suggested{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggested.interactionProfile = profilePath;
        suggested.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
        suggested.suggestedBindings = bindings.data();
        xrSuggestInteractionProfileBindings(instance, &suggested);
    };

    suggestProfile("/interaction_profiles/oculus/touch_controller", {
        {poseAction, "/user/hand/left/input/aim/pose"},
        {poseAction, "/user/hand/right/input/aim/pose"},
        {gripPoseAction, "/user/hand/left/input/grip/pose"},
        {gripPoseAction, "/user/hand/right/input/grip/pose"},
        {triggerAction, "/user/hand/left/input/trigger/value"},
        {triggerAction, "/user/hand/right/input/trigger/value"},
        {gripAction, "/user/hand/left/input/squeeze/value"},
        {gripAction, "/user/hand/right/input/squeeze/value"},
        {thumbstickAction, "/user/hand/left/input/thumbstick"},
        {thumbstickAction, "/user/hand/right/input/thumbstick"},
        {primaryBtnAction, "/user/hand/left/input/x/click"},
        {primaryBtnAction, "/user/hand/right/input/a/click"},
        {secondaryBtnAction, "/user/hand/left/input/y/click"},
        {secondaryBtnAction, "/user/hand/right/input/b/click"},
        {thumbstickClickAction, "/user/hand/left/input/thumbstick/click"},
        {thumbstickClickAction, "/user/hand/right/input/thumbstick/click"},
        {menuBtnAction, "/user/hand/left/input/menu/click"},
        {hapticAction, "/user/hand/left/output/haptic"},
        {hapticAction, "/user/hand/right/output/haptic"},
    });

    suggestProfile("/interaction_profiles/valve/index_controller", {
        {poseAction, "/user/hand/left/input/aim/pose"},
        {poseAction, "/user/hand/right/input/aim/pose"},
        {gripPoseAction, "/user/hand/left/input/grip/pose"},
        {gripPoseAction, "/user/hand/right/input/grip/pose"},
        {triggerAction, "/user/hand/left/input/trigger/value"},
        {triggerAction, "/user/hand/right/input/trigger/value"},
        {gripAction, "/user/hand/left/input/squeeze/value"},
        {gripAction, "/user/hand/right/input/squeeze/value"},
        {thumbstickAction, "/user/hand/left/input/thumbstick"},
        {thumbstickAction, "/user/hand/right/input/thumbstick"},
        {primaryBtnAction, "/user/hand/left/input/a/click"},
        {primaryBtnAction, "/user/hand/right/input/a/click"},
        {secondaryBtnAction, "/user/hand/left/input/b/click"},
        {secondaryBtnAction, "/user/hand/right/input/b/click"},
        {thumbstickClickAction, "/user/hand/left/input/thumbstick/click"},
        {thumbstickClickAction, "/user/hand/right/input/thumbstick/click"},
        {menuBtnAction, "/user/hand/left/input/system/click"},
        {hapticAction, "/user/hand/left/output/haptic"},
        {hapticAction, "/user/hand/right/output/haptic"},
    });

    suggestProfile("/interaction_profiles/htc/vive_controller", {
        {poseAction, "/user/hand/left/input/aim/pose"},
        {poseAction, "/user/hand/right/input/aim/pose"},
        {gripPoseAction, "/user/hand/left/input/grip/pose"},
        {gripPoseAction, "/user/hand/right/input/grip/pose"},
        {triggerAction, "/user/hand/left/input/trigger/value"},
        {triggerAction, "/user/hand/right/input/trigger/value"},
        {gripAction, "/user/hand/left/input/squeeze/click"},
        {gripAction, "/user/hand/right/input/squeeze/click"},
        {thumbstickAction, "/user/hand/left/input/trackpad"},
        {thumbstickAction, "/user/hand/right/input/trackpad"},
        {thumbstickClickAction, "/user/hand/left/input/trackpad/click"},
        {thumbstickClickAction, "/user/hand/right/input/trackpad/click"},
        {menuBtnAction, "/user/hand/left/input/menu/click"},
        {primaryBtnAction, "/user/hand/right/input/menu/click"},
        {hapticAction, "/user/hand/left/output/haptic"},
        {hapticAction, "/user/hand/right/output/haptic"},
    });

    suggestProfile("/interaction_profiles/microsoft/motion_controller", {
        {poseAction, "/user/hand/left/input/aim/pose"},
        {poseAction, "/user/hand/right/input/aim/pose"},
        {gripPoseAction, "/user/hand/left/input/grip/pose"},
        {gripPoseAction, "/user/hand/right/input/grip/pose"},
        {triggerAction, "/user/hand/left/input/trigger/value"},
        {triggerAction, "/user/hand/right/input/trigger/value"},
        {gripAction, "/user/hand/left/input/squeeze/click"},
        {gripAction, "/user/hand/right/input/squeeze/click"},
        {thumbstickAction, "/user/hand/left/input/thumbstick"},
        {thumbstickAction, "/user/hand/right/input/thumbstick"},
        {thumbstickClickAction, "/user/hand/left/input/thumbstick/click"},
        {thumbstickClickAction, "/user/hand/right/input/thumbstick/click"},
        {menuBtnAction, "/user/hand/left/input/menu/click"},
        {primaryBtnAction, "/user/hand/right/input/menu/click"},
        {hapticAction, "/user/hand/left/output/haptic"},
        {hapticAction, "/user/hand/right/output/haptic"},
    });

    suggestProfile("/interaction_profiles/khr/simple_controller", {
        {poseAction, "/user/hand/left/input/aim/pose"},
        {poseAction, "/user/hand/right/input/aim/pose"},
        {gripPoseAction, "/user/hand/left/input/grip/pose"},
        {gripPoseAction, "/user/hand/right/input/grip/pose"},
        {triggerAction, "/user/hand/left/input/select/click"},
        {triggerAction, "/user/hand/right/input/select/click"},
        {menuBtnAction, "/user/hand/left/input/menu/click"},
        {menuBtnAction, "/user/hand/right/input/menu/click"},
        {hapticAction, "/user/hand/left/output/haptic"},
        {hapticAction, "/user/hand/right/output/haptic"},
    });

    for (uint32_t i = 0; i < 2; ++i) {
        XrActionSpaceCreateInfo asciSpace{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        asciSpace.action = poseAction;
        asciSpace.subactionPath = handPaths[i];
        asciSpace.poseInActionSpace = {{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
        if (!CheckXr(xrCreateActionSpace(session, &asciSpace, &handSpaces[i]), "xrCreateActionSpace(aim)")) {
            return false;
        }
        asciSpace.action = gripPoseAction;
        if (!CheckXr(xrCreateActionSpace(session, &asciSpace, &gripSpaces[i]), "xrCreateActionSpace(grip)")) {
            return false;
        }
    }

    XrSessionActionSetsAttachInfo attachInfo{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    return CheckXr(xrAttachSessionActionSets(session, &attachInfo), "xrAttachSessionActionSets");
}

void OpenXRBridge::Impl::QueryControllers(XrTime time, std::array<ControllerState, 2>& outControllers) {
    if (actionSet == XR_NULL_HANDLE || !sessionFocused) {
        return;
    }

    XrActiveActionSet activeSet{actionSet, XR_NULL_PATH};
    XrActionsSyncInfo syncInfo{XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeSet;
    if (XR_FAILED(xrSyncActions(session, &syncInfo))) {
        return;
    }

    for (uint32_t i = 0; i < 2; ++i) {
        ControllerState& cs = outControllers[i];
        XrSpaceVelocity vel{XR_TYPE_SPACE_VELOCITY};
        XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION, &vel};
        if (XR_SUCCEEDED(xrLocateSpace(handSpaces[i], appSpace, time, &loc))) {
            const bool posValid = (loc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
            const bool oriValid = (loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0;
            cs.pose = ToPose6DoF(loc.pose, posValid && oriValid);
            if (vel.velocityFlags & XR_SPACE_VELOCITY_LINEAR_VALID_BIT) {
                cs.linearVel = {vel.linearVelocity.x, vel.linearVelocity.y, vel.linearVelocity.z};
            }
            if (vel.velocityFlags & XR_SPACE_VELOCITY_ANGULAR_VALID_BIT) {
                cs.angularVel = {vel.angularVelocity.x, vel.angularVelocity.y, vel.angularVelocity.z};
            }
        }
        XrSpaceLocation gripLoc{XR_TYPE_SPACE_LOCATION};
        if (gripSpaces[i] != XR_NULL_HANDLE &&
            XR_SUCCEEDED(xrLocateSpace(gripSpaces[i], appSpace, time, &gripLoc))) {
            const bool gPosValid = (gripLoc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
            const bool gOriValid = (gripLoc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0;
            cs.gripPose = ToPose6DoF(gripLoc.pose, gPosValid && gOriValid);
        } else {
            cs.gripPose = cs.pose;
        }

        auto getFloat = [&](XrAction act) -> float {
            XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
            gi.action = act;
            gi.subactionPath = handPaths[i];
            XrActionStateFloat state{XR_TYPE_ACTION_STATE_FLOAT};
            if (XR_SUCCEEDED(xrGetActionStateFloat(session, &gi, &state)) && state.isActive) {
                return state.currentState;
            }
            return 0.0f;
        };

        auto getBool = [&](XrAction act) -> bool {
            XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
            gi.action = act;
            gi.subactionPath = handPaths[i];
            XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
            if (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &state)) && state.isActive) {
                return state.currentState != XR_FALSE;
            }
            return false;
        };

        cs.trigger = getFloat(triggerAction);
        cs.grip = getFloat(gripAction);
        cs.primaryBtn = getBool(primaryBtnAction);
        cs.secondaryBtn = getBool(secondaryBtnAction);
        cs.thumbstickClick = getBool(thumbstickClickAction);
        cs.menuBtn = getBool(menuBtnAction);

        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = thumbstickAction;
        gi.subactionPath = handPaths[i];
        XrActionStateVector2f vecState{XR_TYPE_ACTION_STATE_VECTOR2F};
        if (XR_SUCCEEDED(xrGetActionStateVector2f(session, &gi, &vecState)) && vecState.isActive) {
            cs.thumbstickX = vecState.currentState.x;
            cs.thumbstickY = vecState.currentState.y;
        }
    }

    FlushPendingHapticsLocked();
}

void OpenXRBridge::Impl::ApplyHapticLocked(uint32_t handIdx, bool stopOnly, float amplitude, float durationSec, float frequencyHz) {
    if (!initialized || !sessionFocused || session == XR_NULL_HANDLE ||
        hapticAction == XR_NULL_HANDLE || handIdx >= 2u) {
        return;
    }

    XrHapticActionInfo hai{XR_TYPE_HAPTIC_ACTION_INFO};
    hai.action = hapticAction;
    hai.subactionPath = handPaths[handIdx];

    if (stopOnly) {
        xrStopHapticFeedback(session, &hai);
        return;
    }

    XrHapticVibration vib{XR_TYPE_HAPTIC_VIBRATION};
    vib.amplitude = amplitude;
    vib.duration = static_cast<XrDuration>(static_cast<double>(durationSec) * 1e9);
    vib.frequency = (frequencyHz > 0.0f) ? frequencyHz : XR_FREQUENCY_UNSPECIFIED;

    const XrResult res = xrApplyHapticFeedback(
        session, &hai, reinterpret_cast<const XrHapticBaseHeader*>(&vib));
    if (XR_FAILED(res)) {
        if (hapticErrLogCount < 3u) {
            ++hapticErrLogCount;
            LogError("[tid=%lu] OpenXR xrApplyHapticFeedback(hand=%u) failed (XrResult=%d)",
                     GetCurrentThreadId(), handIdx, static_cast<int>(res));
        }
    } else if (hapticLogCount < 3u) {
        ++hapticLogCount;
        LogInfo("[tid=%lu] OpenXR haptic pulse #%u applied (hand=%u, amp=%.2f, dur=%.3fs, freq=%.1fHz)",
                GetCurrentThreadId(), hapticLogCount, handIdx, amplitude, durationSec, frequencyHz);
    }
}

void OpenXRBridge::Impl::FlushPendingHapticsLocked() {
    std::array<PendingHaptic, 2> snapshot{};
    {
        std::lock_guard<std::mutex> hLock(hapticMutex);
        snapshot = pendingHaptics;
        pendingHaptics = {};
    }
    for (uint32_t i = 0; i < 2u; ++i) {
        if (snapshot[i].pending) {
            ApplyHapticLocked(i, snapshot[i].stopOnly,
                              snapshot[i].amplitude, snapshot[i].durationSec, snapshot[i].frequencyHz);
        }
    }
}

#endif // TDVR_HAS_OPENXR

bool OpenXRBridge::ProbeRuntimeAvailable() {
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    uint32_t extCount = 0;
    if (XR_FAILED(xrEnumerateInstanceExtensionProperties(nullptr, 0, &extCount, nullptr)) || extCount == 0) {
        return false;
    }
    std::vector<XrExtensionProperties> exts(extCount, {XR_TYPE_EXTENSION_PROPERTIES});
    if (XR_FAILED(xrEnumerateInstanceExtensionProperties(nullptr, extCount, &extCount, exts.data()))) {
        return false;
    }
    bool hasD3D12 = false;
    for (const auto& ext : exts) {
        if (std::strcmp(ext.extensionName, XR_KHR_D3D12_ENABLE_EXTENSION_NAME) == 0) {
            hasD3D12 = true;
            break;
        }
    }
    if (!hasD3D12) {
        return false;
    }

    const char* enabledExts[] = {XR_KHR_D3D12_ENABLE_EXTENSION_NAME};
    XrInstanceCreateInfo ici{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(ici.applicationInfo.applicationName, "tearVRdown-multiplayer Probe", XR_MAX_APPLICATION_NAME_SIZE - 1);
    ici.applicationInfo.applicationVersion = 1;
    std::strncpy(ici.applicationInfo.engineName, "Teardown", XR_MAX_ENGINE_NAME_SIZE - 1);
    ici.applicationInfo.engineVersion = 2;
    ici.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    ici.enabledExtensionCount = 1;
    ici.enabledExtensionNames = enabledExts;

    XrInstance tmpInst = XR_NULL_HANDLE;
    if (XR_FAILED(xrCreateInstance(&ici, &tmpInst)) || tmpInst == XR_NULL_HANDLE) {
        return false;
    }
    XrSystemGetInfo sgi{XR_TYPE_SYSTEM_GET_INFO};
    sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XrSystemId tmpSys = XR_NULL_SYSTEM_ID;
    const bool hasHmd = XR_SUCCEEDED(xrGetSystem(tmpInst, &sgi, &tmpSys)) && (tmpSys != XR_NULL_SYSTEM_ID);
    xrDestroyInstance(tmpInst);
    return hasHmd;
#else
    return false;
#endif
}

bool OpenXRBridge::Initialize(ID3D12Device* device, ID3D12CommandQueue* queue) {
    if (!impl_) {
        impl_ = new Impl();
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->initialized) {
        return true;
    }

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!device || !queue) {
        LogError("OpenXRBridge::Initialize requires valid D3D12Device and D3D12CommandQueue");
        return false;
    }
    if (!impl_->CreateInstance() ||
        !impl_->InitializeSystemAndSession(device, queue) ||
        !impl_->CreateSwapchains() ||
        !impl_->CreateActions()) {
        if (!impl_->initErrorLogged) {
            impl_->initErrorLogged = true;
            LogError("OpenXR initialization failed; will auto-retry when headset/runtime becomes available");
        }
        impl_->DestroyResources();
        return false;
    }
    impl_->initialized = true;
    impl_->hmdStandby = false;
    impl_->needsReconnect = false;
    impl_->consecutiveStallFrames = 0;
    impl_->consecutiveSwapTimeouts = 0;
    impl_->lastWaitFrameMs = 0.0f;
    QueryPerformanceFrequency(&impl_->qpcFreq);
    impl_->initErrorLogged = false;
    impl_->frameLogCount = 0;
    LogInfo("OpenXRBridge initialized (%ux%u per eye, format=%d)",
            impl_->config.eyeWidth, impl_->config.eyeHeight, static_cast<int>(impl_->eyeFormat));
    return true;
#else
    (void)device;
    (void)queue;
    impl_->initialized = true;
    impl_->sessionRunning = false;
    impl_->sessionFocused = false;
    impl_->activeExtentW = impl_->config.eyeWidth;
    impl_->activeExtentH = impl_->config.eyeHeight;
    LogInfo("OpenXRBridge compiled without OpenXR SDK (TDVR_HAS_OPENXR=0); running in pass-through stub mode");
    return true;
#endif
}

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
void OpenXRBridge::Impl::DestroyResources() {
    for (auto& sc : eyeSwapchains) {
        if (sc.handle != XR_NULL_HANDLE) {
            xrDestroySwapchain(sc.handle);
            sc.handle = XR_NULL_HANDLE;
        }
        sc.images.clear();
        sc.imageAcquired = false;
    }
    if (quadSwapchain.handle != XR_NULL_HANDLE) {
        xrDestroySwapchain(quadSwapchain.handle);
        quadSwapchain.handle = XR_NULL_HANDLE;
    }
    quadSwapchain.images.clear();
    quadSwapchain.imageAcquired = false;
    for (auto& hs : handSpaces) {
        if (hs != XR_NULL_HANDLE) {
            xrDestroySpace(hs);
            hs = XR_NULL_HANDLE;
        }
    }
    for (auto& gs : gripSpaces) {
        if (gs != XR_NULL_HANDLE) {
            xrDestroySpace(gs);
            gs = XR_NULL_HANDLE;
        }
    }
    if (actionSet != XR_NULL_HANDLE) {
        xrDestroyActionSet(actionSet);
        actionSet = XR_NULL_HANDLE;
    }
    if (appSpace != XR_NULL_HANDLE) {
        xrDestroySpace(appSpace);
        appSpace = XR_NULL_HANDLE;
    }
    if (viewSpace != XR_NULL_HANDLE) {
        xrDestroySpace(viewSpace);
        viewSpace = XR_NULL_HANDLE;
    }
    if (session != XR_NULL_HANDLE) {
        xrDestroySession(session);
        session = XR_NULL_HANDLE;
    }
    if (instance != XR_NULL_HANDLE) {
        xrDestroyInstance(instance);
        instance = XR_NULL_HANDLE;
    }
    pfnGetD3D12Reqs = nullptr;
    systemId = XR_NULL_SYSTEM_ID;
    frameBegun = false;
    activeExtentW = 0;
    activeExtentH = 0;
    hapticAction = XR_NULL_HANDLE;
    {
        std::lock_guard<std::mutex> hLock(hapticMutex);
        pendingHaptics = {};
    }
    hapticLogCount = 0;
    hapticErrLogCount = 0;
}
#endif

void OpenXRBridge::Shutdown() {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!IsProcessTerminating()) {
        impl_->DestroyResources();
    }
#endif
    impl_->initialized = false;
    impl_->sessionRunning = false;
    impl_->sessionFocused = false;
    impl_->hmdStandby = false;
    impl_->needsReconnect = false;
    impl_->consecutiveStallFrames = 0;
    impl_->consecutiveSwapTimeouts = 0;
    impl_->lastWaitFrameMs = 0.0f;
    impl_->activeExtentW = 0;
    impl_->activeExtentH = 0;
}

bool OpenXRBridge::IsInitialized() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->initialized;
}

bool OpenXRBridge::IsSessionRunning() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->sessionRunning;
}

bool OpenXRBridge::IsSessionFocused() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->sessionFocused && !impl_->hmdStandby;
}

bool OpenXRBridge::IsStandby() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->hmdStandby;
}

bool OpenXRBridge::NeedsReconnect() const {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->needsReconnect;
}

void OpenXRBridge::WakeFromStandby() {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->hmdStandby) {
        LogInfo("[tid=%lu] OpenXR waking from HMD standby", GetCurrentThreadId());
        impl_->hmdStandby = false;
        impl_->consecutiveStallFrames = 0;
        impl_->consecutiveSwapTimeouts = 0;
    }
}

float OpenXRBridge::GetLastWaitFrameMs() const {
    if (!impl_) return 0.0f;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->lastWaitFrameMs;
}

OpenXRConfig OpenXRBridge::GetConfig() const {
    if (!impl_) return OpenXRConfig{};
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->config;
}

DXGI_FORMAT OpenXRBridge::GetEyeSwapchainFormat() const {
    if (!impl_) return DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->eyeFormat;
}

DXGI_FORMAT OpenXRBridge::GetQuadSwapchainFormat() const {
    if (!impl_) return DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->quadFormat;
}

bool OpenXRBridge::PollEvents() {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!impl_->initialized || impl_->instance == XR_NULL_HANDLE) {
        return false;
    }
    XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
    XrResult pollRes = XR_SUCCESS;
    while ((pollRes = xrPollEvent(impl_->instance, &event)) == XR_SUCCESS) {
        if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            const auto* ssc = reinterpret_cast<const XrEventDataSessionStateChanged*>(&event);
            impl_->sessionState = ssc->state;
            LogInfo("[tid=%lu] OpenXR session state -> %s (%d)",
                    GetCurrentThreadId(), XrSessionStateName(ssc->state), static_cast<int>(ssc->state));
            switch (ssc->state) {
                case XR_SESSION_STATE_READY: {
                    XrSessionBeginInfo sbi{XR_TYPE_SESSION_BEGIN_INFO};
                    sbi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                    if (CheckXr(xrBeginSession(impl_->session, &sbi), "xrBeginSession")) {
                        impl_->sessionRunning = true;
                        impl_->hmdStandby = false;
                        impl_->consecutiveStallFrames = 0;
                        impl_->consecutiveSwapTimeouts = 0;
                        LogInfo("[tid=%lu] OpenXR xrBeginSession succeeded", GetCurrentThreadId());
                    }
                    break;
                }
                case XR_SESSION_STATE_SYNCHRONIZED:
                case XR_SESSION_STATE_VISIBLE:
                    impl_->sessionFocused = false;
                    break;
                case XR_SESSION_STATE_FOCUSED:
                    impl_->sessionFocused = true;
                    if (impl_->hmdStandby) {
                        LogInfo("[tid=%lu] OpenXR HMD woke (FOCUSED); resuming VR rendering", GetCurrentThreadId());
                        impl_->hmdStandby = false;
                        impl_->consecutiveStallFrames = 0;
                        impl_->consecutiveSwapTimeouts = 0;
                    }
                    break;
                case XR_SESSION_STATE_STOPPING:
                    impl_->sessionFocused = false;
                    impl_->sessionRunning = false;
                    impl_->hmdStandby = false;
                    impl_->consecutiveStallFrames = 0;
                    impl_->consecutiveSwapTimeouts = 0;
                    CheckXr(xrEndSession(impl_->session), "xrEndSession");
                    break;
                case XR_SESSION_STATE_EXITING:
                case XR_SESSION_STATE_LOSS_PENDING:
                    impl_->sessionFocused = false;
                    impl_->sessionRunning = false;
                    impl_->hmdStandby = false;
                    impl_->needsReconnect = true;
                    return false;
                default:
                    break;
            }
        } else if (event.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
            LogInfo("[tid=%lu] OpenXR instance loss pending; scheduling reconnect", GetCurrentThreadId());
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
            return false;
        }
        event = {XR_TYPE_EVENT_DATA_BUFFER};
    }
    if (pollRes != XR_EVENT_UNAVAILABLE && XR_FAILED(pollRes)) {
        LogError("[tid=%lu] xrPollEvent failed (XrResult=%d); scheduling reconnect",
                 GetCurrentThreadId(), static_cast<int>(pollRes));
        impl_->sessionFocused = false;
        impl_->sessionRunning = false;
        impl_->hmdStandby = false;
        impl_->needsReconnect = true;
        return false;
    }
    return true;
#else
    return true;
#endif
}

bool OpenXRBridge::BeginFrame(OpenXRFrameData& outFrame) {
    outFrame = OpenXRFrameData{};
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!impl_->initialized || !impl_->sessionRunning || impl_->hmdStandby) {
        impl_->lastWaitFrameMs = 0.0f;
        return false;
    }

    LARGE_INTEGER t0{}, t1{};
    QueryPerformanceCounter(&t0);
    XrFrameWaitInfo waitInfo{XR_TYPE_FRAME_WAIT_INFO};
    XrFrameState frameState{XR_TYPE_FRAME_STATE};
    const XrResult waitRes = xrWaitFrame(impl_->session, &waitInfo, &frameState);
    QueryPerformanceCounter(&t1);
    const float waitMs = (impl_->qpcFreq.QuadPart > 0)
        ? (static_cast<float>(t1.QuadPart - t0.QuadPart) * 1000.0f / static_cast<float>(impl_->qpcFreq.QuadPart))
        : 0.0f;
    impl_->lastWaitFrameMs = waitMs;
    if (!CheckXr(waitRes, "xrWaitFrame")) {
        if (IsFatalXrResult(waitRes)) {
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
        }
        return false;
    }

    XrFrameBeginInfo beginInfo{XR_TYPE_FRAME_BEGIN_INFO};
    const XrResult beginRes = xrBeginFrame(impl_->session, &beginInfo);
    if (!CheckXr(beginRes, "xrBeginFrame")) {
        if (IsFatalXrResult(beginRes)) {
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
        }
        return false;
    }

    impl_->frameBegun = true;
    impl_->lastPredictedTime = frameState.predictedDisplayTime;
    outFrame.predictedDisplayTimeNs = frameState.predictedDisplayTime;
    outFrame.predictedDisplayPeriodNs = frameState.predictedDisplayPeriod;
    outFrame.shouldRender = (frameState.shouldRender != XR_FALSE);

    XrViewLocateInfo vli{XR_TYPE_VIEW_LOCATE_INFO};
    vli.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    vli.displayTime = frameState.predictedDisplayTime;
    vli.space = impl_->appSpace;

    XrViewState viewState{XR_TYPE_VIEW_STATE};
    uint32_t viewCount = 0;
    if (XR_SUCCEEDED(xrLocateViews(impl_->session, &vli, &viewState, 2, &viewCount, impl_->views.data())) &&
        viewCount == 2) {
        const bool validPose =
            (viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0 &&
            (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0;
        outFrame.viewsLocated = validPose;

        for (uint32_t eye = 0; eye < 2; ++eye) {
            outFrame.eyes[eye].pose = ToPose6DoF(impl_->views[eye].pose, validPose);
            outFrame.eyes[eye].fov = ToEyeFov(impl_->views[eye].fov);
            outFrame.eyes[eye].width = impl_->eyeSwapchains[eye].width;
            outFrame.eyes[eye].height = impl_->eyeSwapchains[eye].height;
        }

        outFrame.centerEyePose = ComputeCenterEyePose(
            outFrame.eyes[0].pose, outFrame.eyes[1].pose, impl_->config.ipdMeters);

        // Compute single-eye vertical FOV & expanded HORIZONTAL FOV for Teardown's SetCameraTransform(tf, fov)
        // (Teardown's SetCameraTransform fov parameter is horizontal FOV in degrees, natively supported up to 120 deg.)
        const float tanUp = std::tan(outFrame.eyes[0].fov.angleUp);
        const float tanDown = std::tan(-outFrame.eyes[0].fov.angleDown);
        const float vFovRad = std::atan(tanUp) + std::atan(tanDown);

        const float eyeTanX = 0.5f * (std::tan(outFrame.eyes[0].fov.angleRight) - std::tan(outFrame.eyes[0].fov.angleLeft));
        const float eyeTanY = 0.5f * (tanUp + tanDown);
        // Target horizontal tan covering full vertical headset FOV on 16:9 (SetCameraFov supports 10..170 deg)
        const float targetHalfTanX = std::max(eyeTanX * kExpandedFovMultiplier, eyeTanY * 1.82f);
        const float expHFovDeg = std::clamp(2.0f * std::atan(targetHalfTanX) * kRadToDeg, 100.0f, 145.0f);

        impl_->config.singleEyeVFovDeg = vFovRad * kRadToDeg;
        impl_->config.expandedVFovDeg = expHFovDeg;
        impl_->config.fovScale = kExpandedFovMultiplier;
        const float asymPitchDeg = 0.5f * (outFrame.eyes[0].fov.angleUp + outFrame.eyes[0].fov.angleDown) * kRadToDeg;
        impl_->config.verticalPitchBiasDeg = std::isfinite(asymPitchDeg)
            ? std::clamp(asymPitchDeg, -12.0f, 12.0f)
            : 0.0f;
    }

    // Detect powered-off / disconnected HMD where SteamVR keeps sessionRunning=true but stalls xrWaitFrame
    // at ~400-500ms/frame (causing 2 FPS on desktop monitor). Drop to zero-overhead flat-screen standby.
    const bool frameStalled =
        (waitMs >= kWaitFrameStallAnyMs) ||
        (waitMs >= kWaitFrameStallUnfocusedMs &&
         (!impl_->sessionFocused || !outFrame.shouldRender || !outFrame.viewsLocated));
    if (frameStalled) {
        ++impl_->consecutiveStallFrames;
        if (impl_->consecutiveStallFrames >= kStallFramesToStandby) {
            LogInfo("[tid=%lu] OpenXR HMD appears powered off/asleep (xrWaitFrame=%.0fms, focused=%d, render=%d, located=%d); "
                    "entering zero-overhead flat-screen standby (auto-resumes on headset wake or Ctrl+Shift+V)",
                    GetCurrentThreadId(), waitMs,
                    impl_->sessionFocused ? 1 : 0,
                    outFrame.shouldRender ? 1 : 0,
                    outFrame.viewsLocated ? 1 : 0);
            XrFrameEndInfo emptyEnd{XR_TYPE_FRAME_END_INFO};
            emptyEnd.displayTime = frameState.predictedDisplayTime;
            emptyEnd.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
            emptyEnd.layerCount = 0;
            emptyEnd.layers = nullptr;
            xrEndFrame(impl_->session, &emptyEnd);
            impl_->frameBegun = false;
            impl_->hmdStandby = true;
            impl_->sessionFocused = false;
            impl_->consecutiveStallFrames = 0;
            return false;
        }
    } else {
        impl_->consecutiveStallFrames = 0;
    }

    impl_->QueryControllers(frameState.predictedDisplayTime, outFrame.controllers);
    if (impl_->frameLogCount < 5) {
        LogInfo("[tid=%lu] OpenXR BeginFrame #%u (shouldRender=%d, viewsLocated=%d, time=%lld)",
                GetCurrentThreadId(), impl_->frameLogCount,
                outFrame.shouldRender ? 1 : 0, outFrame.viewsLocated ? 1 : 0,
                static_cast<long long>(outFrame.predictedDisplayTimeNs));
    }
    return true;
#else
    return false;
#endif
}

bool OpenXRBridge::RefreshLatePoses(OpenXRFrameData& inOutFrame) {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!impl_->initialized || !impl_->sessionRunning || !impl_->frameBegun) {
        return false;
    }

    // Late Latching: re-query views right before GPU depth reprojection & stereo hands draw
    XrViewLocateInfo vli{XR_TYPE_VIEW_LOCATE_INFO};
    vli.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    vli.displayTime = impl_->lastPredictedTime;
    vli.space = impl_->appSpace;

    XrViewState viewState{XR_TYPE_VIEW_STATE};
    uint32_t viewCount = 0;
    if (XR_SUCCEEDED(xrLocateViews(impl_->session, &vli, &viewState, 2, &viewCount, impl_->views.data())) &&
        viewCount == 2) {
        const bool validPose =
            (viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0 &&
            (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0;
        inOutFrame.viewsLocated = validPose;
        for (uint32_t eye = 0; eye < 2; ++eye) {
            inOutFrame.eyes[eye].pose = ToPose6DoF(impl_->views[eye].pose, validPose);
            inOutFrame.eyes[eye].fov = ToEyeFov(impl_->views[eye].fov);
        }
        inOutFrame.centerEyePose = ComputeCenterEyePose(
            inOutFrame.eyes[0].pose, inOutFrame.eyes[1].pose, impl_->config.ipdMeters);
    }

    impl_->QueryControllers(impl_->lastPredictedTime, inOutFrame.controllers);
    return true;
#else
    (void)inOutFrame;
    return false;
#endif
}

bool OpenXRBridge::AcquireEyeImage(uint32_t eyeIndex, ID3D12Resource** outTexture, uint32_t& outImageIndex) {
    if (!impl_ || eyeIndex >= 2 || !outTexture) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    auto& sc = impl_->eyeSwapchains[eyeIndex];
    if (sc.handle == XR_NULL_HANDLE || sc.imageAcquired) return false;

    XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
    const XrResult acqRes = xrAcquireSwapchainImage(sc.handle, &ai, &outImageIndex);
    if (XR_FAILED(acqRes)) {
        LogError("[tid=%lu] xrAcquireSwapchainImage(eye=%u) failed (XrResult=%d)",
                 GetCurrentThreadId(), eyeIndex, static_cast<int>(acqRes));
        if (IsFatalXrResult(acqRes)) {
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
        }
        return false;
    }
    XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wi.timeout = kSwapchainWaitTimeoutNs;
    const XrResult waitRes = xrWaitSwapchainImage(sc.handle, &wi);
    if (waitRes != XR_SUCCESS) {
        LogError("[tid=%lu] xrWaitSwapchainImage(eye=%u) %s (XrResult=%d)",
                 GetCurrentThreadId(), eyeIndex,
                 (waitRes == XR_TIMEOUT_EXPIRED) ? "timed out" : "failed",
                 static_cast<int>(waitRes));
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(sc.handle, &ri);
        if (IsFatalXrResult(waitRes)) {
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
        } else if (waitRes == XR_TIMEOUT_EXPIRED) {
            ++impl_->consecutiveSwapTimeouts;
            if (impl_->consecutiveSwapTimeouts >= kSwapTimeoutsToStandby) {
                LogInfo("[tid=%lu] OpenXR eye swapchain timed out %u times; entering flat-screen standby",
                        GetCurrentThreadId(), impl_->consecutiveSwapTimeouts);
                impl_->hmdStandby = true;
                impl_->sessionFocused = false;
                impl_->consecutiveSwapTimeouts = 0;
            }
        }
        return false;
    }
    impl_->consecutiveSwapTimeouts = 0;
    sc.imageAcquired = true;
    *outTexture = sc.images[outImageIndex].texture;
    if (impl_->frameLogCount < 5) {
        LogInfo("[tid=%lu] OpenXR AcquireEyeImage #%u (eye=%u, imgIdx=%u)",
                GetCurrentThreadId(), impl_->frameLogCount, eyeIndex, outImageIndex);
    }
    return true;
#else
    (void)outTexture;
    outImageIndex = 0;
    return false;
#endif
}

void OpenXRBridge::ReleaseEyeImage(uint32_t eyeIndex) {
    if (!impl_ || eyeIndex >= 2) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    auto& sc = impl_->eyeSwapchains[eyeIndex];
    if (sc.handle != XR_NULL_HANDLE && sc.imageAcquired) {
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(sc.handle, &ri);
        sc.imageAcquired = false;
    }
#endif
}

void OpenXRBridge::SetEyeRenderExtent(uint32_t width, uint32_t height) {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    uint32_t maxW = impl_->config.eyeWidth;
    uint32_t maxH = impl_->config.eyeHeight;
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (impl_->eyeSwapchains[0].width > 0 && impl_->eyeSwapchains[0].height > 0) {
        maxW = impl_->eyeSwapchains[0].width;
        maxH = impl_->eyeSwapchains[0].height;
    }
#endif
    auto clampAlign8 = [](uint32_t v, uint32_t maxVal) -> uint32_t {
        if (maxVal == 0) return 0;
        const uint32_t minVal = std::min<uint32_t>(64u, maxVal);
        const uint32_t clamped = std::clamp(v, minVal, maxVal);
        uint32_t rounded = ((clamped + 4u) / 8u) * 8u;
        if (rounded > maxVal) {
            rounded = (maxVal >= 8u) ? (maxVal & ~7u) : maxVal;
        }
        if (rounded < minVal) {
            rounded = minVal;
        }
        return rounded;
    };
    impl_->activeExtentW = clampAlign8(width, maxW);
    impl_->activeExtentH = clampAlign8(height, maxH);
}

void OpenXRBridge::GetEyeRenderExtent(uint32_t& outW, uint32_t& outH) const {
    if (!impl_) {
        outW = 0;
        outH = 0;
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    outW = (impl_->activeExtentW > 0) ? impl_->activeExtentW : impl_->config.eyeWidth;
    outH = (impl_->activeExtentH > 0) ? impl_->activeExtentH : impl_->config.eyeHeight;
}

bool OpenXRBridge::EnsureQuadSwapchainSize(uint32_t width, uint32_t height) {
    if (!impl_) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!impl_->initialized) return false;
    return impl_->RecreateQuadSwapchain(width, height);
#else
    (void)width;
    (void)height;
    return false;
#endif
}

bool OpenXRBridge::AcquireQuadImage(ID3D12Resource** outTexture, uint32_t& outImageIndex) {
    if (!impl_ || !outTexture) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    auto& sc = impl_->quadSwapchain;
    if (sc.handle == XR_NULL_HANDLE || sc.imageAcquired) return false;

    XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
    const XrResult acqRes = xrAcquireSwapchainImage(sc.handle, &ai, &outImageIndex);
    if (XR_FAILED(acqRes)) {
        LogError("[tid=%lu] xrAcquireSwapchainImage(quad) failed (XrResult=%d)",
                 GetCurrentThreadId(), static_cast<int>(acqRes));
        return false;
    }
    XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wi.timeout = kSwapchainWaitTimeoutNs;
    const XrResult waitRes = xrWaitSwapchainImage(sc.handle, &wi);
    if (waitRes != XR_SUCCESS) {
        LogError("[tid=%lu] xrWaitSwapchainImage(quad) %s (XrResult=%d)",
                 GetCurrentThreadId(),
                 (waitRes == XR_TIMEOUT_EXPIRED) ? "timed out" : "failed",
                 static_cast<int>(waitRes));
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(sc.handle, &ri);
        return false;
    }
    sc.imageAcquired = true;
    *outTexture = sc.images[outImageIndex].texture;
    return true;
#else
    (void)outTexture;
    outImageIndex = 0;
    return false;
#endif
}

void OpenXRBridge::ReleaseQuadImage() {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    auto& sc = impl_->quadSwapchain;
    if (sc.handle != XR_NULL_HANDLE && sc.imageAcquired) {
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(sc.handle, &ri);
        sc.imageAcquired = false;
    }
#endif
}

void OpenXRBridge::EndFrame(const OpenXRFrameData& frameData, bool submittedStereoLayers, bool submitQuadLayer) {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    if (!impl_->frameBegun) return;

    std::array<XrCompositionLayerProjectionView, 2> projViews{};
    XrCompositionLayerProjection projLayer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    projLayer.space = impl_->appSpace;
    projLayer.viewCount = 2;
    projLayer.views = projViews.data();

    XrCompositionLayerQuad quadLayer{XR_TYPE_COMPOSITION_LAYER_QUAD};
    std::vector<const XrCompositionLayerBaseHeader*> layers;

    if (submittedStereoLayers && frameData.shouldRender && frameData.viewsLocated) {
        for (uint32_t eye = 0; eye < 2; ++eye) {
            const uint32_t scW = impl_->eyeSwapchains[eye].width;
            const uint32_t scH = impl_->eyeSwapchains[eye].height;
            const uint32_t extW = (impl_->activeExtentW > 0) ? std::min(impl_->activeExtentW, scW) : scW;
            const uint32_t extH = (impl_->activeExtentH > 0) ? std::min(impl_->activeExtentH, scH) : scH;
            projViews[eye].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
            projViews[eye].pose = impl_->views[eye].pose;
            projViews[eye].fov = impl_->views[eye].fov;
            projViews[eye].subImage.swapchain = impl_->eyeSwapchains[eye].handle;
            projViews[eye].subImage.imageRect.offset = {0, 0};
            projViews[eye].subImage.imageRect.extent = {
                static_cast<int32_t>(extW),
                static_cast<int32_t>(extH)
            };
            projViews[eye].subImage.imageArrayIndex = 0;
        }
        layers.push_back(reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projLayer));

        if (submitQuadLayer && impl_->quadSwapchain.handle != XR_NULL_HANDLE &&
            impl_->quadSwapchain.width > 0 && impl_->quadSwapchain.height > 0) {
            const float quadAspect = std::clamp(
                static_cast<float>(impl_->quadSwapchain.width) /
                static_cast<float>(impl_->quadSwapchain.height),
                0.5f, 4.0f);
            quadLayer.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT |
                                   XR_COMPOSITION_LAYER_UNPREMULTIPLIED_ALPHA_BIT;
            quadLayer.space = impl_->viewSpace;
            quadLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
            quadLayer.subImage.swapchain = impl_->quadSwapchain.handle;
            quadLayer.subImage.imageRect.offset = {0, 0};
            quadLayer.subImage.imageRect.extent = {
                static_cast<int32_t>(impl_->quadSwapchain.width),
                static_cast<int32_t>(impl_->quadSwapchain.height)
            };
            quadLayer.pose = {{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.75f}};
            quadLayer.size = {1.55f, 1.55f / quadAspect};
            layers.push_back(reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quadLayer));
        }
    }

    XrFrameEndInfo endInfo{XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = frameData.predictedDisplayTimeNs;
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    endInfo.layerCount = static_cast<uint32_t>(layers.size());
    endInfo.layers = layers.empty() ? nullptr : layers.data();
    const XrResult endRes = xrEndFrame(impl_->session, &endInfo);
    if (XR_FAILED(endRes)) {
        LogError("[tid=%lu] xrEndFrame failed (XrResult=%d)", GetCurrentThreadId(), static_cast<int>(endRes));
        if (IsFatalXrResult(endRes)) {
            impl_->sessionFocused = false;
            impl_->sessionRunning = false;
            impl_->hmdStandby = false;
            impl_->needsReconnect = true;
        }
    } else if (impl_->frameLogCount < 5) {
        LogInfo("[tid=%lu] OpenXR EndFrame #%u (layers=%u)",
                GetCurrentThreadId(), impl_->frameLogCount, endInfo.layerCount);
        ++impl_->frameLogCount;
    }
    impl_->frameBegun = false;
#else
    (void)frameData;
    (void)submittedStereoLayers;
    (void)submitQuadLayer;
#endif
}

void OpenXRBridge::QueueHapticPulse(int handIndex, float amplitude, float durationSec, float frequencyHz) {
    if (!impl_) return;
    const bool doLeft = (handIndex == 0 || handIndex == 2 || handIndex == -1);
    const bool doRight = (handIndex == 1 || handIndex == 2 || handIndex == -1);
    if (!doLeft && !doRight) return;

#if defined(TDVR_HAS_OPENXR) && TDVR_HAS_OPENXR
    const float safeAmp = std::isfinite(amplitude) ? std::clamp(amplitude, 0.0f, 1.0f) : 0.0f;
    const bool stopOnly = (safeAmp <= 0.001f);
    const float safeDur = std::isfinite(durationSec) ? std::clamp(durationSec, 0.005f, 0.5f) : 0.05f;
    const float safeFreq = (std::isfinite(frequencyHz) && frequencyHz > 0.0f)
        ? std::clamp(frequencyHz, 1.0f, 320.0f)
        : 0.0f;

    // Non-blocking fast path: apply immediately if session mutex is free (never stall Lua on xrWaitFrame).
    std::unique_lock<std::mutex> lock(impl_->mutex, std::try_to_lock);
    if (lock.owns_lock()) {
        if (doLeft) {
            impl_->ApplyHapticLocked(0u, stopOnly, safeAmp, safeDur, safeFreq);
        }
        if (doRight) {
            impl_->ApplyHapticLocked(1u, stopOnly, safeAmp, safeDur, safeFreq);
        }
        return;
    }

    // Session mutex busy (e.g. xrWaitFrame sleeping): queue for immediate flush after xrSyncActions.
    std::lock_guard<std::mutex> hLock(impl_->hapticMutex);
    auto enqueueHand = [&](uint32_t idx) {
        auto& slot = impl_->pendingHaptics[idx];
        if (!slot.pending || stopOnly || safeAmp >= slot.amplitude) {
            slot.pending = true;
            slot.stopOnly = stopOnly;
            slot.amplitude = safeAmp;
            slot.durationSec = safeDur;
            slot.frequencyHz = safeFreq;
        }
    };
    if (doLeft) enqueueHand(0u);
    if (doRight) enqueueHand(1u);
#else
    (void)amplitude;
    (void)durationSec;
    (void)frequencyHz;
#endif
}

} // namespace tdvr
