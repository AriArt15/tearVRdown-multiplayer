#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>
#include <dxgi1_6.h>

#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <share.h>
#include <string>

#include "vr_types.h"
#include "d3d12_hook.h"
#include "lua_bridge.h"

namespace tdvr {

namespace {
std::mutex g_logMutex;
FILE* g_logFile = nullptr;

void WriteLogLine(const char* level, const char* fmt, va_list args) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    char buffer[2048]{};
    vsnprintf_s(buffer, sizeof(buffer), _TRUNCATE, fmt, args);

    OutputDebugStringA("[TDVR][");
    OutputDebugStringA(level);
    OutputDebugStringA("] ");
    OutputDebugStringA(buffer);
    OutputDebugStringA("\n");

    if (!g_logFile) {
        g_logFile = _fsopen("teardown_vr_hybrid.log", "w", _SH_DENYNO);
    }
    if (g_logFile) {
        fprintf(g_logFile, "[%s] %s\n", level, buffer);
        fflush(g_logFile);
    }
}
} // namespace

void LogInfo(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteLogLine("INFO", fmt, args);
    va_end(args);
}

void LogError(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteLogLine("ERROR", fmt, args);
    va_end(args);
}

namespace {
std::atomic<bool> g_processTerminating{false};
} // namespace

void SetProcessTerminating() {
    g_processTerminating.store(true, std::memory_order_release);
}

bool IsProcessTerminating() {
    return g_processTerminating.load(std::memory_order_acquire);
}

} // namespace tdvr

namespace {

using PFN_Generic0 = uintptr_t(WINAPI*)();
using PFN_Generic1 = uintptr_t(WINAPI*)(uintptr_t);
using PFN_Generic2 = uintptr_t(WINAPI*)(uintptr_t, uintptr_t);
using PFN_Generic4 = uintptr_t(WINAPI*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using PFN_Generic5 = uintptr_t(WINAPI*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);
using PFN_Generic6 = uintptr_t(WINAPI*)(uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t);

using PFN_CreateDXGIFactory = HRESULT(WINAPI*)(REFIID, void**);
using PFN_CreateDXGIFactory1 = HRESULT(WINAPI*)(REFIID, void**);
using PFN_CreateDXGIFactory2 = HRESULT(WINAPI*)(UINT, REFIID, void**);
using PFN_DXGIDeclareAdapterRemovalSupport = HRESULT(WINAPI*)();
using PFN_DXGIGetDebugInterface1 = HRESULT(WINAPI*)(UINT, REFIID, void**);
using PFN_DXGIReportAdapterConfiguration = HRESULT(WINAPI*)(void*);

struct RealDxgi {
    HMODULE module = nullptr;
    PFN_Generic2 applyCompatResolutionQuirking = nullptr;
    PFN_Generic4 compatString = nullptr;
    PFN_Generic2 compatValue = nullptr;
    PFN_CreateDXGIFactory createFactory = nullptr;
    PFN_CreateDXGIFactory1 createFactory1 = nullptr;
    PFN_CreateDXGIFactory2 createFactory2 = nullptr;
    PFN_Generic6 d3d10CreateDevice = nullptr;
    PFN_Generic5 d3d10CreateLayeredDevice = nullptr;
    PFN_Generic2 d3d10GetLayeredDeviceSize = nullptr;
    PFN_Generic2 d3d10RegisterLayers = nullptr;
    PFN_DXGIDeclareAdapterRemovalSupport declareAdapterRemovalSupport = nullptr;
    PFN_Generic0 disableVBlankVirtualization = nullptr;
    PFN_Generic1 dumpJournal = nullptr;
    PFN_DXGIGetDebugInterface1 getDebugInterface1 = nullptr;
    PFN_DXGIReportAdapterConfiguration reportAdapterConfiguration = nullptr;
    PFN_Generic2 pixBeginCapture = nullptr;
    PFN_Generic1 pixEndCapture = nullptr;
    PFN_Generic0 pixGetCaptureState = nullptr;
    PFN_Generic2 setAppCompatStringPointer = nullptr;
    PFN_Generic1 updateHMDEmulationStatus = nullptr;
};

RealDxgi g_realDxgi{};
std::once_flag g_loadRealDxgiOnce;
std::once_flag g_initHooksOnce;
std::atomic<bool> g_shuttingDown{false};
std::atomic<bool> g_vrProxyDisabled{false};

bool CheckVrProxyDisabled() {
    wchar_t envBuf[32]{};
    const DWORD envLen = GetEnvironmentVariableW(L"TEARDOWN_VR_DISABLE", envBuf, static_cast<DWORD>(sizeof(envBuf) / sizeof(envBuf[0])));
    if (envLen > 0 && envBuf[0] != L'0') {
        return true;
    }
    const wchar_t* cmd = GetCommandLineW();
    if (cmd && (wcsstr(cmd, L"--novr") != nullptr || wcsstr(cmd, L"-novr") != nullptr)) {
        return true;
    }
    if (GetFileAttributesW(L"teardown_vr_disabled.txt") != INVALID_FILE_ATTRIBUTES) {
        return true;
    }
    return false;
}

template <typename Fn>
Fn LoadSym(HMODULE mod, const char* name) {
    return reinterpret_cast<Fn>(GetProcAddress(mod, name));
}

void EnsureRealDxgiLoaded() {
    std::call_once(g_loadRealDxgiOnce, []() {
        wchar_t sysDir[MAX_PATH]{};
        const UINT len = GetSystemDirectoryW(sysDir, MAX_PATH);
        std::wstring path = (len > 0 && len < MAX_PATH) ? std::wstring(sysDir, len) : L"C:\\Windows\\System32";
        path += L"\\dxgi.dll";

        g_realDxgi.module = LoadLibraryW(path.c_str());
        if (!g_realDxgi.module) {
            tdvr::LogError("Failed to load real System32\\dxgi.dll (err=%lu)", GetLastError());
            return;
        }

        g_realDxgi.applyCompatResolutionQuirking = LoadSym<PFN_Generic2>(g_realDxgi.module, "ApplyCompatResolutionQuirking");
        g_realDxgi.compatString = LoadSym<PFN_Generic4>(g_realDxgi.module, "CompatString");
        g_realDxgi.compatValue = LoadSym<PFN_Generic2>(g_realDxgi.module, "CompatValue");
        g_realDxgi.createFactory = LoadSym<PFN_CreateDXGIFactory>(g_realDxgi.module, "CreateDXGIFactory");
        g_realDxgi.createFactory1 = LoadSym<PFN_CreateDXGIFactory1>(g_realDxgi.module, "CreateDXGIFactory1");
        g_realDxgi.createFactory2 = LoadSym<PFN_CreateDXGIFactory2>(g_realDxgi.module, "CreateDXGIFactory2");
        g_realDxgi.d3d10CreateDevice = LoadSym<PFN_Generic6>(g_realDxgi.module, "DXGID3D10CreateDevice");
        g_realDxgi.d3d10CreateLayeredDevice = LoadSym<PFN_Generic5>(g_realDxgi.module, "DXGID3D10CreateLayeredDevice");
        g_realDxgi.d3d10GetLayeredDeviceSize = LoadSym<PFN_Generic2>(g_realDxgi.module, "DXGID3D10GetLayeredDeviceSize");
        g_realDxgi.d3d10RegisterLayers = LoadSym<PFN_Generic2>(g_realDxgi.module, "DXGID3D10RegisterLayers");
        g_realDxgi.declareAdapterRemovalSupport = LoadSym<PFN_DXGIDeclareAdapterRemovalSupport>(g_realDxgi.module, "DXGIDeclareAdapterRemovalSupport");
        g_realDxgi.disableVBlankVirtualization = LoadSym<PFN_Generic0>(g_realDxgi.module, "DXGIDisableVBlankVirtualization");
        g_realDxgi.dumpJournal = LoadSym<PFN_Generic1>(g_realDxgi.module, "DXGIDumpJournal");
        g_realDxgi.getDebugInterface1 = LoadSym<PFN_DXGIGetDebugInterface1>(g_realDxgi.module, "DXGIGetDebugInterface1");
        g_realDxgi.reportAdapterConfiguration = LoadSym<PFN_DXGIReportAdapterConfiguration>(g_realDxgi.module, "DXGIReportAdapterConfiguration");
        g_realDxgi.pixBeginCapture = LoadSym<PFN_Generic2>(g_realDxgi.module, "PIXBeginCapture");
        g_realDxgi.pixEndCapture = LoadSym<PFN_Generic1>(g_realDxgi.module, "PIXEndCapture");
        g_realDxgi.pixGetCaptureState = LoadSym<PFN_Generic0>(g_realDxgi.module, "PIXGetCaptureState");
        g_realDxgi.setAppCompatStringPointer = LoadSym<PFN_Generic2>(g_realDxgi.module, "SetAppCompatStringPointer");
        g_realDxgi.updateHMDEmulationStatus = LoadSym<PFN_Generic1>(g_realDxgi.module, "UpdateHMDEmulationStatus");

        tdvr::LogInfo("Loaded real System32\\dxgi.dll");
    });
}

void EnsureHooksInitialized() {
    if (g_shuttingDown.load(std::memory_order_acquire)) {
        return;
    }
    std::call_once(g_initHooksOnce, []() {
        if (CheckVrProxyDisabled()) {
            g_vrProxyDisabled.store(true, std::memory_order_release);
            tdvr::LogInfo("tearVRdown-multiplayer Proxy disabled (--novr / TEARDOWN_VR_DISABLE / teardown_vr_disabled.txt); running pure flat-screen pass-through");
            return;
        }
        tdvr::LogInfo("Initializing tearVRdown-multiplayer Proxy v%s (%s) (D3D12 + OpenXR + LuaBridge)...",
                      tdvr::kRuntimeVersion, tdvr::kRuntimeVersionTag);
        tdvr::LuaBridge::Instance().Initialize();
        tdvr::D3D12Hook::Instance().Initialize();
    });
}

} // namespace

extern "C" {

uintptr_t WINAPI TDVR_ApplyCompatResolutionQuirking(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.applyCompatResolutionQuirking ? g_realDxgi.applyCompatResolutionQuirking(a, b) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_CompatString(uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.compatString ? g_realDxgi.compatString(a, b, c, d) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_CompatValue(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.compatValue ? g_realDxgi.compatValue(a, b) : static_cast<uintptr_t>(E_NOTIMPL);
}

HRESULT WINAPI TDVR_CreateDXGIFactory(REFIID riid, void** ppFactory) {
    EnsureRealDxgiLoaded();
    EnsureHooksInitialized();
    if (!g_realDxgi.createFactory) {
        return E_FAIL;
    }
    HRESULT hr = g_realDxgi.createFactory(riid, ppFactory);
    if (SUCCEEDED(hr) && ppFactory && *ppFactory && !g_vrProxyDisabled.load(std::memory_order_acquire)) {
        tdvr::D3D12Hook::Instance().OnDxgiFactoryCreated(static_cast<IUnknown*>(*ppFactory));
    }
    return hr;
}

HRESULT WINAPI TDVR_CreateDXGIFactory1(REFIID riid, void** ppFactory) {
    EnsureRealDxgiLoaded();
    EnsureHooksInitialized();
    if (!g_realDxgi.createFactory1) {
        return E_FAIL;
    }
    HRESULT hr = g_realDxgi.createFactory1(riid, ppFactory);
    if (SUCCEEDED(hr) && ppFactory && *ppFactory && !g_vrProxyDisabled.load(std::memory_order_acquire)) {
        tdvr::D3D12Hook::Instance().OnDxgiFactoryCreated(static_cast<IUnknown*>(*ppFactory));
    }
    return hr;
}

HRESULT WINAPI TDVR_CreateDXGIFactory2(UINT Flags, REFIID riid, void** ppFactory) {
    EnsureRealDxgiLoaded();
    EnsureHooksInitialized();
    if (!g_realDxgi.createFactory2) {
        return E_FAIL;
    }
    HRESULT hr = g_realDxgi.createFactory2(Flags, riid, ppFactory);
    if (SUCCEEDED(hr) && ppFactory && *ppFactory && !g_vrProxyDisabled.load(std::memory_order_acquire)) {
        tdvr::D3D12Hook::Instance().OnDxgiFactoryCreated(static_cast<IUnknown*>(*ppFactory));
    }
    return hr;
}

uintptr_t WINAPI TDVR_DXGID3D10CreateDevice(uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d, uintptr_t e, uintptr_t f) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.d3d10CreateDevice ? g_realDxgi.d3d10CreateDevice(a, b, c, d, e, f) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_DXGID3D10CreateLayeredDevice(uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d, uintptr_t e) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.d3d10CreateLayeredDevice ? g_realDxgi.d3d10CreateLayeredDevice(a, b, c, d, e) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_DXGID3D10GetLayeredDeviceSize(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.d3d10GetLayeredDeviceSize ? g_realDxgi.d3d10GetLayeredDeviceSize(a, b) : 0;
}

uintptr_t WINAPI TDVR_DXGID3D10RegisterLayers(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.d3d10RegisterLayers ? g_realDxgi.d3d10RegisterLayers(a, b) : static_cast<uintptr_t>(E_NOTIMPL);
}

HRESULT WINAPI TDVR_DXGIDeclareAdapterRemovalSupport() {
    EnsureRealDxgiLoaded();
    if (!g_realDxgi.declareAdapterRemovalSupport) {
        return S_OK;
    }
    return g_realDxgi.declareAdapterRemovalSupport();
}

uintptr_t WINAPI TDVR_DXGIDisableVBlankVirtualization() {
    EnsureRealDxgiLoaded();
    return g_realDxgi.disableVBlankVirtualization ? g_realDxgi.disableVBlankVirtualization() : static_cast<uintptr_t>(S_OK);
}

uintptr_t WINAPI TDVR_DXGIDumpJournal(uintptr_t a) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.dumpJournal ? g_realDxgi.dumpJournal(a) : static_cast<uintptr_t>(E_NOTIMPL);
}

HRESULT WINAPI TDVR_DXGIGetDebugInterface1(UINT Flags, REFIID riid, void** pDebug) {
    EnsureRealDxgiLoaded();
    if (!g_realDxgi.getDebugInterface1) {
        return E_NOINTERFACE;
    }
    return g_realDxgi.getDebugInterface1(Flags, riid, pDebug);
}

HRESULT WINAPI TDVR_DXGIReportAdapterConfiguration(void* param) {
    EnsureRealDxgiLoaded();
    if (!g_realDxgi.reportAdapterConfiguration) {
        return E_NOTIMPL;
    }
    return g_realDxgi.reportAdapterConfiguration(param);
}

uintptr_t WINAPI TDVR_PIXBeginCapture(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.pixBeginCapture ? g_realDxgi.pixBeginCapture(a, b) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_PIXEndCapture(uintptr_t a) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.pixEndCapture ? g_realDxgi.pixEndCapture(a) : static_cast<uintptr_t>(E_NOTIMPL);
}

uintptr_t WINAPI TDVR_PIXGetCaptureState() {
    EnsureRealDxgiLoaded();
    return g_realDxgi.pixGetCaptureState ? g_realDxgi.pixGetCaptureState() : 0;
}

uintptr_t WINAPI TDVR_SetAppCompatStringPointer(uintptr_t a, uintptr_t b) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.setAppCompatStringPointer ? g_realDxgi.setAppCompatStringPointer(a, b) : 0;
}

uintptr_t WINAPI TDVR_UpdateHMDEmulationStatus(uintptr_t a) {
    EnsureRealDxgiLoaded();
    return g_realDxgi.updateHMDEmulationStatus ? g_realDxgi.updateHMDEmulationStatus(a) : static_cast<uintptr_t>(E_NOTIMPL);
}

} // extern "C"

BOOL APIENTRY DllMain(HMODULE hModule, DWORD reason, LPVOID lpReserved) {
    if (reason == DLL_PROCESS_ATTACH) {
        // Keep DllMain minimal and loader-lock-safe (no LoadLibrary/CreateThread/Wait/SDK init here).
        DisableThreadLibraryCalls(hModule);
    } else if (reason == DLL_PROCESS_DETACH) {
        g_shuttingDown.store(true, std::memory_order_release);
        if (lpReserved != nullptr) {
            tdvr::SetProcessTerminating();
        }
    }
    return TRUE;
}
