#include "lua_bridge.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
#include <MinHook.h>
#endif

namespace tdvr {

namespace {

// Minimal ABI-compatible Lua 5.x / LuaJIT C API declarations so we don't require external Lua headers.
using lua_CFunction = int (*)(lua_State* L);
using lua_Number = double;
using lua_Integer = ptrdiff_t;

constexpr int kLuaGlobalsIndex_Lua51 = -10002;

struct LuaApi {
    bool resolved = false;
    bool isLua51 = true;
    bool useAuxOpen = false;

    int (*pcall)(lua_State* L, int nargs, int nresults, int errfunc) = nullptr;
    int (*pcallk)(lua_State* L, int nargs, int nresults, int errfunc, ptrdiff_t ctx, void* k) = nullptr;
    void (*createtable)(lua_State* L, int narr, int nrec) = nullptr;
    void (*setfield)(lua_State* L, int idx, const char* k) = nullptr;
    void (*getfield)(lua_State* L, int idx, const char* k) = nullptr;
    void (*setglobal)(lua_State* L, const char* name) = nullptr;
    void (*getglobal)(lua_State* L, const char* name) = nullptr;
    void (*pushcclosure)(lua_State* L, lua_CFunction fn, int n) = nullptr;
    void (*auxopen)(lua_State* L, const char* name, lua_CFunction fn, lua_CFunction upvalFn) = nullptr;
    void (*pushboolean)(lua_State* L, int b) = nullptr;
    void (*pushnumber)(lua_State* L, lua_Number n) = nullptr;
    void (*pushinteger)(lua_State* L, lua_Integer n) = nullptr;
    void (*settop)(lua_State* L, int idx) = nullptr;
    int (*gettop)(lua_State* L) = nullptr;
    int (*type)(lua_State* L, int idx) = nullptr;
    int (*toboolean)(lua_State* L, int idx) = nullptr;
    lua_Number (*tonumber)(lua_State* L, int idx) = nullptr;
    lua_Number (*tonumberx)(lua_State* L, int idx, int* isnum) = nullptr;
    lua_Integer (*tointeger)(lua_State* L, int idx) = nullptr;
    lua_Integer (*tointegerx)(lua_State* L, int idx, int* isnum) = nullptr;
};

LuaApi g_lua{};

// Statically linked Lua 5.1.5 ABI verified in teardown.exe (base_open):
//   TValue: 16 bytes (Value @ +0x0, int tt @ +0x8)
//   lua_State: top @ +0x10, base @ +0x18, l_G @ +0x20, l_gt @ +0x78
struct Lua51TValue {
    union {
        void* gc;
        void* p;
        double n;
        int b;
    } value;
    int tt;
    int pad;
};
static_assert(sizeof(Lua51TValue) == 16, "Lua 5.1 TValue must be 16 bytes");

using PFN_BaseOpen = intptr_t (*)(lua_State* L);
using PFN_LuaS_NewLStr = void* (*)(lua_State* L, const char* str, size_t len);
using PFN_LuaH_New = void* (*)(lua_State* L, int narray, int nhash);
using PFN_LuaV_SetTable = void (*)(lua_State* L, const Lua51TValue* t, Lua51TValue* key, Lua51TValue* val);
using PFN_LuaV_GetTable = void (*)(lua_State* L, const Lua51TValue* t, Lua51TValue* key, Lua51TValue* val);
using PFN_Index2Adr = Lua51TValue* (*)(lua_State* L, int idx);
using PFN_AuxOpen = void (*)(lua_State* L, const char* name, lua_CFunction f, lua_CFunction u);

struct InternalLua51Api {
    bool resolved = false;
    bool hooked = false;
    PFN_BaseOpen baseOpen = nullptr;
    PFN_BaseOpen origBaseOpen = nullptr;
    PFN_LuaS_NewLStr newlstr = nullptr;
    PFN_LuaH_New newtable = nullptr;
    PFN_LuaV_SetTable settable = nullptr;
    PFN_LuaV_GetTable gettable = nullptr;
    PFN_Index2Adr index2adr = nullptr;
    PFN_AuxOpen auxopen = nullptr;
    const Lua51TValue* nilObject = nullptr;
};

InternalLua51Api g_intLua51{};

inline Lua51TValue*& Lua51Top(lua_State* L) {
    return *reinterpret_cast<Lua51TValue**>(reinterpret_cast<uint8_t*>(L) + 0x10);
}
inline Lua51TValue*& Lua51Base(lua_State* L) {
    return *reinterpret_cast<Lua51TValue**>(reinterpret_cast<uint8_t*>(L) + 0x18);
}
inline Lua51TValue* Lua51GlobalTable(lua_State* L) {
    return reinterpret_cast<Lua51TValue*>(reinterpret_cast<uint8_t*>(L) + 0x78);
}

constexpr int kLuaTNone = -1;
constexpr int kLuaTNil = 0;
constexpr int kLuaTBoolean = 1;
constexpr int kLuaTLightUserdata = 2;
constexpr int kLuaTNumber = 3;
constexpr int kLuaTString = 4;
constexpr int kLuaTTable = 5;
constexpr int kLuaTFunction = 6;

bool IsReadableMemory(const void* addr, size_t len);
void GetGlobalTable(lua_State* L, const char* name);

// Runtime-verified hook on Teardown's UiGetScreen() C closure to sample live 3D <screen> cursor
// coordinates (UiGetMousePos / UiWidth / UiHeight) synchronously inside the screen's own draw() VM.
// Supports arbitrary C-closure upvalues (e.g. Teardown's 2-upvalue bindings) and shared C dispatchers
// by self-verifying CClosure::f and CallInfo::func offsets on our own Lua_SetGameState call frame.
struct UiScreenCursorApi {
    bool resolved = false;
    bool hooked = false;
    bool failedPermanently = false;
    bool sharedDispatcher = false;
    size_t cfuncOffset = 0;
    size_t ciOffset = 0;
    size_t ciFuncOffset = 0x08;
    size_t tstrDataOffset = 0;
    int fnIdUpvalIdx = -1;
    Lua51TValue uiGetScreenFnId{};
    char uiGetScreenFnIdStr[64]{};
    size_t uiGetScreenFnIdStrLen = 0;
    lua_State* lastCheckedState = nullptr;
    lua_CFunction uiGetScreen = nullptr;
    lua_CFunction origUiGetScreen = nullptr;
};

std::mutex g_uiScreenHookMutex;
UiScreenCursorApi g_uiScreenApi{};
std::atomic<int32_t> g_activeWorldScreenHandle{0};
thread_local bool tl_inUiScreenSample = false;

std::mutex g_worldScreenCursorMutex;
WorldScreenCursorSnapshot g_worldScreenCursor{};
int32_t g_worldScreenMaxAreaHandle = 0;
float g_worldScreenMaxArea = 0.0f;
uint32_t g_worldScreenLogCount = 0;

void PublishWorldScreenCursor(int32_t scrHandle, float mx, float my, float w, float h) {
    if (scrHandle <= 0 || !std::isfinite(mx) || !std::isfinite(my) ||
        !std::isfinite(w) || !std::isfinite(h) || w <= 1.0f || h <= 1.0f) {
        return;
    }
    const float area = w * h;
    std::lock_guard<std::mutex> lock(g_worldScreenCursorMutex);
    if (scrHandle != g_worldScreenMaxAreaHandle) {
        g_worldScreenMaxAreaHandle = scrHandle;
        g_worldScreenMaxArea = area;
    } else if (area < g_worldScreenMaxArea * 0.92f) {
        // Ignore UiGetScreen() calls from nested UiWindow() sub-panels (e.g. terminal Tools right pane)
        return;
    } else if (area > g_worldScreenMaxArea) {
        g_worldScreenMaxArea = area;
    }

    g_worldScreenCursor.screenHandle = scrHandle;
    g_worldScreenCursor.mouseX = mx;
    g_worldScreenCursor.mouseY = my;
    g_worldScreenCursor.width = w;
    g_worldScreenCursor.height = h;
    ++g_worldScreenCursor.seq;
    g_worldScreenCursor.timestampMs = GetTickCount64();
    g_worldScreenCursor.valid = true;

    if (g_worldScreenLogCount < 4) {
        ++g_worldScreenLogCount;
        LogInfo("WorldScreenCursor sample #%u: handle=%d res=%.0fx%.0f mouse=(%.1f,%.1f)",
                g_worldScreenLogCount, scrHandle, w, h, mx, my);
    }
}

inline Lua51TValue* GetLua51CiFuncSlot(lua_State* L) {
    auto* ci = *reinterpret_cast<uint8_t**>(reinterpret_cast<uint8_t*>(L) + g_uiScreenApi.ciOffset);
    if (!ci) return nullptr;
    return *reinterpret_cast<Lua51TValue**>(ci + g_uiScreenApi.ciFuncOffset);
}

inline bool MatchesUiGetScreenUpval(const Lua51TValue& funcTv) {
    if (!g_uiScreenApi.sharedDispatcher) return true;
    if (funcTv.tt != kLuaTFunction || !funcTv.value.gc || g_uiScreenApi.fnIdUpvalIdx < 0) return false;
    const auto* gc = reinterpret_cast<const uint8_t*>(funcTv.value.gc);
    const uint8_t nup = gc[0x0B];
    if (static_cast<int>(nup) <= g_uiScreenApi.fnIdUpvalIdx) return false;
    const auto* upvals = reinterpret_cast<const Lua51TValue*>(gc + g_uiScreenApi.cfuncOffset + sizeof(lua_CFunction));
    const Lua51TValue& cur = upvals[g_uiScreenApi.fnIdUpvalIdx];
    if (cur.tt != g_uiScreenApi.uiGetScreenFnId.tt) return false;
    if (cur.tt == kLuaTString) {
        if (!cur.value.gc || g_uiScreenApi.tstrDataOffset == 0) return false;
        const auto* s = reinterpret_cast<const char*>(
            reinterpret_cast<const uint8_t*>(cur.value.gc) + g_uiScreenApi.tstrDataOffset);
        return std::strncmp(s, g_uiScreenApi.uiGetScreenFnIdStr, g_uiScreenApi.uiGetScreenFnIdStrLen + 1) == 0;
    }
    return cur.value.p == g_uiScreenApi.uiGetScreenFnId.value.p;
}

int HookedUiGetScreen(lua_State* L) {
    // Ultra-fast pass-through outside active 3D <screen> interaction or during nested sampling
    if (!L || tl_inUiScreenSample) {
        return g_uiScreenApi.origUiGetScreen(L);
    }
    const int32_t targetScreen = g_activeWorldScreenHandle.load(std::memory_order_relaxed);
    if (targetScreen <= 0) {
        return g_uiScreenApi.origUiGetScreen(L);
    }

    Lua51TValue* funcSlot = GetLua51CiFuncSlot(L);
    if (g_uiScreenApi.sharedDispatcher) {
        if (!funcSlot || !MatchesUiGetScreenUpval(*funcSlot)) {
            return g_uiScreenApi.origUiGetScreen(L);
        }
    }

    const int ret = g_uiScreenApi.origUiGetScreen(L);
    if (ret < 1 || !funcSlot) {
        return ret;
    }

    Lua51TValue* base = Lua51Base(L);
    Lua51TValue* top = Lua51Top(L);
    if (!base || !top || top <= base || funcSlot != (base - 1)) {
        return ret;
    }
    const ptrdiff_t nSlots = top - base;
    if (nSlots < ret || nSlots > 8) {
        return ret;
    }

    const Lua51TValue& retVal = *(top - ret);
    if (retVal.tt != kLuaTNumber || !std::isfinite(retVal.value.n)) {
        return ret;
    }
    const int32_t scrHandle = static_cast<int32_t>(std::llround(retVal.value.n));
    if (scrHandle <= 0 || scrHandle != targetScreen) {
        return ret;
    }

    tl_inUiScreenSample = true;

    // Fetch THIS VM's own C closures (with this VM's exact Script*/UI upvalues) while stack is intact
    auto fetchGlobalClosure = [&](const char* name, Lua51TValue* outTv, lua_CFunction* outFn) -> bool {
        GetGlobalTable(L, name);
        Lua51TValue* curTop = Lua51Top(L);
        bool ok = false;
        if (curTop) {
            const Lua51TValue tv = *(curTop - 1);
            if (tv.tt == kLuaTFunction && tv.value.gc) {
                const auto* gc = reinterpret_cast<const uint8_t*>(tv.value.gc);
                if (gc[0x0A] == 1u) {
                    lua_CFunction fn = nullptr;
                    std::memcpy(&fn, gc + g_uiScreenApi.cfuncOffset, sizeof(fn));
                    if (fn) {
                        if (fn == g_uiScreenApi.uiGetScreen) {
                            fn = g_uiScreenApi.origUiGetScreen;
                        }
                        *outTv = tv;
                        *outFn = fn;
                        ok = true;
                    }
                }
            }
        }
        g_lua.settop(L, -2);
        return ok;
    };

    Lua51TValue tvW{}, tvH{}, tvM{};
    lua_CFunction fnW = nullptr;
    lua_CFunction fnH = nullptr;
    lua_CFunction fnM = nullptr;
    const bool haveFns =
        fetchGlobalClosure("UiWidth", &tvW, &fnW) &&
        fetchGlobalClosure("UiHeight", &tvH, &fnH) &&
        fetchGlobalClosure("UiGetMousePos", &tvM, &fnM);

    double scrW = 0.0;
    double scrH = 0.0;
    double mx = 0.0;
    double my = 0.0;
    bool okW = false;
    bool okH = false;
    bool okM = false;

    if (haveFns) {
        // Re-read top/base in case table lookup touched stack (it restores top, so pointers match)
        base = Lua51Base(L);
        top = Lua51Top(L);
        funcSlot = GetLua51CiFuncSlot(L);
        if (base && top && funcSlot == (base - 1) && (top - base) == nSlots) {
            const Lua51TValue savedFunc = *funcSlot;
            Lua51TValue saved[8]{};
            for (ptrdiff_t i = 0; i < nSlots; ++i) {
                saved[i] = base[i];
            }

            *funcSlot = tvW;
            Lua51Top(L) = base;
            const int nw = fnW(L);
            if (nw >= 1 && Lua51Top(L) >= base + nw) {
                const Lua51TValue& v = *(Lua51Top(L) - nw);
                if (v.tt == kLuaTNumber && std::isfinite(v.value.n) && v.value.n > 1.0) {
                    scrW = v.value.n;
                    okW = true;
                }
            }

            *funcSlot = tvH;
            Lua51Top(L) = base;
            const int nh = fnH(L);
            if (nh >= 1 && Lua51Top(L) >= base + nh) {
                const Lua51TValue& v = *(Lua51Top(L) - nh);
                if (v.tt == kLuaTNumber && std::isfinite(v.value.n) && v.value.n > 1.0) {
                    scrH = v.value.n;
                    okH = true;
                }
            }

            *funcSlot = tvM;
            Lua51Top(L) = base;
            const int nm = fnM(L);
            if (nm >= 2 && Lua51Top(L) >= base + nm) {
                const Lua51TValue& vx = *(Lua51Top(L) - nm);
                const Lua51TValue& vy = *(Lua51Top(L) - nm + 1);
                if (vx.tt == kLuaTNumber && vy.tt == kLuaTNumber &&
                    std::isfinite(vx.value.n) && std::isfinite(vy.value.n)) {
                    mx = vx.value.n;
                    my = vy.value.n;
                    okM = true;
                }
            }

            *funcSlot = savedFunc;
            for (ptrdiff_t i = 0; i < nSlots; ++i) {
                base[i] = saved[i];
            }
            Lua51Top(L) = top;
        }
    }

    tl_inUiScreenSample = false;

    if (okW && okH && okM) {
        PublishWorldScreenCursor(scrHandle,
                                 static_cast<float>(mx), static_cast<float>(my),
                                 static_cast<float>(scrW), static_cast<float>(scrH));
    }
    return ret;
}

int Lua_SetGameState(lua_State* L);

void TryHookUiScreenCursorOnce(lua_State* L) {
#if !defined(TDVR_HAS_MINHOOK) || !TDVR_HAS_MINHOOK
    (void)L;
    return;
#else
    if (!L || !g_intLua51.resolved || !g_lua.resolved) return;
    std::lock_guard<std::mutex> lock(g_uiScreenHookMutex);
    if (g_uiScreenApi.hooked || g_uiScreenApi.failedPermanently) return;
    if (g_uiScreenApi.lastCheckedState == L) return;
    g_uiScreenApi.lastCheckedState = L;

    // 1. Self-verify CClosure::f offset using our own registered TeardownVR.SetGameState closure
    size_t cfuncOffset = 0;
    GetGlobalTable(L, "TeardownVR");
    if (g_lua.type(L, -1) == kLuaTTable) {
        g_lua.getfield(L, -1, "SetGameState");
        Lua51TValue* top = Lua51Top(L);
        if (top) {
            const Lua51TValue* tv = top - 1;
            if (tv->tt == kLuaTFunction && tv->value.gc && IsReadableMemory(tv->value.gc, 0x48)) {
                const auto* gc = reinterpret_cast<const uint8_t*>(tv->value.gc);
                if (gc[0x0A] == 1u) {
                    static constexpr size_t kOffsets[] = {0x20, 0x18, 0x28, 0x10, 0x30};
                    for (size_t off : kOffsets) {
                        lua_CFunction cand = nullptr;
                        std::memcpy(&cand, gc + off, sizeof(cand));
                        if (cand == &Lua_SetGameState) {
                            cfuncOffset = off;
                            break;
                        }
                    }
                }
            }
        }
        g_lua.settop(L, -2);
    }
    g_lua.settop(L, -2);

    if (cfuncOffset == 0) {
        g_uiScreenApi.failedPermanently = true;
        LogError("WorldScreenCursor: CClosure layout self-verification failed; using fallback mode");
        return;
    }

    // 2. Self-verify lua_State::ci and CallInfo::func offsets on our own active Lua_SetGameState frame
    size_t ciOffset = 0;
    Lua51TValue* curBase = Lua51Base(L);
    if (curBase) {
        static constexpr size_t kCiOffsets[] = {0x28, 0x30, 0x20, 0x38};
        for (size_t off : kCiOffsets) {
            if (!IsReadableMemory(reinterpret_cast<const uint8_t*>(L) + off, sizeof(void*))) continue;
            const auto* ci = *reinterpret_cast<const uint8_t* const*>(reinterpret_cast<const uint8_t*>(L) + off);
            if (!ci || !IsReadableMemory(ci, 0x28)) continue;
            const auto* ciBase = *reinterpret_cast<Lua51TValue* const*>(ci + 0x00);
            const auto* ciFunc = *reinterpret_cast<Lua51TValue* const*>(ci + 0x08);
            if (ciBase == curBase && ciFunc == (curBase - 1) &&
                IsReadableMemory(ciFunc, sizeof(Lua51TValue)) &&
                ciFunc->tt == kLuaTFunction && ciFunc->value.gc &&
                IsReadableMemory(ciFunc->value.gc, cfuncOffset + sizeof(lua_CFunction))) {
                lua_CFunction activeFn = nullptr;
                std::memcpy(&activeFn, reinterpret_cast<const uint8_t*>(ciFunc->value.gc) + cfuncOffset, sizeof(activeFn));
                if (activeFn == &Lua_SetGameState) {
                    ciOffset = off;
                    break;
                }
            }
        }
    }
    if (ciOffset == 0) {
        g_uiScreenApi.failedPermanently = true;
        LogError("WorldScreenCursor: lua_State::ci self-verification failed; using fallback mode");
        return;
    }

    // 3. Extract UiGetScreen / UiGetMousePos / UiWidth / UiHeight closures and their upvalues
    struct ResolvedUiFn {
        const char* name;
        lua_CFunction fn = nullptr;
        uint8_t nup = 0;
        Lua51TValue up[4]{};
        bool ok = false;
    };
    ResolvedUiFn fns[4] = {
        {"UiGetScreen"},
        {"UiGetMousePos"},
        {"UiWidth"},
        {"UiHeight"},
    };
    for (auto& item : fns) {
        GetGlobalTable(L, item.name);
        Lua51TValue* top = Lua51Top(L);
        if (top) {
            const Lua51TValue* tv = top - 1;
            if (tv->tt == kLuaTFunction && tv->value.gc) {
                const auto* gc = reinterpret_cast<const uint8_t*>(tv->value.gc);
                if (IsReadableMemory(gc, cfuncOffset + sizeof(lua_CFunction)) && gc[0x0A] == 1u) {
                    lua_CFunction fn = nullptr;
                    std::memcpy(&fn, gc + cfuncOffset, sizeof(fn));
                    if (fn && IsReadableMemory(reinterpret_cast<const void*>(fn), 16)) {
                        item.fn = fn;
                        item.nup = gc[0x0B];
                        const uint8_t copyN = std::min<uint8_t>(item.nup, 4u);
                        if (copyN > 0 && IsReadableMemory(gc + cfuncOffset + sizeof(lua_CFunction), copyN * sizeof(Lua51TValue))) {
                            std::memcpy(item.up, gc + cfuncOffset + sizeof(lua_CFunction), copyN * sizeof(Lua51TValue));
                        }
                        item.ok = true;
                    }
                }
            }
        }
        g_lua.settop(L, -2);
    }
    if (!fns[0].ok || !fns[1].ok || !fns[2].ok || !fns[3].ok) {
        return;
    }

    const bool distinctFuncs =
        (fns[0].fn != fns[1].fn) && (fns[0].fn != fns[2].fn) && (fns[0].fn != fns[3].fn);
    const bool sharedDispatcher = !distinctFuncs;

    int fnIdUpvalIdx = -1;
    size_t tstrDataOffset = 0;
    Lua51TValue fnIdVal{};
    char fnIdStr[64]{};
    size_t fnIdStrLen = 0;

    if (sharedDispatcher) {
        // Find which upvalue uniquely identifies UiGetScreen vs UiGetMousePos / UiWidth / UiHeight
        const uint8_t checkN = std::min<uint8_t>(fns[0].nup, 4u);
        for (uint8_t k = 0; k < checkN; ++k) {
            const Lua51TValue& u0 = fns[0].up[k];
            const bool supportedType =
                (u0.tt == kLuaTLightUserdata || u0.tt == kLuaTNumber ||
                 u0.tt == kLuaTBoolean || u0.tt == kLuaTFunction || u0.tt == kLuaTString);
            if (!supportedType) continue;
            bool uniqueFromOthers = true;
            for (int i = 1; i < 4; ++i) {
                if (fns[i].nup <= k) { uniqueFromOthers = false; break; }
                const Lua51TValue& ui = fns[i].up[k];
                if (ui.tt == u0.tt && ui.value.p == u0.value.p) {
                    uniqueFromOthers = false;
                    break;
                }
            }
            if (!uniqueFromOthers) continue;

            if (u0.tt == kLuaTString) {
                // Self-verify TString string-data offset using newlstr
                void* probe = g_intLua51.newlstr(L, "UiGetScreen", 11);
                if (probe && IsReadableMemory(probe, 0x30)) {
                    const auto* pb = reinterpret_cast<const uint8_t*>(probe);
                    static constexpr size_t kStrOffs[] = {0x18, 0x10, 0x20};
                    for (size_t off : kStrOffs) {
                        if (std::memcmp(pb + off, "UiGetScreen\0", 12) == 0) {
                            tstrDataOffset = off;
                            break;
                        }
                    }
                }
                if (tstrDataOffset == 0 || !u0.value.gc || !IsReadableMemory(u0.value.gc, tstrDataOffset + 64)) {
                    continue;
                }
                const auto* s = reinterpret_cast<const char*>(
                    reinterpret_cast<const uint8_t*>(u0.value.gc) + tstrDataOffset);
                fnIdStrLen = strnlen(s, sizeof(fnIdStr) - 1);
                if (fnIdStrLen == 0) continue;
                std::memcpy(fnIdStr, s, fnIdStrLen);
                fnIdStr[fnIdStrLen] = '\0';
            }
            fnIdUpvalIdx = static_cast<int>(k);
            fnIdVal = u0;
            break;
        }
        if (fnIdUpvalIdx < 0) {
            g_uiScreenApi.failedPermanently = true;
            LogError("WorldScreenCursor: shared dispatcher detected (nup=%u, up0.tt=%d, up1.tt=%d) but no unique discriminator found; using fallback",
                     fns[0].nup, fns[0].nup > 0 ? fns[0].up[0].tt : -1, fns[0].nup > 1 ? fns[0].up[1].tt : -1);
            return;
        }
    }

    g_uiScreenApi.cfuncOffset = cfuncOffset;
    g_uiScreenApi.ciOffset = ciOffset;
    g_uiScreenApi.ciFuncOffset = 0x08;
    g_uiScreenApi.sharedDispatcher = sharedDispatcher;
    g_uiScreenApi.tstrDataOffset = tstrDataOffset;
    g_uiScreenApi.fnIdUpvalIdx = fnIdUpvalIdx;
    g_uiScreenApi.uiGetScreenFnId = fnIdVal;
    std::memcpy(g_uiScreenApi.uiGetScreenFnIdStr, fnIdStr, sizeof(fnIdStr));
    g_uiScreenApi.uiGetScreenFnIdStrLen = fnIdStrLen;
    g_uiScreenApi.uiGetScreen = fns[0].fn;
    g_uiScreenApi.resolved = true;

    const MH_STATUS st = MH_CreateHook(
        reinterpret_cast<void*>(g_uiScreenApi.uiGetScreen),
        reinterpret_cast<void*>(&HookedUiGetScreen),
        reinterpret_cast<void**>(&g_uiScreenApi.origUiGetScreen));
    if (st == MH_OK && MH_EnableHook(reinterpret_cast<void*>(g_uiScreenApi.uiGetScreen)) == MH_OK) {
        g_uiScreenApi.hooked = true;
        const auto exeBase = reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
        LogInfo("WorldScreenCursor: hooked UiGetScreen (mode=%s cfuncOff=0x%zx ciOff=0x%zx nup=%u idIdx=%d idTt=%d rvas: scr=0x%llx mouse=0x%llx w=0x%llx h=0x%llx)",
                sharedDispatcher ? "shared-dispatch" : "direct",
                cfuncOffset, ciOffset, static_cast<unsigned>(fns[0].nup),
                fnIdUpvalIdx, fnIdUpvalIdx >= 0 ? fnIdVal.tt : -1,
                static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(fns[0].fn) - exeBase),
                static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(fns[1].fn) - exeBase),
                static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(fns[2].fn) - exeBase),
                static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(fns[3].fn) - exeBase));
    } else {
        g_uiScreenApi.failedPermanently = true;
        LogError("WorldScreenCursor: MH_CreateHook/EnableHook on UiGetScreen failed (status=%d)", static_cast<int>(st));
    }
#endif
}

void IntLua_CreateTable(lua_State* L, int narr, int nrec) {
    void* tbl = g_intLua51.newtable(L, narr, nrec);
    Lua51TValue*& top = Lua51Top(L);
    top->value.gc = tbl;
    top->tt = kLuaTTable;
    ++top;
}

void IntLua_SetField(lua_State* L, int idx, const char* k) {
    Lua51TValue* t = (idx == kLuaGlobalsIndex_Lua51)
        ? Lua51GlobalTable(L)
        : g_intLua51.index2adr(L, idx);
    void* ts = g_intLua51.newlstr(L, k, std::strlen(k));
    Lua51TValue key{};
    key.value.gc = ts;
    key.tt = kLuaTString;
    Lua51TValue*& top = Lua51Top(L);
    g_intLua51.settable(L, t, &key, top - 1);
    --top;
}

void IntLua_GetField(lua_State* L, int idx, const char* k) {
    Lua51TValue* t = (idx == kLuaGlobalsIndex_Lua51)
        ? Lua51GlobalTable(L)
        : g_intLua51.index2adr(L, idx);
    void* ts = g_intLua51.newlstr(L, k, std::strlen(k));
    Lua51TValue key{};
    key.value.gc = ts;
    key.tt = kLuaTString;
    Lua51TValue*& top = Lua51Top(L);
    g_intLua51.gettable(L, t, &key, top);
    ++top;
}

void IntLua_PushBoolean(lua_State* L, int b) {
    Lua51TValue*& top = Lua51Top(L);
    top->value.b = (b != 0) ? 1 : 0;
    top->tt = kLuaTBoolean;
    ++top;
}

void IntLua_PushNumber(lua_State* L, lua_Number n) {
    Lua51TValue*& top = Lua51Top(L);
    top->value.n = n;
    top->tt = kLuaTNumber;
    ++top;
}

void IntLua_PushInteger(lua_State* L, lua_Integer n) {
    IntLua_PushNumber(L, static_cast<lua_Number>(n));
}

int IntLua_GetTop(lua_State* L) {
    return static_cast<int>(Lua51Top(L) - Lua51Base(L));
}

void IntLua_SetTop(lua_State* L, int idx) {
    Lua51TValue*& top = Lua51Top(L);
    Lua51TValue* base = Lua51Base(L);
    if (idx >= 0) {
        Lua51TValue* target = base + idx;
        while (top < target) {
            top->tt = kLuaTNil;
            ++top;
        }
        top = target;
    } else {
        top += idx + 1;
    }
}

int IntLua_Type(lua_State* L, int idx) {
    const Lua51TValue* o = g_intLua51.index2adr(L, idx);
    if (!o || (g_intLua51.nilObject && o == g_intLua51.nilObject)) {
        return kLuaTNone;
    }
    return o->tt;
}

int IntLua_ToBoolean(lua_State* L, int idx) {
    const Lua51TValue* o = g_intLua51.index2adr(L, idx);
    if (!o) return 0;
    return (o->tt == kLuaTNil || (o->tt == kLuaTBoolean && o->value.b == 0)) ? 0 : 1;
}

lua_Number IntLua_ToNumber(lua_State* L, int idx) {
    const Lua51TValue* o = g_intLua51.index2adr(L, idx);
    if (!o || o->tt != kLuaTNumber) return 0.0;
    return o->value.n;
}

lua_Integer IntLua_ToInteger(lua_State* L, int idx) {
    return static_cast<lua_Integer>(IntLua_ToNumber(L, idx));
}

intptr_t HookedBaseOpen(lua_State* L) {
    const intptr_t ret = g_intLua51.origBaseOpen(L);
    if (L && g_lua.resolved) {
        LuaBridge::Instance().AttachToLuaState(L);
    }
    return ret;
}

lua_Number ReadLuaNumber(lua_State* L, int idx) {
    if (g_lua.tonumberx) return g_lua.tonumberx(L, idx, nullptr);
    if (g_lua.tonumber) return g_lua.tonumber(L, idx);
    return 0.0;
}

lua_Integer ReadLuaInt(lua_State* L, int idx) {
    if (g_lua.tointegerx) return g_lua.tointegerx(L, idx, nullptr);
    if (g_lua.tointeger) return g_lua.tointeger(L, idx);
    return static_cast<lua_Integer>(ReadLuaNumber(L, idx));
}

void SetGlobalTable(lua_State* L, const char* name) {
    if (g_lua.setglobal) {
        g_lua.setglobal(L, name);
    } else if (g_lua.setfield) {
        g_lua.setfield(L, kLuaGlobalsIndex_Lua51, name);
    }
}

void GetGlobalTable(lua_State* L, const char* name) {
    if (g_lua.getglobal) {
        g_lua.getglobal(L, name);
    } else if (g_lua.getfield) {
        g_lua.getfield(L, kLuaGlobalsIndex_Lua51, name);
    }
}

void PushVec3Table(lua_State* L, const Vec3& v) {
    g_lua.createtable(L, 0, 3);
    g_lua.pushnumber(L, v.x);
    g_lua.setfield(L, -2, "x");
    g_lua.pushnumber(L, v.y);
    g_lua.setfield(L, -2, "y");
    g_lua.pushnumber(L, v.z);
    g_lua.setfield(L, -2, "z");
}

void PushQuatTable(lua_State* L, const Quat& q) {
    g_lua.createtable(L, 0, 4);
    g_lua.pushnumber(L, q.x);
    g_lua.setfield(L, -2, "x");
    g_lua.pushnumber(L, q.y);
    g_lua.setfield(L, -2, "y");
    g_lua.pushnumber(L, q.z);
    g_lua.setfield(L, -2, "z");
    g_lua.pushnumber(L, q.w);
    g_lua.setfield(L, -2, "w");
}

bool ReadBoolField(lua_State* L, int tblIdx, const char* key, bool fallback) {
    g_lua.getfield(L, tblIdx, key);
    bool val = fallback;
    if (g_lua.type(L, -1) != kLuaTNil && g_lua.type(L, -1) != kLuaTNone) {
        val = (g_lua.toboolean(L, -1) != 0);
    }
    g_lua.settop(L, -2);
    return val;
}

float ReadFloatField(lua_State* L, int tblIdx, const char* key, float fallback) {
    g_lua.getfield(L, tblIdx, key);
    float val = fallback;
    if (g_lua.type(L, -1) != kLuaTNil && g_lua.type(L, -1) != kLuaTNone) {
        val = static_cast<float>(ReadLuaNumber(L, -1));
    }
    g_lua.settop(L, -2);
    return val;
}

int32_t ReadIntField(lua_State* L, int tblIdx, const char* key, int32_t fallback) {
    g_lua.getfield(L, tblIdx, key);
    int32_t val = fallback;
    if (g_lua.type(L, -1) != kLuaTNil && g_lua.type(L, -1) != kLuaTNone) {
        val = static_cast<int32_t>(ReadLuaInt(L, -1));
    }
    g_lua.settop(L, -2);
    return val;
}

bool HasTableField(lua_State* L, int tblIdx, const char* key) {
    g_lua.getfield(L, tblIdx, key);
    const bool ok = (g_lua.type(L, -1) == kLuaTTable);
    g_lua.settop(L, -2);
    return ok;
}

Vec3 ReadVec3Field(lua_State* L, int tblIdx, const char* key, Vec3 fallback) {
    g_lua.getfield(L, tblIdx, key);
    Vec3 out = fallback;
    if (g_lua.type(L, -1) == kLuaTTable) {
        const int top = g_lua.gettop(L);
        out.x = ReadFloatField(L, top, "x", fallback.x);
        out.y = ReadFloatField(L, top, "y", fallback.y);
        out.z = ReadFloatField(L, top, "z", fallback.z);
    }
    g_lua.settop(L, -2);
    return out;
}

Quat ReadQuatField(lua_State* L, int tblIdx, const char* key, Quat fallback) {
    g_lua.getfield(L, tblIdx, key);
    Quat out = fallback;
    if (g_lua.type(L, -1) == kLuaTTable) {
        const int top = g_lua.gettop(L);
        out.x = ReadFloatField(L, top, "x", fallback.x);
        out.y = ReadFloatField(L, top, "y", fallback.y);
        out.z = ReadFloatField(L, top, "z", fallback.z);
        out.w = ReadFloatField(L, top, "w", fallback.w);
        out = NormalizeQuat(out);
    }
    g_lua.settop(L, -2);
    return out;
}

} // namespace

struct LuaBridge::Impl {
    mutable std::mutex mutex;
    bool initialized = false;
    HANDLE mappingHandle = nullptr;
    VRBridgeSharedMemory* shm = nullptr;
    VRBridgeSharedMemory localFallback{};

    bool sessionActive = false;
    bool sessionFocused = false;
    OpenXRConfig config{};
    Pose6DoF hmdCenterPose{};
    std::array<ControllerState, 2> controllers{};
    VRGameToNativeState gameState{};

    lua_State* attachedState = nullptr;
    bool hooksInstalled = false;

    VRBridgeSharedMemory* ActiveShm() {
        return shm ? shm : &localFallback;
    }
    const VRBridgeSharedMemory* ActiveShm() const {
        return shm ? shm : &localFallback;
    }
};

namespace {

// Lua C callbacks exposed on _G.TeardownVR
int Lua_IsAvailable(lua_State* L) {
    g_lua.pushboolean(L, 1);
    return 1;
}

int Lua_IsSessionActive(lua_State* L) {
    const auto& xr = OpenXRBridge::Instance();
    g_lua.pushboolean(L, (xr.IsSessionRunning() && !xr.IsStandby()) ? 1 : 0);
    return 1;
}

int Lua_GetProtocolVersion(lua_State* L) {
    g_lua.pushinteger(L, static_cast<lua_Integer>(kBridgeProtocolVersion));
    return 1;
}

int Lua_GetConfig(lua_State* L) {
    const OpenXRConfig cfg = OpenXRBridge::Instance().GetConfig();
    g_lua.createtable(L, 0, 6);
    g_lua.pushnumber(L, cfg.ipdMeters);
    g_lua.setfield(L, -2, "ipd");
    g_lua.pushnumber(L, cfg.expandedVFovDeg);
    g_lua.setfield(L, -2, "expandedFovDeg");
    g_lua.pushnumber(L, cfg.singleEyeVFovDeg);
    g_lua.setfield(L, -2, "verticalFovDeg");
    g_lua.pushinteger(L, static_cast<lua_Integer>(cfg.eyeWidth));
    g_lua.setfield(L, -2, "renderWidth");
    g_lua.pushinteger(L, static_cast<lua_Integer>(cfg.eyeHeight));
    g_lua.setfield(L, -2, "renderHeight");
    g_lua.pushnumber(L, cfg.verticalPitchBiasDeg);
    g_lua.setfield(L, -2, "verticalPitchBiasDeg");
    return 1;
}

// Forward declarations to read cached snapshot safely
Pose6DoF GetSnapshotHmdPose(float& outIpd);
ControllerState GetSnapshotController(int handIndex);
uint32_t GetSnapshotNextEye();
EyeRenderInfo GetSnapshotEye(int eyeIndex, float& outAspect, Pose6DoF& outHmdPose);
void RecordLuaReadHmdPose(const Pose6DoF& pose);
void RecordLuaReadEyePose(int eyeIndex, const Pose6DoF& eyePose, const Pose6DoF& hmdPose);
Pose6DoF GetLastLuaReadHmdPose();
Pose6DoF GetLastLuaReadEyePose(int eyeIndex);

int Lua_GetNextEye(lua_State* L) {
    g_lua.pushinteger(L, static_cast<lua_Integer>(GetSnapshotNextEye()));
    return 1;
}

int Lua_GetEyeInfo(lua_State* L) {
    const int eyeIndex = (g_lua.gettop(L) >= 1) ? static_cast<int>(ReadLuaInt(L, 1)) : 0;
    float aspect = 16.0f / 9.0f;
    Pose6DoF snapHmd{};
    const EyeRenderInfo eye = GetSnapshotEye(eyeIndex, aspect, snapHmd);
    (void)aspect;
    RecordLuaReadEyePose(eyeIndex, eye.pose, snapHmd);

    // Balanced 124 deg H FOV (~93 deg V on 16:9) + asymmetric pitchBias (-6.7 deg) keeps
    // bottom lens coverage intact while boosting per-eye source pixel density +43% vs 132 deg.
    constexpr float fovDeg = 124.0f;
    constexpr float kRadToDeg = 57.29577951308232f;
    const float yawBiasDeg = 0.0f;
    const float asymPitchDeg = 0.5f * (eye.fov.angleUp + eye.fov.angleDown) * kRadToDeg;
    const float pitchBiasDeg = std::isfinite(asymPitchDeg)
        ? std::clamp(asymPitchDeg - 1.2f, -12.0f, 12.0f)
        : 0.0f;

    g_lua.createtable(L, 0, 6);
    g_lua.pushboolean(L, eye.pose.valid ? 1 : 0);
    g_lua.setfield(L, -2, "valid");
    PushVec3Table(L, eye.pose.pos);
    g_lua.setfield(L, -2, "pos");
    PushQuatTable(L, eye.pose.quat);
    g_lua.setfield(L, -2, "quat");
    g_lua.pushnumber(L, fovDeg);
    g_lua.setfield(L, -2, "fovDeg");
    g_lua.pushnumber(L, yawBiasDeg);
    g_lua.setfield(L, -2, "yawBiasDeg");
    g_lua.pushnumber(L, pitchBiasDeg);
    g_lua.setfield(L, -2, "pitchBiasDeg");
    return 1;
}

int Lua_GetHmdPose(lua_State* L) {
    float ipd = 0.063f;
    const Pose6DoF pose = GetSnapshotHmdPose(ipd);
    RecordLuaReadHmdPose(pose);
    g_lua.createtable(L, 0, 4);
    g_lua.pushboolean(L, pose.valid ? 1 : 0);
    g_lua.setfield(L, -2, "valid");
    PushVec3Table(L, pose.pos);
    g_lua.setfield(L, -2, "pos");
    PushQuatTable(L, pose.quat);
    g_lua.setfield(L, -2, "quat");
    g_lua.pushnumber(L, ipd);
    g_lua.setfield(L, -2, "ipd");
    return 1;
}

int Lua_GetControllerPose(lua_State* L) {
    const int handIndex = (g_lua.gettop(L) >= 1) ? static_cast<int>(ReadLuaInt(L, 1)) : 0;
    const ControllerState cs = GetSnapshotController(handIndex);
    const Pose6DoF& grip = cs.gripPose.valid ? cs.gripPose : cs.pose;
    g_lua.createtable(L, 0, 8);
    g_lua.pushboolean(L, cs.pose.valid ? 1 : 0);
    g_lua.setfield(L, -2, "valid");
    PushVec3Table(L, cs.pose.pos);
    g_lua.setfield(L, -2, "pos");
    PushQuatTable(L, cs.pose.quat);
    g_lua.setfield(L, -2, "quat");
    PushVec3Table(L, cs.linearVel);
    g_lua.setfield(L, -2, "vel");
    PushVec3Table(L, cs.angularVel);
    g_lua.setfield(L, -2, "angVel");
    g_lua.pushboolean(L, (cs.gripPose.valid || cs.pose.valid) ? 1 : 0);
    g_lua.setfield(L, -2, "gripValid");
    PushVec3Table(L, grip.pos);
    g_lua.setfield(L, -2, "gripPos");
    PushQuatTable(L, grip.quat);
    g_lua.setfield(L, -2, "gripQuat");
    return 1;
}

int Lua_GetControllerInput(lua_State* L) {
    const int handIndex = (g_lua.gettop(L) >= 1) ? static_cast<int>(ReadLuaInt(L, 1)) : 0;
    const ControllerState cs = GetSnapshotController(handIndex);
    g_lua.createtable(L, 0, 8);
    g_lua.pushnumber(L, cs.trigger);
    g_lua.setfield(L, -2, "trigger");
    g_lua.pushnumber(L, cs.grip);
    g_lua.setfield(L, -2, "grip");
    g_lua.pushnumber(L, cs.thumbstickX);
    g_lua.setfield(L, -2, "thumbstickX");
    g_lua.pushnumber(L, cs.thumbstickY);
    g_lua.setfield(L, -2, "thumbstickY");
    g_lua.pushboolean(L, cs.primaryBtn ? 1 : 0);
    g_lua.setfield(L, -2, "primaryBtn");
    g_lua.pushboolean(L, cs.secondaryBtn ? 1 : 0);
    g_lua.setfield(L, -2, "secondaryBtn");
    g_lua.pushboolean(L, cs.thumbstickClick ? 1 : 0);
    g_lua.setfield(L, -2, "thumbstickClick");
    g_lua.pushboolean(L, cs.menuBtn ? 1 : 0);
    g_lua.setfield(L, -2, "menuBtn");
    return 1;
}

int Lua_SetGameState(lua_State* L) {
    if (g_lua.gettop(L) < 1 || g_lua.type(L, 1) != kLuaTTable) {
        return 0;
    }
    VRGameToNativeState st = LuaBridge::Instance().ReadGameState();
    st.vrActive = ReadBoolField(L, 1, "vrActive", st.vrActive);
    st.renderedEye = ReadIntField(L, 1, "renderedEye", -1);
    if (HasTableField(L, 1, "cameraPos")) {
        st.cameraWorldPose.pos = ReadVec3Field(L, 1, "cameraPos", st.cameraWorldPose.pos);
        st.cameraWorldPose.quat = ReadQuatField(L, 1, "cameraQuat", st.cameraWorldPose.quat);
        st.cameraWorldPose.valid = true;
    }
    const bool hasHmdWorld = HasTableField(L, 1, "hmdWorldPos");
    if (hasHmdWorld) {
        st.hmdWorldPose.pos = ReadVec3Field(L, 1, "hmdWorldPos", st.hmdWorldPose.pos);
        st.hmdWorldPose.quat = ReadQuatField(L, 1, "hmdWorldQuat", st.hmdWorldPose.quat);
        st.hmdWorldPose.valid = true;
    } else if (st.cameraWorldPose.valid) {
        st.hmdWorldPose = st.cameraWorldPose;
    }
    const float rawFov = ReadFloatField(L, 1, "cameraFovDeg", st.cameraFovDeg);
    st.cameraFovDeg = std::isfinite(rawFov) ? std::clamp(rawFov, 60.0f, 150.0f) : 132.0f;
    st.cameraPitchBiasDeg = ReadFloatField(L, 1, "cameraPitchBiasDeg", 0.0f);
    if (!hasHmdWorld && (st.renderedEye == 0 || st.renderedEye == 1)) {
        const Pose6DoF readEye = GetLastLuaReadEyePose(st.renderedEye);
        st.hmdPoseAtLuaTick = readEye.valid ? readEye : GetLastLuaReadHmdPose();
    } else {
        st.hmdPoseAtLuaTick = GetLastLuaReadHmdPose();
    }
    st.nearClip = std::max(0.01f, ReadFloatField(L, 1, "nearClip", st.nearClip));
    st.farClip = std::max(st.nearClip + 1.0f, ReadFloatField(L, 1, "farClip", st.farClip));

    if (HasTableField(L, 1, "leftHandWorldPos")) {
        st.handWorldPoses[0].pos = ReadVec3Field(L, 1, "leftHandWorldPos", st.handWorldPoses[0].pos);
        st.handWorldPoses[0].quat = ReadQuatField(L, 1, "leftHandWorldQuat", st.handWorldPoses[0].quat);
        st.handWorldPoses[0].valid = true;
    }

    if (HasTableField(L, 1, "rightHandWorldPos")) {
        st.handWorldPoses[1].pos = ReadVec3Field(L, 1, "rightHandWorldPos", st.handWorldPoses[1].pos);
        st.handWorldPoses[1].quat = ReadQuatField(L, 1, "rightHandWorldQuat", st.handWorldPoses[1].quat);
        st.handWorldPoses[1].valid = true;
    }

    auto clampFinite = [](float v, float lo, float hi, float fallback) -> float {
        if (!std::isfinite(v)) return fallback;
        return std::clamp(v, lo, hi);
    };

    st.toolId = ReadIntField(L, 1, "toolId", st.toolId);
    st.laserActive = ReadBoolField(L, 1, "laserActive", st.laserActive);
    st.laserLength = clampFinite(ReadFloatField(L, 1, "laserLength", st.laserLength), 0.0f, 100.0f, 15.0f);
    st.uiOverlayVisible = ReadBoolField(L, 1, "uiOverlayVisible", st.uiOverlayVisible);
    st.comfortVignette = clampFinite(ReadFloatField(L, 1, "comfortVignette", st.comfortVignette), 0.0f, 1.0f, 0.0f);
    st.stereoStrength = clampFinite(ReadFloatField(L, 1, "stereoStrength", st.stereoStrength), 0.0f, 1.5f, 1.0f);
    st.renderScale = clampFinite(ReadFloatField(L, 1, "renderScale", st.renderScale), 0.55f, 1.0f, 1.0f);
    st.leftHolding = ReadBoolField(L, 1, "leftHolding", st.leftHolding);
    st.rightHolding = ReadBoolField(L, 1, "rightHolding", st.rightHolding);
    st.hudQuadEnabled = ReadBoolField(L, 1, "hudQuadEnabled", st.hudQuadEnabled);

    st.worldScreenActive = ReadBoolField(L, 1, "worldScreenActive", false);
    st.worldScreenHandle = st.worldScreenActive ? ReadIntField(L, 1, "worldScreenHandle", 0) : 0;
    st.worldScreenRectValid = st.worldScreenActive && ReadBoolField(L, 1, "worldScreenRectValid", false);
    if (st.worldScreenRectValid) {
        const float u0 = clampFinite(ReadFloatField(L, 1, "worldScreenU0", 0.0f), 0.0f, 1.0f, 0.0f);
        const float v0 = clampFinite(ReadFloatField(L, 1, "worldScreenV0", 0.0f), 0.0f, 1.0f, 0.0f);
        const float u1 = clampFinite(ReadFloatField(L, 1, "worldScreenU1", 1.0f), 0.0f, 1.0f, 1.0f);
        const float v1 = clampFinite(ReadFloatField(L, 1, "worldScreenV1", 1.0f), 0.0f, 1.0f, 1.0f);
        if ((u1 - u0) >= 0.12f && (v1 - v0) >= 0.12f) {
            st.worldScreenRect[0] = u0;
            st.worldScreenRect[1] = v0;
            st.worldScreenRect[2] = u1;
            st.worldScreenRect[3] = v1;
        } else {
            st.worldScreenRectValid = false;
        }
    }
    if (!st.worldScreenRectValid) {
        st.worldScreenRect[0] = 0.0f;
        st.worldScreenRect[1] = 0.0f;
        st.worldScreenRect[2] = 1.0f;
        st.worldScreenRect[3] = 1.0f;
    }

    g_activeWorldScreenHandle.store(st.worldScreenActive ? st.worldScreenHandle : 0, std::memory_order_release);
    TryHookUiScreenCursorOnce(L);

    LuaBridge::Instance().SetGameState(st);
    return 0;
}

int Lua_TriggerHaptic(lua_State* L) {
    const int argc = g_lua.gettop(L);
    auto isNumArg = [&](int idx) -> bool {
        return argc >= idx && g_lua.type(L, idx) == kLuaTNumber;
    };
    const int handIndex = isNumArg(1) ? static_cast<int>(ReadLuaInt(L, 1)) : 1;
    const float rawAmp = isNumArg(2) ? static_cast<float>(ReadLuaNumber(L, 2)) : 0.5f;
    const float rawDur = isNumArg(3) ? static_cast<float>(ReadLuaNumber(L, 3)) : 0.05f;
    const float rawFreq = isNumArg(4) ? static_cast<float>(ReadLuaNumber(L, 4)) : 0.0f;

    const float amplitude = std::isfinite(rawAmp) ? std::clamp(rawAmp, 0.0f, 1.0f) : 0.0f;
    const float durationSec = std::isfinite(rawDur) ? std::clamp(rawDur, 0.005f, 0.5f) : 0.05f;
    const float freqHz = (std::isfinite(rawFreq) && rawFreq > 0.0f)
        ? std::clamp(rawFreq, 1.0f, 320.0f)
        : 0.0f;

    OpenXRBridge::Instance().QueueHapticPulse(handIndex, amplitude, durationSec, freqHz);
    return 0;
}

bool IsCurrentProcessForeground() {
    HWND fg = GetForegroundWindow();
    if (!fg) return false;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    return pid == GetCurrentProcessId();
}

int Lua_ToggleMap(lua_State* L) {
    (void)L;
    if (!IsCurrentProcessForeground()) {
        g_lua.pushboolean(L, 0);
        return 1;
    }
    INPUT inps[2]{};
    const WORD scan = static_cast<WORD>(MapVirtualKeyW(VK_TAB, MAPVK_VK_TO_VSC));
    inps[0].type = INPUT_KEYBOARD;
    inps[0].ki.wVk = VK_TAB;
    inps[0].ki.wScan = scan;
    inps[0].ki.dwFlags = 0u;
    inps[1].type = INPUT_KEYBOARD;
    inps[1].ki.wVk = VK_TAB;
    inps[1].ki.wScan = scan;
    inps[1].ki.dwFlags = KEYEVENTF_KEYUP;
    SendInput(2, inps, sizeof(INPUT));
    g_lua.pushboolean(L, 1);
    return 1;
}

int Lua_TriggerPrimaryClick(lua_State* L) {
    (void)L;
    if (!IsCurrentProcessForeground()) {
        g_lua.pushboolean(L, 0);
        return 1;
    }
    INPUT inps[2]{};
    inps[0].type = INPUT_MOUSE;
    inps[0].mi.dwFlags = MOUSEEVENTF_LEFTDOWN;
    inps[1].type = INPUT_MOUSE;
    inps[1].mi.dwFlags = MOUSEEVENTF_LEFTUP;
    SendInput(2, inps, sizeof(INPUT));
    g_lua.pushboolean(L, 1);
    return 1;
}

int Lua_TriggerInteractTap(lua_State* L) {
    (void)L;
    if (!IsCurrentProcessForeground()) {
        g_lua.pushboolean(L, 0);
        return 1;
    }
    INPUT inps[2]{};
    const WORD scan = static_cast<WORD>(MapVirtualKeyW('E', MAPVK_VK_TO_VSC));
    inps[0].type = INPUT_KEYBOARD;
    inps[0].ki.wVk = 'E';
    inps[0].ki.wScan = scan;
    inps[0].ki.dwFlags = 0u;
    inps[1].type = INPUT_KEYBOARD;
    inps[1].ki.wVk = 'E';
    inps[1].ki.wScan = scan;
    inps[1].ki.dwFlags = KEYEVENTF_KEYUP;
    SendInput(2, inps, sizeof(INPUT));
    g_lua.pushboolean(L, 1);
    return 1;
}

// Snapshot helpers protected by LuaBridge mutex
std::mutex g_snapshotMutex;
Pose6DoF g_snapshotHmd{};
Pose6DoF g_lastLuaReadHmd{};
std::array<Pose6DoF, 2> g_lastLuaReadEyes{};
bool g_luaReadHmdSinceSetGameState = false;
float g_snapshotIpd = 0.063f;
std::array<EyeRenderInfo, 2> g_snapshotEyes{};
std::array<ControllerState, 2> g_snapshotControllers{};
uint32_t g_snapshotNextEye = 0;
float g_snapshotAspect = 16.0f / 9.0f;

uint32_t GetSnapshotNextEye() {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    return g_snapshotNextEye;
}

EyeRenderInfo GetSnapshotEye(int eyeIndex, float& outAspect, Pose6DoF& outHmdPose) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    outAspect = g_snapshotAspect;
    outHmdPose = g_snapshotHmd;
    if (eyeIndex < 0 || eyeIndex > 1) return EyeRenderInfo{};
    return g_snapshotEyes[static_cast<size_t>(eyeIndex)];
}

Pose6DoF GetSnapshotHmdPose(float& outIpd) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    outIpd = g_snapshotIpd;
    return g_snapshotHmd;
}

void RecordLuaReadHmdPose(const Pose6DoF& pose) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    g_lastLuaReadHmd = pose;
    g_luaReadHmdSinceSetGameState = true;
}

void RecordLuaReadEyePose(int eyeIndex, const Pose6DoF& eyePose, const Pose6DoF& hmdPose) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    if (eyeIndex == 0 || eyeIndex == 1) {
        g_lastLuaReadEyes[static_cast<size_t>(eyeIndex)] = eyePose;
    }
    if (!g_luaReadHmdSinceSetGameState && hmdPose.valid) {
        g_lastLuaReadHmd = hmdPose;
    }
}

Pose6DoF GetLastLuaReadHmdPose() {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    g_luaReadHmdSinceSetGameState = false;
    return g_lastLuaReadHmd;
}

Pose6DoF GetLastLuaReadEyePose(int eyeIndex) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    g_luaReadHmdSinceSetGameState = false;
    if (eyeIndex < 0 || eyeIndex > 1) return Pose6DoF{};
    return g_lastLuaReadEyes[static_cast<size_t>(eyeIndex)];
}

ControllerState GetSnapshotController(int handIndex) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    if (handIndex < 0 || handIndex > 1) return ControllerState{};
    return g_snapshotControllers[static_cast<size_t>(handIndex)];
}

// Hooked lua_pcall / lua_pcallk to lazily inject _G.TeardownVR into Teardown's Lua VM
using PFN_lua_pcall = int (*)(lua_State*, int, int, int);
using PFN_lua_pcallk = int (*)(lua_State*, int, int, int, ptrdiff_t, void*);
PFN_lua_pcall g_origLuaPcall = nullptr;
PFN_lua_pcallk g_origLuaPcallk = nullptr;

int HookedLuaPcall(lua_State* L, int nargs, int nresults, int errfunc) {
    if (L && g_lua.resolved) {
        LuaBridge::Instance().AttachToLuaState(L);
    }
    return g_origLuaPcall(L, nargs, nresults, errfunc);
}

int HookedLuaPcallk(lua_State* L, int nargs, int nresults, int errfunc, ptrdiff_t ctx, void* k) {
    if (L && g_lua.resolved) {
        LuaBridge::Instance().AttachToLuaState(L);
    }
    return g_origLuaPcallk(L, nargs, nresults, errfunc, ctx, k);
}

bool ResolveLuaExports() {
    if (g_lua.resolved) return true;

    const char* candidates[] = {nullptr, "lua51.dll", "lua5.1.dll", "lua54.dll", "lua53.dll", "luajit.dll"};
    for (const char* modName : candidates) {
        HMODULE mod = modName ? GetModuleHandleA(modName) : GetModuleHandleA(nullptr);
        if (!mod) continue;

        auto pcallSym = reinterpret_cast<PFN_lua_pcall>(GetProcAddress(mod, "lua_pcall"));
        auto pcallkSym = reinterpret_cast<PFN_lua_pcallk>(GetProcAddress(mod, "lua_pcallk"));
        if (!pcallSym && !pcallkSym) continue;

        g_lua.pcall = pcallSym;
        g_lua.pcallk = pcallkSym;
        g_lua.isLua51 = (pcallkSym == nullptr);
        g_lua.createtable = reinterpret_cast<decltype(g_lua.createtable)>(GetProcAddress(mod, "lua_createtable"));
        g_lua.setfield = reinterpret_cast<decltype(g_lua.setfield)>(GetProcAddress(mod, "lua_setfield"));
        g_lua.getfield = reinterpret_cast<decltype(g_lua.getfield)>(GetProcAddress(mod, "lua_getfield"));
        g_lua.setglobal = reinterpret_cast<decltype(g_lua.setglobal)>(GetProcAddress(mod, "lua_setglobal"));
        g_lua.getglobal = reinterpret_cast<decltype(g_lua.getglobal)>(GetProcAddress(mod, "lua_getglobal"));
        g_lua.pushcclosure = reinterpret_cast<decltype(g_lua.pushcclosure)>(GetProcAddress(mod, "lua_pushcclosure"));
        g_lua.pushboolean = reinterpret_cast<decltype(g_lua.pushboolean)>(GetProcAddress(mod, "lua_pushboolean"));
        g_lua.pushnumber = reinterpret_cast<decltype(g_lua.pushnumber)>(GetProcAddress(mod, "lua_pushnumber"));
        g_lua.pushinteger = reinterpret_cast<decltype(g_lua.pushinteger)>(GetProcAddress(mod, "lua_pushinteger"));
        g_lua.settop = reinterpret_cast<decltype(g_lua.settop)>(GetProcAddress(mod, "lua_settop"));
        g_lua.gettop = reinterpret_cast<decltype(g_lua.gettop)>(GetProcAddress(mod, "lua_gettop"));
        g_lua.type = reinterpret_cast<decltype(g_lua.type)>(GetProcAddress(mod, "lua_type"));
        g_lua.toboolean = reinterpret_cast<decltype(g_lua.toboolean)>(GetProcAddress(mod, "lua_toboolean"));
        g_lua.tonumber = reinterpret_cast<decltype(g_lua.tonumber)>(GetProcAddress(mod, "lua_tonumber"));
        g_lua.tonumberx = reinterpret_cast<decltype(g_lua.tonumberx)>(GetProcAddress(mod, "lua_tonumberx"));
        g_lua.tointeger = reinterpret_cast<decltype(g_lua.tointeger)>(GetProcAddress(mod, "lua_tointeger"));
        g_lua.tointegerx = reinterpret_cast<decltype(g_lua.tointegerx)>(GetProcAddress(mod, "lua_tointegerx"));

        g_lua.resolved = (g_lua.createtable && g_lua.setfield && g_lua.getfield &&
                          g_lua.pushcclosure && g_lua.pushboolean && g_lua.pushnumber &&
                          g_lua.pushinteger && g_lua.settop && g_lua.gettop && g_lua.type &&
                          g_lua.toboolean && (g_lua.tonumber || g_lua.tonumberx));
        if (g_lua.resolved) {
            LogInfo("Resolved Lua C API from module '%s'", modName ? modName : "teardown.exe");
            return true;
        }
    }
    return false;
}

} // namespace

LuaBridge& LuaBridge::Instance() {
    static LuaBridge instance;
    return instance;
}

LuaBridge::~LuaBridge() {
    Shutdown();
    if (!IsProcessTerminating()) {
        delete impl_;
    }
    impl_ = nullptr;
}

bool HasStaticLua51InHost() {
    HMODULE exeMod = GetModuleHandleA(nullptr);
    if (!exeMod) return false;
    const auto* base = reinterpret_cast<const uint8_t*>(exeMod);
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) return false;
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) return false;

    const IMAGE_SECTION_HEADER* sec = IMAGE_FIRST_SECTION(nt);
    constexpr char kMarker[] = "PANIC: unprotected error";
    for (WORD i = 0; i < nt->FileHeader.NumberOfSections; ++i, ++sec) {
        if ((sec->Characteristics & IMAGE_SCN_MEM_READ) == 0) continue;
        const uint8_t* start = base + sec->VirtualAddress;
        const size_t size = sec->Misc.VirtualSize;
        if (size < sizeof(kMarker) - 1) continue;
        const uint8_t* found = std::search(start, start + size, kMarker, kMarker + sizeof(kMarker) - 1);
        if (found != start + size) {
            return true;
        }
    }
    return false;
}

bool LuaBridge::Initialize() {
    if (!impl_) {
        impl_ = new Impl();
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->initialized) {
        return true;
    }

    impl_->mappingHandle = CreateFileMappingA(
        INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
        sizeof(VRBridgeSharedMemory), kSharedMemoryName);
    const bool alreadyExists = (GetLastError() == ERROR_ALREADY_EXISTS);
    if (impl_->mappingHandle) {
        void* view = MapViewOfFile(impl_->mappingHandle, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(VRBridgeSharedMemory));
        if (view) {
            auto* mapped = static_cast<VRBridgeSharedMemory*>(view);
            if (!alreadyExists || mapped->magic != kBridgeMagic || mapped->version != kBridgeProtocolVersion) {
                // Placement-new avoids memset UB on non-trivially-copyable std::atomic members.
                impl_->shm = new (view) VRBridgeSharedMemory();
            } else {
                impl_->shm = mapped;
            }
            impl_->shm->nativeAvailable = 1;
            impl_->shm->cameraFovDeg = 107.5f;
            impl_->shm->nearClip = 0.05f;
            impl_->shm->farClip = 500.0f;
            impl_->shm->laserLength = 15.0f;
            LogInfo("Shared memory '%s' mapped (%zu bytes)", kSharedMemoryName, sizeof(VRBridgeSharedMemory));
        }
    }

#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
    if (ResolveLuaExports()) {
        MH_Initialize();
        if (g_lua.pcall) {
            if (MH_CreateHook(reinterpret_cast<void*>(g_lua.pcall),
                              reinterpret_cast<void*>(&HookedLuaPcall),
                              reinterpret_cast<void**>(&g_origLuaPcall)) == MH_OK) {
                MH_EnableHook(reinterpret_cast<void*>(g_lua.pcall));
                impl_->hooksInstalled = true;
            }
        } else if (g_lua.pcallk) {
            if (MH_CreateHook(reinterpret_cast<void*>(g_lua.pcallk),
                              reinterpret_cast<void*>(&HookedLuaPcallk),
                              reinterpret_cast<void**>(&g_origLuaPcallk)) == MH_OK) {
                MH_EnableHook(reinterpret_cast<void*>(g_lua.pcallk));
                impl_->hooksInstalled = true;
            }
        }
        if (impl_->hooksInstalled) {
            LogInfo("Lua VM pcall hook installed for _G.TeardownVR injection");
        }
    } else if (HasStaticLua51InHost()) {
        LogInfo("Detected statically linked Lua 5.1 in teardown.exe with no exported lua_* symbols; "
                "_G.TeardownVR VM injection requires build-specific Lua C-API signatures. "
                "Using SharedMemory '%s' + Lua mock fallback.", kSharedMemoryName);
    } else {
        LogInfo("Lua C API exports not found; relying on SharedMemory '%s'", kSharedMemoryName);
    }
#endif

    impl_->initialized = true;
    return true;
}

void LuaBridge::Shutdown() {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
#if defined(TDVR_HAS_MINHOOK) && TDVR_HAS_MINHOOK
    if (impl_->hooksInstalled && !IsProcessTerminating()) {
        if (g_lua.pcall) MH_DisableHook(reinterpret_cast<void*>(g_lua.pcall));
        if (g_lua.pcallk) MH_DisableHook(reinterpret_cast<void*>(g_lua.pcallk));
    }
    if (g_intLua51.hooked && !IsProcessTerminating()) {
        if (g_intLua51.baseOpen) MH_DisableHook(reinterpret_cast<void*>(g_intLua51.baseOpen));
        g_intLua51.hooked = false;
    }
    if (g_uiScreenApi.hooked && !IsProcessTerminating()) {
        if (g_uiScreenApi.uiGetScreen) MH_DisableHook(reinterpret_cast<void*>(g_uiScreenApi.uiGetScreen));
        g_uiScreenApi.hooked = false;
    }
    impl_->hooksInstalled = false;
#endif
    if (impl_->shm) {
        impl_->shm->nativeAvailable = 0;
        UnmapViewOfFile(impl_->shm);
        impl_->shm = nullptr;
    }
    if (impl_->mappingHandle) {
        CloseHandle(impl_->mappingHandle);
        impl_->mappingHandle = nullptr;
    }
    impl_->initialized = false;
}

void LuaBridge::AttachToLuaState(lua_State* L) {
    if (!impl_ || !L || !g_lua.resolved) return;

    // Fast check if _G.TeardownVR is already registered on this Lua state
    GetGlobalTable(L, "TeardownVR");
    const bool alreadyPresent = (g_lua.type(L, -1) == kLuaTTable);
    g_lua.settop(L, -2);
    if (alreadyPresent) return;

    g_lua.createtable(L, 0, 11);
    auto bindFn = [&](const char* name, lua_CFunction fn) {
        if (g_lua.useAuxOpen && g_lua.auxopen) {
            g_lua.auxopen(L, name, fn, fn);
        } else {
            g_lua.pushcclosure(L, fn, 0);
            g_lua.setfield(L, -2, name);
        }
    };

    bindFn("IsAvailable", &Lua_IsAvailable);
    bindFn("IsSessionActive", &Lua_IsSessionActive);
    bindFn("GetProtocolVersion", &Lua_GetProtocolVersion);
    bindFn("GetConfig", &Lua_GetConfig);
    bindFn("GetHmdPose", &Lua_GetHmdPose);
    bindFn("GetControllerPose", &Lua_GetControllerPose);
    bindFn("GetControllerInput", &Lua_GetControllerInput);
    bindFn("SetGameState", &Lua_SetGameState);
    bindFn("TriggerHaptic", &Lua_TriggerHaptic);
    bindFn("ToggleMap", &Lua_ToggleMap);
    bindFn("TriggerPrimaryClick", &Lua_TriggerPrimaryClick);
    bindFn("TriggerInteractTap", &Lua_TriggerInteractTap);
    bindFn("GetNextEye", &Lua_GetNextEye);
    bindFn("GetEyeInfo", &Lua_GetEyeInfo);

    SetGlobalTable(L, "TeardownVR");

    static std::atomic<uint32_t> s_attachCount{0};
    const uint32_t count = ++s_attachCount;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->attachedState != L) {
        impl_->attachedState = L;
        if (count <= 12) {
            LogInfo("Injected _G.TeardownVR into Lua 5.1 VM state %p (#%u)", static_cast<void*>(L), count);
        }
    }
}

void LuaBridge::PublishNativeState(bool sessionActive,
                                     bool sessionFocused,
                                     const OpenXRConfig& config,
                                     const Pose6DoF& centerEyePose,
                                     const std::array<EyeRenderInfo, 2>& eyes,
                                     const std::array<ControllerState, 2>& controllers,
                                     uint32_t nextRenderEye,
                                     float desktopAspect) {
    {
        std::lock_guard<std::mutex> snapLock(g_snapshotMutex);
        g_snapshotHmd = centerEyePose;
        g_snapshotIpd = config.ipdMeters;
        g_snapshotEyes = eyes;
        g_snapshotControllers = controllers;
        g_snapshotNextEye = (nextRenderEye & 1u);
        g_snapshotAspect = std::max(0.5f, desktopAspect);
    }

    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->sessionActive = sessionActive;
    impl_->sessionFocused = sessionFocused;
    impl_->config = config;
    impl_->hmdCenterPose = centerEyePose;
    impl_->controllers = controllers;

    VRBridgeSharedMemory* shm = impl_->ActiveShm();
    const uint32_t seq = shm->nativeSeq.load(std::memory_order_relaxed);
    shm->nativeSeq.store(seq + 1u, std::memory_order_release); // odd = writing
    std::atomic_thread_fence(std::memory_order_release);
    shm->nativeAvailable = 1;
    shm->sessionActive = sessionActive ? 1 : 0;
    shm->sessionFocused = sessionFocused ? 1 : 0;
    shm->config = config;
    shm->hmdCenterPose = centerEyePose;
    shm->controllers = controllers;
    shm->nativeSeq.store(seq + 2u, std::memory_order_release); // even = stable
}

void LuaBridge::SetGameState(const VRGameToNativeState& state) {
    if (!impl_) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    VRGameToNativeState sanitized = state;
    sanitized.comfortVignette = std::isfinite(sanitized.comfortVignette)
        ? std::clamp(sanitized.comfortVignette, 0.0f, 1.0f) : 0.0f;
    sanitized.stereoStrength = std::isfinite(sanitized.stereoStrength)
        ? std::clamp(sanitized.stereoStrength, 0.0f, 1.5f) : 1.0f;
    sanitized.renderScale = std::isfinite(sanitized.renderScale)
        ? std::clamp(sanitized.renderScale, 0.55f, 1.0f) : 1.0f;
    impl_->gameState = sanitized;

    VRBridgeSharedMemory* shm = impl_->ActiveShm();
    const uint32_t seq = shm->gameSeq.load(std::memory_order_relaxed);
    shm->gameSeq.store(seq + 1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_release);
    shm->vrActive = sanitized.vrActive ? 1 : 0;
    shm->cameraWorldPose = sanitized.cameraWorldPose;
    shm->cameraFovDeg = sanitized.cameraFovDeg;
    shm->nearClip = sanitized.nearClip;
    shm->farClip = sanitized.farClip;
    shm->handWorldPoses = sanitized.handWorldPoses;
    shm->toolId = sanitized.toolId;
    shm->laserActive = sanitized.laserActive ? 1 : 0;
    shm->laserLength = sanitized.laserLength;
    shm->uiOverlayVisible = sanitized.uiOverlayVisible ? 1 : 0;
    shm->gameSeq.store(seq + 2u, std::memory_order_release);
}

VRGameToNativeState LuaBridge::ReadGameState() const {
    if (!impl_) return VRGameToNativeState{};
    std::lock_guard<std::mutex> lock(impl_->mutex);

    // If an external process updated gameSeq in shared memory, ingest it cleanly via bounded seqlock retry.
    const VRBridgeSharedMemory* shm = impl_->shm;
    if (shm) {
        for (int attempt = 0; attempt < 4; ++attempt) {
            const uint32_t s1 = shm->gameSeq.load(std::memory_order_acquire);
            if (s1 == 0u) {
                break;
            }
            if ((s1 & 1u) != 0u) {
                YieldProcessor();
                continue;
            }
            VRGameToNativeState external{};
            external.vrActive = (shm->vrActive != 0);
            external.renderedEye = impl_->gameState.renderedEye;
            external.cameraWorldPose = shm->cameraWorldPose;
            external.hmdWorldPose = impl_->gameState.hmdWorldPose;
            external.hmdPoseAtLuaTick = impl_->gameState.hmdPoseAtLuaTick;
            external.cameraFovDeg = shm->cameraFovDeg;
            external.cameraPitchBiasDeg = impl_->gameState.cameraPitchBiasDeg;
            external.nearClip = shm->nearClip;
            external.farClip = shm->farClip;
            external.handWorldPoses = shm->handWorldPoses;
            external.toolId = shm->toolId;
            external.laserActive = (shm->laserActive != 0);
            external.laserLength = shm->laserLength;
            external.uiOverlayVisible = (shm->uiOverlayVisible != 0);
            external.comfortVignette = impl_->gameState.comfortVignette;
            external.stereoStrength = impl_->gameState.stereoStrength;
            external.renderScale = impl_->gameState.renderScale;
            external.leftHolding = impl_->gameState.leftHolding;
            external.rightHolding = impl_->gameState.rightHolding;
            external.hudQuadEnabled = impl_->gameState.hudQuadEnabled;
            external.worldScreenActive = impl_->gameState.worldScreenActive;
            external.worldScreenHandle = impl_->gameState.worldScreenHandle;
            std::memcpy(external.worldScreenRect, impl_->gameState.worldScreenRect, sizeof(external.worldScreenRect));
            external.worldScreenRectValid = impl_->gameState.worldScreenRectValid;
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t s2 = shm->gameSeq.load(std::memory_order_acquire);
            if (s1 == s2) {
                return external;
            }
        }
    }
    return impl_->gameState;
}

WorldScreenCursorSnapshot LuaBridge::ReadWorldScreenCursor() const {
    std::lock_guard<std::mutex> lock(g_worldScreenCursorMutex);
    return g_worldScreenCursor;
}

namespace {

bool IsReadableMemory(const void* addr, size_t len) {
    if (!addr || len == 0) return false;
    auto cur = reinterpret_cast<uintptr_t>(addr);
    size_t remaining = len;
    while (remaining > 0) {
        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<const void*>(cur), &mbi, sizeof(mbi)) == 0) {
            return false;
        }
        if (mbi.State != MEM_COMMIT) {
            return false;
        }
        const DWORD prot = mbi.Protect;
        if ((prot & (PAGE_GUARD | PAGE_NOACCESS)) != 0) {
            return false;
        }
        const DWORD baseProt = prot & 0xFFu;
        const bool readable =
            baseProt == PAGE_READONLY ||
            baseProt == PAGE_READWRITE ||
            baseProt == PAGE_WRITECOPY ||
            baseProt == PAGE_EXECUTE_READ ||
            baseProt == PAGE_EXECUTE_READWRITE ||
            baseProt == PAGE_EXECUTE_WRITECOPY;
        if (!readable) {
            return false;
        }
        const auto regionEnd = reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize;
        if (regionEnd <= cur) {
            return false;
        }
        const size_t avail = regionEnd - cur;
        if (avail >= remaining) {
            return true;
        }
        cur = regionEnd;
        remaining -= avail;
    }
    return true;
}

const uint8_t* FindExactCStringInRange(const uint8_t* start, size_t size, const char* needle) {
    const size_t nlen = std::strlen(needle);
    if (nlen == 0 || size < nlen + 1) return nullptr;
    const uint8_t* cur = start;
    const uint8_t* end = start + size;
    while (cur < end) {
        const uint8_t* found = std::search(cur, end,
                                           reinterpret_cast<const uint8_t*>(needle),
                                           reinterpret_cast<const uint8_t*>(needle) + nlen);
        if (found == end) return nullptr;
        const bool startBoundary = (found == start) || (*(found - 1) == 0);
        const bool endBoundary = (found + nlen < end) && (*(found + nlen) == 0);
        if (startBoundary && endBoundary) {
            return found;
        }
        cur = found + 1;
    }
    return nullptr;
}

const uint8_t* FindBytesInRange(const uint8_t* start, size_t size, const uint8_t* pat, size_t patLen) {
    if (patLen == 0 || size < patLen) return nullptr;
    const uint8_t* found = std::search(start, start + size, pat, pat + patLen);
    return (found == start + size) ? nullptr : found;
}

uintptr_t DecodeRel32Target(const uint8_t* dispAddr) {
    int32_t disp = 0;
    std::memcpy(&disp, dispAddr, 4);
    const uintptr_t nextRip = reinterpret_cast<uintptr_t>(dispAddr + 4);
    return static_cast<uintptr_t>(static_cast<intptr_t>(nextRip) + static_cast<intptr_t>(disp));
}

} // namespace

void LuaBridge::TryHookInternalLua51Once() {
    static std::atomic<bool> s_attempted{false};
    if (s_attempted.exchange(true, std::memory_order_acq_rel)) {
        return;
    }

    if (g_lua.resolved) {
        return;
    }

#if !defined(TDVR_HAS_MINHOOK) || !TDVR_HAS_MINHOOK
    LogError("Lua51Hook: MinHook disabled");
    return;
#else
    HMODULE exeMod = GetModuleHandleW(nullptr);
    if (!exeMod) return;

    const auto* base = reinterpret_cast<const uint8_t*>(exeMod);
    const auto baseVA = reinterpret_cast<uintptr_t>(base);
    if (!IsReadableMemory(base, sizeof(IMAGE_DOS_HEADER))) return;

    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew <= 0 || dos->e_lfanew > 0x100000) return;

    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
    if (!IsReadableMemory(nt, sizeof(IMAGE_NT_HEADERS)) || nt->Signature != IMAGE_NT_SIGNATURE) return;

    const size_t imageSize = nt->OptionalHeader.SizeOfImage;
    const WORD numSections = nt->FileHeader.NumberOfSections;
    const IMAGE_SECTION_HEADER* sections = IMAGE_FIRST_SECTION(nt);
    if (!IsReadableMemory(sections, sizeof(IMAGE_SECTION_HEADER) * numSections)) return;

    const uint8_t* textPtr = nullptr;
    size_t textSize = 0;
    const uint8_t* rdataPtr = nullptr;
    size_t rdataSize = 0;

    for (WORD i = 0; i < numSections; ++i) {
        char secName[9]{};
        std::memcpy(secName, sections[i].Name, 8);
        const uint32_t rva = sections[i].VirtualAddress;
        const size_t vsize = sections[i].Misc.VirtualSize ? sections[i].Misc.VirtualSize : sections[i].SizeOfRawData;
        if (vsize == 0 || rva >= imageSize) continue;
        const size_t clamped = std::min(vsize, imageSize - rva);
        const uint8_t* ptr = base + rva;
        if (std::strcmp(secName, ".text") == 0) {
            textPtr = ptr;
            textSize = clamped;
        } else if (std::strcmp(secName, ".rdata") == 0) {
            rdataPtr = ptr;
            rdataSize = clamped;
        }
    }

    if (!textPtr || !rdataPtr || !IsReadableMemory(textPtr, textSize) || !IsReadableMemory(rdataPtr, rdataSize)) {
        LogError("Lua51Hook: .text or .rdata unreadable");
        return;
    }

    const uint8_t* strLua51 = FindExactCStringInRange(rdataPtr, rdataSize, "Lua 5.1");
    const uint8_t* strGlobalG = FindExactCStringInRange(rdataPtr, rdataSize, "_G");
    if (!strLua51 || !strGlobalG) {
        LogError("Lua51Hook: required strings ('Lua 5.1' / '_G') not found in .rdata");
        return;
    }
    const auto vaLua51 = reinterpret_cast<uintptr_t>(strLua51);
    const auto vaGlobalG = reinterpret_cast<uintptr_t>(strGlobalG);

    const auto textBeginVA = reinterpret_cast<uintptr_t>(textPtr);
    const auto textEndVA = textBeginVA + textSize;
    auto inText = [&](uintptr_t va) -> bool {
        return va >= textBeginVA && va + 16 <= textEndVA && IsReadableMemory(reinterpret_cast<const void*>(va), 16);
    };

    // 1. Find LEA rdx, ["Lua 5.1"] inside base_open: 48 8D 15 <disp32> 41 B8 07 00 00 00 48 8B CB E8 <newlstr>
    const uint8_t* lua51Lea = nullptr;
    for (size_t i = 0; i + 24 <= textSize; ++i) {
        if (textPtr[i] == 0x48 && textPtr[i + 1] == 0x8D && textPtr[i + 2] == 0x15) {
            if (DecodeRel32Target(textPtr + i + 3) == vaLua51) {
                lua51Lea = textPtr + i;
                break;
            }
        }
    }
    if (!lua51Lea) {
        LogError("Lua51Hook: LEA 'Lua 5.1' not found in .text");
        return;
    }

    // 2. Resolve luaS_newlstr immediately following LEA "Lua 5.1"
    uintptr_t vaNewLStr = 0;
    if (lua51Lea[7] == 0x41 && lua51Lea[8] == 0xB8 && lua51Lea[9] == 0x07 && lua51Lea[16] == 0xE8) {
        vaNewLStr = DecodeRel32Target(lua51Lea + 17);
    }

    // 3. Resolve luaV_settable: 48 8D 53 78 C7 44 24 28 04 00 00 00 48 8B CB E8 <settable>
    uintptr_t vaSetTable = 0;
    const uint8_t* setTableAfter = nullptr;
    {
        static constexpr uint8_t kPat[] = {
            0x48, 0x8D, 0x53, 0x78, 0xC7, 0x44, 0x24, 0x28, 0x04, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xCB, 0xE8
        };
        const size_t avail = std::min<size_t>(140, static_cast<size_t>((textPtr + textSize) - lua51Lea));
        if (const uint8_t* m = FindBytesInRange(lua51Lea, avail, kPat, sizeof(kPat))) {
            vaSetTable = DecodeRel32Target(m + sizeof(kPat));
            setTableAfter = m + sizeof(kPat) + 4;
        }
    }

    // 4. Resolve auxopen right after settable: 48 8B CB 48 8D 15 ?? ?? ?? ?? E8 <auxopen>
    uintptr_t vaAuxOpen = 0;
    const uint8_t* auxOpenAfter = nullptr;
    if (setTableAfter) {
        const size_t avail = std::min<size_t>(64, static_cast<size_t>((textPtr + textSize) - setTableAfter));
        for (size_t i = 0; i + 15 <= avail; ++i) {
            if (setTableAfter[i] == 0x48 && setTableAfter[i + 1] == 0x8B && setTableAfter[i + 2] == 0xCB &&
                setTableAfter[i + 3] == 0x48 && setTableAfter[i + 4] == 0x8D && setTableAfter[i + 5] == 0x15 &&
                setTableAfter[i + 10] == 0xE8) {
                vaAuxOpen = DecodeRel32Target(setTableAfter + i + 11);
                auxOpenAfter = setTableAfter + i + 15;
                break;
            }
        }
    }

    // 5. Resolve luaH_new right after auxopen: 33 D2 41 B8 01 00 00 00 48 8B CB E8 <newtable>
    uintptr_t vaNewTable = 0;
    if (auxOpenAfter) {
        static constexpr uint8_t kPat[] = {
            0x33, 0xD2, 0x41, 0xB8, 0x01, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xCB, 0xE8
        };
        const size_t avail = std::min<size_t>(128, static_cast<size_t>((textPtr + textSize) - auxOpenAfter));
        if (const uint8_t* m = FindBytesInRange(auxOpenAfter, avail, kPat, sizeof(kPat))) {
            vaNewTable = DecodeRel32Target(m + sizeof(kPat));
        }
    }

    // 6. Resolve index2adr before LEA "Lua 5.1": 48 83 43 10 10 4D 8B 16 E8 <index2adr>
    uintptr_t vaIndex2Adr = 0;
    {
        static constexpr uint8_t kPat[] = {
            0x48, 0x83, 0x43, 0x10, 0x10, 0x4D, 0x8B, 0x16, 0xE8
        };
        const size_t back = std::min<size_t>(220, static_cast<size_t>(lua51Lea - textPtr));
        if (const uint8_t* m = FindBytesInRange(lua51Lea - back, back, kPat, sizeof(kPat))) {
            vaIndex2Adr = DecodeRel32Target(m + sizeof(kPat));
        }
    }

    // 7. Find LEA "_G" occurrences before LEA "Lua 5.1" to locate base_open, luaV_gettable & luaO_nilobject_
    uintptr_t vaBaseOpen = 0;
    uintptr_t vaGetTable = 0;
    uintptr_t vaNilObject = 0;
    {
        const size_t back = std::min<size_t>(0x400, static_cast<size_t>(lua51Lea - textPtr));
        const uint8_t* scanStart = lua51Lea - back;
        std::vector<const uint8_t*> gLeas;
        for (size_t i = 0; i + 7 <= back; ++i) {
            if (scanStart[i] == 0x48 && scanStart[i + 1] == 0x8D && scanStart[i + 2] == 0x15) {
                if (DecodeRel32Target(scanStart + i + 3) == vaGlobalG) {
                    gLeas.push_back(scanStart + i);
                }
            }
        }

        // First LEA "_G" sits right after base_open prologue (preceded by 0xCC padding)
        if (!gLeas.empty()) {
            const uint8_t* firstG = gLeas[0];
            const size_t proBack = std::min<size_t>(64, static_cast<size_t>(firstG - textPtr));
            for (size_t b = 1; b + 1 <= proBack; ++b) {
                if (firstG[-static_cast<ptrdiff_t>(b)] == 0xCC) {
                    vaBaseOpen = reinterpret_cast<uintptr_t>(firstG - b + 1);
                    break;
                }
            }
        }

        // Second LEA "_G" is followed by luaV_gettable and LEA rax, [luaO_nilobject_]
        if (gLeas.size() >= 2) {
            static constexpr uint8_t kGetPat[] = {
                0xC7, 0x44, 0x24, 0x28, 0x04, 0x00, 0x00, 0x00, 0xE8
            };
            const uint8_t* secondG = gLeas[1];
            const size_t avail = std::min<size_t>(80, static_cast<size_t>((textPtr + textSize) - secondG));
            if (const uint8_t* m = FindBytesInRange(secondG, avail, kGetPat, sizeof(kGetPat))) {
                vaGetTable = DecodeRel32Target(m + sizeof(kGetPat));
                const uint8_t* afterGet = m + sizeof(kGetPat) + 4;
                if (afterGet + 11 <= textPtr + textSize &&
                    afterGet[0] == 0x48 && afterGet[1] == 0x8B && afterGet[2] == 0x53 && afterGet[3] == 0x10 &&
                    afterGet[4] == 0x48 && afterGet[5] == 0x8D && afterGet[6] == 0x05) {
                    const uintptr_t candNil = DecodeRel32Target(afterGet + 7);
                    if (candNil >= baseVA && candNil + sizeof(Lua51TValue) <= baseVA + imageSize &&
                        IsReadableMemory(reinterpret_cast<const void*>(candNil), sizeof(Lua51TValue))) {
                        vaNilObject = candNil;
                    }
                }
            }
        }
    }

    LogInfo("Lua51Hook resolved RVAs: base_open=0x%llx newlstr=0x%llx newtable=0x%llx settable=0x%llx gettable=0x%llx index2adr=0x%llx auxopen=0x%llx nilObj=0x%llx",
            static_cast<unsigned long long>(vaBaseOpen ? vaBaseOpen - baseVA : 0),
            static_cast<unsigned long long>(vaNewLStr ? vaNewLStr - baseVA : 0),
            static_cast<unsigned long long>(vaNewTable ? vaNewTable - baseVA : 0),
            static_cast<unsigned long long>(vaSetTable ? vaSetTable - baseVA : 0),
            static_cast<unsigned long long>(vaGetTable ? vaGetTable - baseVA : 0),
            static_cast<unsigned long long>(vaIndex2Adr ? vaIndex2Adr - baseVA : 0),
            static_cast<unsigned long long>(vaAuxOpen ? vaAuxOpen - baseVA : 0),
            static_cast<unsigned long long>(vaNilObject ? vaNilObject - baseVA : 0));

    if (!inText(vaBaseOpen) || !inText(vaNewLStr) || !inText(vaNewTable) ||
        !inText(vaSetTable) || !inText(vaGetTable) || !inText(vaIndex2Adr) || !inText(vaAuxOpen)) {
        LogError("Lua51Hook: incomplete/invalid internal Lua 5.1 resolution; skipping hook");
        return;
    }

    g_intLua51.baseOpen = reinterpret_cast<PFN_BaseOpen>(vaBaseOpen);
    g_intLua51.newlstr = reinterpret_cast<PFN_LuaS_NewLStr>(vaNewLStr);
    g_intLua51.newtable = reinterpret_cast<PFN_LuaH_New>(vaNewTable);
    g_intLua51.settable = reinterpret_cast<PFN_LuaV_SetTable>(vaSetTable);
    g_intLua51.gettable = reinterpret_cast<PFN_LuaV_GetTable>(vaGetTable);
    g_intLua51.index2adr = reinterpret_cast<PFN_Index2Adr>(vaIndex2Adr);
    g_intLua51.auxopen = reinterpret_cast<PFN_AuxOpen>(vaAuxOpen);
    g_intLua51.nilObject = reinterpret_cast<const Lua51TValue*>(vaNilObject);
    g_intLua51.resolved = true;

    g_lua.isLua51 = true;
    g_lua.useAuxOpen = true;
    g_lua.createtable = &IntLua_CreateTable;
    g_lua.setfield = &IntLua_SetField;
    g_lua.getfield = &IntLua_GetField;
    g_lua.setglobal = nullptr;
    g_lua.getglobal = nullptr;
    g_lua.auxopen = g_intLua51.auxopen;
    g_lua.pushboolean = &IntLua_PushBoolean;
    g_lua.pushnumber = &IntLua_PushNumber;
    g_lua.pushinteger = &IntLua_PushInteger;
    g_lua.settop = &IntLua_SetTop;
    g_lua.gettop = &IntLua_GetTop;
    g_lua.type = &IntLua_Type;
    g_lua.toboolean = &IntLua_ToBoolean;
    g_lua.tonumber = &IntLua_ToNumber;
    g_lua.tointeger = &IntLua_ToInteger;
    g_lua.resolved = true;

    MH_Initialize();
    const MH_STATUS createSt = MH_CreateHook(
        reinterpret_cast<void*>(g_intLua51.baseOpen),
        reinterpret_cast<void*>(&HookedBaseOpen),
        reinterpret_cast<void**>(&g_intLua51.origBaseOpen));
    if (createSt == MH_OK && MH_EnableHook(reinterpret_cast<void*>(g_intLua51.baseOpen)) == MH_OK) {
        g_intLua51.hooked = true;
        LogInfo("Lua51Hook: hooked base_open successfully; _G.TeardownVR will be injected into every new Lua VM");
    } else {
        LogError("Lua51Hook: MH_CreateHook/EnableHook on base_open failed (status=%d)", static_cast<int>(createSt));
    }
#endif
}

} // namespace tdvr
