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

#include <cstdint>

namespace tdvr {

class D3D12Hook {
public:
    static D3D12Hook& Instance();

    bool Initialize();
    void Shutdown();

    // Called from dxgi_proxy when Teardown creates a DXGI factory
    void OnDxgiFactoryCreated(IUnknown* factory);

    bool IsHooked() const;

    struct Impl;

private:
    D3D12Hook() = default;
    ~D3D12Hook();
    D3D12Hook(const D3D12Hook&) = delete;
    D3D12Hook& operator=(const D3D12Hook&) = delete;

    Impl* impl_ = nullptr;
};

} // namespace tdvr
