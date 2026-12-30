// depth_reproject.hlsl
// Compute shader for single-eye -> stereo pair depth-based reprojection
// with foreground/background-aware disocclusion hole-filling and disparity clamping.
//
// Target profile: cs_5_1 (compatible with fxc /T cs_5_1 and dxc /T cs_6_0)
// Entry point: CSMain
// Dispatch: (ceil(DstResolution.x / 8.0), ceil(DstResolution.y / 8.0), 1)

cbuffer ReprojectParams : register(b0)
{
    // Offset 0 (16 bytes)
    uint2    g_SrcResolution;      // Center-eye color/depth dimensions (px)
    uint2    g_DstResolution;      // Per-eye output dimensions (px)

    // Offset 16 (16 bytes)
    float    g_NearZ;              // Camera near plane (> 0, meters)
    float    g_FarZ;               // Camera far plane (> g_NearZ, meters)
    float    g_Ipd;                // Interpupillary distance (meters)
    float    g_EyeOffset;          // Signed horizontal eye offset (-IPD*0.5 Left, +IPD*0.5 Right)

    // Offset 32 (16 bytes)
    uint     g_EyeIndex;           // 0 = Left eye, 1 = Right eye
    float    g_FovScaleX;          // tan(centerHalfFovX) / tan(eyeHalfFovX), ~1.12
    float    g_FovScaleY;          // tan(centerHalfFovY) / tan(eyeHalfFovY), ~1.12
    float    g_EyeTanHalfFovX;     // tan(eyeHalfFovX)

    // Offset 48 (16 bytes)
    float    g_EyeTanHalfFovY;     // tan(eyeHalfFovY)
    float    g_MaxDisparityPx;     // Max disparity clamp in pixels (e.g. 64.0)
    float    g_DisocclusionThresh; // Relative depth jump threshold (e.g. 0.06)
    uint     g_Flags;              // Bit0: ReversedZ, Bit1: LinearInputDepth, Bit2: EnableHoleFill, Bit3: EnableRotationDelta

    // Offset 64 (16 bytes)
    float2   g_EyeFovCenterOffset; // Asymmetric OpenXR frustum UV shift ((0,0) if symmetric)
    float2   g_Pad0;

    // Offset 80 (64 bytes)
    float4x4 g_DeltaRotation;      // Center-to-eye (or panel-to-eye) 3DoF orientation delta (XMMatrixTranspose on C++ upload)

    // Offset 144 (32 bytes): World-locked 3D virtual screen parameters for Lobby/Menu/Pause
    float3   g_UiEyePosInPanel;    // Current eye position in fixed panel space (OpenXR RH: -Z forward)
    float    g_UiPanelDepth;       // Distance from panel anchor to virtual screen (meters)
    float2   g_UiPanelHalfSize;    // Half width/height of virtual screen (meters)
    float    g_ComfortVignette;    // [0..1] radial peripheral comfort vignette (3D VR mode only)
    float    g_UiPad1;
};

Texture2D<float4>   g_SrcColor    : register(t0);
Texture2D<float>    g_SrcDepth    : register(t1);
Texture2D<float4>   g_PreHudColor : register(t2);

RWTexture2D<float4> g_DstColor    : register(u0);
RWTexture2D<float>  g_DstDepth    : register(u1);
RWTexture2D<float4> g_HudOut      : register(u2);

SamplerState        g_LinearClamp : register(s0);
SamplerState        g_PointClamp  : register(s1);

static const uint FLAG_REVERSED_Z          = 1u << 0;
static const uint FLAG_LINEAR_INPUT_DEPTH  = 1u << 1;
static const uint FLAG_ENABLE_HOLE_FILL    = 1u << 2;
static const uint FLAG_ENABLE_ROT_DELTA    = 1u << 3;
static const uint FLAG_DIRECT_EYE          = 1u << 4;
static const uint FLAG_UI_SCREEN           = 1u << 5;

static const int  MAX_SEARCH_STEPS         = 32;

groupshared uint  gs_SceneDepthMode; // Bit0: hasSceneDepth, Bit1: inputReversedZ

void DetectSceneDepthMode(out bool hasSceneDepth, out bool inputReversedZ)
{
    float minD = 1.0f;
    float maxD = 0.0f;
    int lowCount = 0;
    int highCount = 0;

    [unroll]
    for (int sy = 0; sy < 3; ++sy)
    {
        [unroll]
        for (int sx = 0; sx < 3; ++sx)
        {
            float2 suv = float2(0.20f + 0.30f * float(sx), 0.20f + 0.30f * float(sy));
            float sd = saturate(g_SrcDepth.SampleLevel(g_PointClamp, suv, 0));
            minD = min(minD, sd);
            maxD = max(maxD, sd);
            if (sd < 0.5f)
            {
                lowCount += 1;
            }
            else
            {
                highCount += 1;
            }
        }
    }

    hasSceneDepth = ((maxD - minD) > 1e-5f);
    inputReversedZ = ((g_Flags & FLAG_REVERSED_Z) != 0u) || (hasSceneDepth && (lowCount > highCount));
}

float RawDepthToLinearZ(float rawDepth, bool isReversedZ)
{
    float nearZ = max(g_NearZ, 1e-4f);
    float farZ  = max(g_FarZ, nearZ + 1e-3f);
    float result = farZ;

    if ((g_Flags & FLAG_LINEAR_INPUT_DEPTH) != 0u)
    {
        result = clamp(rawDepth, nearZ, farZ);
    }
    else
    {
        float z = saturate(rawDepth);
        float span = farZ - nearZ;

        if (isReversedZ)
        {
            // Reversed-Z: near -> 1.0, far -> 0.0
            float denom = max(nearZ + z * span, 1e-6f);
            result = clamp((nearZ * farZ) / denom, nearZ, farZ);
        }
        else
        {
            // Standard D3D Z: near -> 0.0, far -> 1.0
            float denom = max(farZ - z * span, 1e-6f);
            result = clamp((nearZ * farZ) / denom, nearZ, farZ);
        }
    }

    return result;
}

float LinearZToNdcDepth(float linearZ)
{
    float nearZ = max(g_NearZ, 1e-4f);
    float farZ  = max(g_FarZ, nearZ + 1e-3f);
    float z = clamp(linearZ, nearZ, farZ);
    float span = farZ - nearZ;
    // Output always uses Standard-Z (near=0, far=1) to match AsymmetricPerspectiveRH in stereo_hands
    return saturate((farZ - (nearZ * farZ) / z) / span);
}

float ComputeDisparityPx(float linearZ, float centerTanHalfFovX, float maxDispPx)
{
    float safeZ = max(linearZ, max(g_NearZ, 1e-4f));
    float dispUv = abs(g_EyeOffset) / (2.0f * safeZ * max(centerTanHalfFovX, 1e-4f));
    float dispPx = dispUv * float(g_SrcResolution.x);
    return min(dispPx, maxDispPx);
}

// Depth-aware 4-tap bilinear color sample to avoid foreground/background edge bleeding.
float4 SampleColorDepthAware(float2 uv, float refLinearZ, bool isReversedZ)
{
    float2 srcSize = float2(g_SrcResolution);
    float2 texelPos = uv * srcSize - 0.5f;
    float2 baseIdx = floor(texelPos);
    float2 fracUV = frac(texelPos);

    float4 accumColor = float4(0.0f, 0.0f, 0.0f, 0.0f);
    float  accumWeight = 0.0f;
    float  depthTol = max(refLinearZ * g_DisocclusionThresh, 0.02f);

    [unroll]
    for (int oy = 0; oy <= 1; ++oy)
    {
        [unroll]
        for (int ox = 0; ox <= 1; ++ox)
        {
            float2 tapUV = (baseIdx + float2(float(ox), float(oy)) + 0.5f) / srcSize;
            tapUV = saturate(tapUV);

            float wx = (ox == 0) ? (1.0f - fracUV.x) : fracUV.x;
            float wy = (oy == 0) ? (1.0f - fracUV.y) : fracUV.y;
            float bilW = wx * wy;

            float tapZ = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, tapUV, 0), isReversedZ);
            float depthDiff = abs(tapZ - refLinearZ);
            float depthW = (depthDiff <= depthTol) ? 1.0f : 0.02f;

            float w = bilW * depthW;
            accumColor += g_SrcColor.SampleLevel(g_PointClamp, tapUV, 0) * w;
            accumWeight += w;
        }
    }

    float4 result;
    if (accumWeight > 1e-5f)
    {
        result = accumColor / accumWeight;
    }
    else
    {
        result = g_SrcColor.SampleLevel(g_LinearClamp, saturate(uv), 0);
    }
    return result;
}

// 5-tap Fast Catmull-Rom Bicubic sampling (Jimenez / Filmic SMAA) + FidelityFX-style RCAS.
// Eliminates bilinear upscale mushiness on Teardown's voxel edges when mapping 16:9 desktop frames
// onto high-DPI VR eye swapchains, with zero halo overshoot.
float3 SampleBicubicCatmullRom(float2 uv, float2 srcSize)
{
    float2 texPos = uv * srcSize;
    float2 tc1 = floor(texPos - 0.5f) + 0.5f;
    float2 f = texPos - tc1;
    float2 f2 = f * f;
    float2 f3 = f2 * f;

    float2 w0 = f2 - 0.5f * (f3 + f);
    float2 w1 = 1.5f * f3 - 2.5f * f2 + 1.0f;
    float2 w3 = 0.5f * (f3 - f2);
    float2 w2 = 1.0f - w0 - w1 - w3;

    float2 w12 = w1 + w2;
    float2 invSrc = 1.0f / max(srcSize, 1.0f);
    float2 tc0  = (tc1 - 1.0f) * invSrc;
    float2 tc3  = (tc1 + 2.0f) * invSrc;
    float2 tc12 = (tc1 + w2 / max(w12, 1e-5f)) * invSrc;

    float3 s0 = g_SrcColor.SampleLevel(g_LinearClamp, saturate(float2(tc12.x, tc0.y)), 0).rgb;
    float3 s1 = g_SrcColor.SampleLevel(g_LinearClamp, saturate(float2(tc0.x,  tc12.y)), 0).rgb;
    float3 s2 = g_SrcColor.SampleLevel(g_LinearClamp, saturate(float2(tc12.x, tc12.y)), 0).rgb;
    float3 s3 = g_SrcColor.SampleLevel(g_LinearClamp, saturate(float2(tc3.x,  tc12.y)), 0).rgb;
    float3 s4 = g_SrcColor.SampleLevel(g_LinearClamp, saturate(float2(tc12.x, tc3.y)), 0).rgb;

    float cw0 = w12.x * w0.y;
    float cw1 = w0.x  * w12.y;
    float cw2 = w12.x * w12.y;
    float cw3 = w3.x  * w12.y;
    float cw4 = w12.x * w3.y;
    float wSum = cw0 + cw1 + cw2 + cw3 + cw4;
    float3 bicubic = (s0 * cw0 + s1 * cw1 + s2 * cw2 + s3 * cw3 + s4 * cw4) / max(wSum, 1e-5f);
    return max(bicubic, 0.0f);
}

float3 SampleDirectCrisp(float2 uv, float2 srcSize, float sharpAmount)
{
    float2 clampedUV = saturate(uv);
    float3 e = SampleBicubicCatmullRom(clampedUV, srcSize);

    // Smooth sub-pixel 1-texel neighbors for AMD FidelityFX RCAS (zero texel staircase, full voxel crispness)
    float2 invSrc = 1.0f / max(srcSize, 1.0f);
    float3 b = g_SrcColor.SampleLevel(g_LinearClamp, saturate(clampedUV + float2( 0.0f, -invSrc.y)), 0).rgb;
    float3 h = g_SrcColor.SampleLevel(g_LinearClamp, saturate(clampedUV + float2( 0.0f,  invSrc.y)), 0).rgb;
    float3 d = g_SrcColor.SampleLevel(g_LinearClamp, saturate(clampedUV + float2(-invSrc.x,  0.0f)), 0).rgb;
    float3 f = g_SrcColor.SampleLevel(g_LinearClamp, saturate(clampedUV + float2( invSrc.x,  0.0f)), 0).rgb;

    float3 minC = min(e, min(min(b, h), min(d, f)));
    float3 maxC = max(e, max(max(b, h), max(d, f)));

    // AMD FidelityFX RCAS weight: maximizes edge contrast without clipping or ringing
    float lumaB = dot(b, float3(0.299f, 0.587f, 0.114f));
    float lumaD = dot(d, float3(0.299f, 0.587f, 0.114f));
    float lumaE = dot(e, float3(0.299f, 0.587f, 0.114f));
    float lumaF = dot(f, float3(0.299f, 0.587f, 0.114f));
    float lumaH = dot(h, float3(0.299f, 0.587f, 0.114f));

    float mn4 = min(min(lumaB, lumaH), min(lumaD, lumaF));
    float mx4 = max(max(lumaB, lumaH), max(lumaD, lumaF));
    float hitMin = min(mn4, lumaE) / max(4.0f * mx4, 1e-4f);
    float hitMax = (1.0f - max(mx4, lumaE)) / min(4.0f * mn4 - 4.0f, -1e-4f);
    float lobe = max(-hitMin, hitMax);
    float w = clamp(lobe, -0.20f, 0.0f) * saturate(sharpAmount);

    float3 rcas = (e + w * (b + d + f + h)) / max(1.0f + 4.0f * w, 1e-4f);
    float3 pad = (maxC - minC) * 0.22f;
    return saturate(clamp(rcas, minC - pad, maxC + pad));
}

float3 SampleColorDepthAwareCas(float2 uv, float refLinearZ, float2 srcSize, bool isReversedZ, float sharpAmount)
{
    float3 c = SampleColorDepthAware(uv, refLinearZ, isReversedZ).rgb;
    float2 invSrc = 1.0f / max(srcSize, 1.0f);
    float depthTol = max(refLinearZ * g_DisocclusionThresh, 0.03f);

    float2 offsets[4] = {
        float2(0.0f, -invSrc.y),
        float2(0.0f,  invSrc.y),
        float2(-invSrc.x, 0.0f),
        float2( invSrc.x, 0.0f)
    };

    float3 sumNbr = float3(0.0f, 0.0f, 0.0f);
    float3 minC = c;
    float3 maxC = c;
    float weightSum = 0.0f;

    [unroll]
    for (int i = 0; i < 4; ++i)
    {
        float2 nuv = saturate(uv + offsets[i]);
        float nz = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, nuv, 0), isReversedZ);
        if (abs(nz - refLinearZ) <= depthTol)
        {
            float3 nc = g_SrcColor.SampleLevel(g_LinearClamp, nuv, 0).rgb;
            sumNbr += nc;
            minC = min(minC, nc);
            maxC = max(maxC, nc);
            weightSum += 1.0f;
        }
    }

    float3 result = c;
    if (weightSum >= 2.0f)
    {
        float3 avgNbr = sumNbr / weightSum;
        float3 contrast = maxC - minC;
        float localContrast = max(contrast.r, max(contrast.g, contrast.b));
        float adaptive = sharpAmount * (1.0f - saturate(localContrast * 0.85f) * 0.55f);
        float3 sharp = c + (c - avgNbr) * adaptive;
        result = clamp(sharp, minC, maxC);
    }
    return result;
}

float3 ApplyComfortVignette(float3 rgb, float2 dstUV)
{
    float v = saturate(g_ComfortVignette);
    float3 result = rgb;
    if (v > 1e-4f)
    {
        float2 vigDelta = (dstUV - 0.5f - g_EyeFovCenterOffset) * 2.0f;
        float rad = length(vigDelta);
        float innerR = lerp(0.95f, 0.36f, v);
        float outerR = lerp(1.25f, 0.68f, v);
        float vigMask = 1.0f - smoothstep(innerR, outerR, rad);
        float vigFactor = lerp(1.0f, vigMask, saturate(v * 1.15f));
        result = rgb * vigFactor;
    }
    return result;
}

[numthreads(8, 8, 1)]
void CSMain(uint3 dtid : SV_DispatchThreadID, uint3 gtid : SV_GroupThreadID)
{
    // Compute scene depth validity & Z-direction once per 8x8 threadgroup (64x fewer texture reads).
    // Must execute before any early return so GroupMemoryBarrierWithGroupSync is uniform across the group.
    if (gtid.x == 0u && gtid.y == 0u)
    {
        uint modeBits = 0u;
        if ((g_Flags & (FLAG_DIRECT_EYE | FLAG_UI_SCREEN)) == 0u)
        {
            bool grpHasDepth = false;
            bool grpRevZ = false;
            DetectSceneDepthMode(grpHasDepth, grpRevZ);
            modeBits = (grpHasDepth ? 1u : 0u) | (grpRevZ ? 2u : 0u);
        }
        gs_SceneDepthMode = modeBits;
    }
    GroupMemoryBarrierWithGroupSync();

    if (dtid.x >= g_DstResolution.x || dtid.y >= g_DstResolution.y)
    {
        return;
    }

    float2 dstSize = float2(g_DstResolution);
    float2 srcSize = float2(g_SrcResolution);
    float2 dstUV = (float2(dtid.xy) + 0.5f) / dstSize;

    float fovScaleX = max(g_FovScaleX, 1e-3f);
    float fovScaleY = max(g_FovScaleY, 1e-3f);
    float eyeTanX   = max(g_EyeTanHalfFovX, 1e-4f);
    float eyeTanY   = max(g_EyeTanHalfFovY, 1e-4f);
    float centerTanHalfFovX = eyeTanX * fovScaleX;
    float centerTanHalfFovY = eyeTanY * fovScaleY;

    // Target-eye NDC ray (D3D top-left UV -> +X right, +Y up, +Z forward)
    float2 centeredUV = dstUV - 0.5f - g_EyeFovCenterOffset;
    float3 eyeRay = float3(centeredUV.x * 2.0f * eyeTanX,
                          -centeredUV.y * 2.0f * eyeTanY,
                           1.0f);

    float3 centerRay = eyeRay;
    if ((g_Flags & FLAG_ENABLE_ROT_DELTA) != 0u)
    {
        centerRay = mul((float3x3)g_DeltaRotation, eyeRay);
    }

    // 2D menu / lobby / pause UI screen:
    // True world-locked 3D virtual cinema screen anchored at a fixed upright point in playspace,
    // framed by a razor-sharp dark anodized bezel, subtle ambient edge glow, and calm dark theater surround.
    if ((g_Flags & FLAG_UI_SCREEN) != 0u)
    {
        float3 rayDir = centerRay; // In fixed panel space (+X right, +Y up, +Z toward panel)
        float3 rayOrig = float3(g_UiEyePosInPanel.x, g_UiEyePosInPanel.y, -g_UiEyePosInPanel.z);
        float panelDepth = max(g_UiPanelDepth, 0.5f);
        float2 halfSize = max(g_UiPanelHalfSize, float2(0.25f, 0.25f));

        // Smooth dark theater surround with subtle horizon depth & soft floor reflection cue
        float3 dirN = normalize(rayDir);
        float horizBand = exp(-dirN.y * dirN.y * 7.5f);
        float3 floorCol = float3(0.008f, 0.010f, 0.014f);
        float3 ceilCol  = float3(0.010f, 0.013f, 0.020f);
        float3 baseDome = lerp(floorCol, ceilCol, smoothstep(-0.35f, 0.45f, dirN.y));
        float3 bgCol = baseDome + float3(0.012f, 0.017f, 0.026f) * horizBand;

        // Subtle forward floor ambient sheen below the screen for calm spatial grounding
        if (dirN.y < -0.04f && dirN.z > 0.0f)
        {
            float floorGlow = smoothstep(-0.65f, -0.06f, dirN.y) * pow(saturate(dirN.z), 3.0f);
            bgCol += float3(0.010f, 0.015f, 0.022f) * floorGlow;
        }

        float outDepth = LinearZToNdcDepth(g_FarZ);

        if (rayDir.z > 1e-4f)
        {
            float t = (panelDepth - rayOrig.z) / rayDir.z;
            if (t > 0.05f && t < 25.0f)
            {
                float2 hitXY = rayOrig.xy + t * rayDir.xy;
                float2 panelUV = float2(
                    0.5f + hitXY.x / (2.0f * halfSize.x),
                    0.5f - hitXY.y / (2.0f * halfSize.y)
                );

                // 100% crisp, undistorted 1:1 linear perspective UI content inside [0, 1] x [0, 1]
                if (panelUV.x >= 0.0f && panelUV.x <= 1.0f && panelUV.y >= 0.0f && panelUV.y <= 1.0f)
                {
                    g_DstColor[dtid.xy] = float4(SampleDirectCrisp(panelUV, srcSize, 0.55f), 1.0f);
                    g_DstDepth[dtid.xy] = LinearZToNdcDepth(t);
                    return;
                }

                // Exact metric distance outside the active screen rect (gives uniform bezel + rounded outer corners)
                float2 outsideM = max(abs(hitXY) - halfSize, float2(0.0f, 0.0f));
                float edgeDistM = length(outsideM);
                const float bezelWidthM = 0.024f;

                // Soft outer ambient glow sampled from nearest screen edge pixel
                float3 surroundCol = bgCol;
                if (edgeDistM < 0.65f)
                {
                    float glowDist = max(edgeDistM - bezelWidthM, 0.0f);
                    float3 borderSample = g_SrcColor.SampleLevel(g_LinearClamp, saturate(panelUV), 0).rgb;
                    float borderLuma = dot(borderSample, float3(0.299f, 0.587f, 0.114f));
                    float3 ambientTint = lerp(float3(0.14f, 0.22f, 0.34f), borderSample, 0.55f);
                    float glowStrength = exp(-glowDist * 5.2f) * (0.11f + 0.07f * saturate(borderLuma));
                    surroundCol += ambientTint * glowStrength;
                }

                // Razor-sharp dark anodized bezel frame with subtle vertical sheen & anti-aliased outer chamfer
                if (edgeDistM <= bezelWidthM + 0.002f)
                {
                    float vGrad = saturate(0.5f + hitXY.y / (2.0f * halfSize.y));
                    float innerLine = smoothstep(0.0012f, 0.0038f, edgeDistM);
                    float3 bodyCol = lerp(float3(0.011f, 0.013f, 0.017f),
                                          lerp(float3(0.024f, 0.028f, 0.036f), float3(0.042f, 0.050f, 0.064f), vGrad),
                                          innerLine);
                    float rimHighlight = exp(-pow((edgeDistM - (bezelWidthM - 0.0022f)) / 0.0018f, 2.0f));
                    float3 bezelCol = bodyCol + float3(0.12f, 0.17f, 0.24f) * rimHighlight;
                    float bezelMask = 1.0f - smoothstep(bezelWidthM - 0.0020f, bezelWidthM + 0.0015f, edgeDistM);

                    g_DstColor[dtid.xy] = float4(lerp(surroundCol, bezelCol, bezelMask), 1.0f);
                    g_DstDepth[dtid.xy] = (bezelMask > 0.5f) ? LinearZToNdcDepth(t) : outDepth;
                    return;
                }

                g_DstColor[dtid.xy] = float4(surroundCol, 1.0f);
                g_DstDepth[dtid.xy] = outDepth;
                return;
            }
        }

        g_DstColor[dtid.xy] = float4(bgCol, 1.0f);
        g_DstDepth[dtid.xy] = outDepth;
        return;
    }

    if (centerRay.z <= 1e-4f)
    {
        g_DstColor[dtid.xy] = float4(0.0f, 0.0f, 0.0f, 1.0f);
        g_DstDepth[dtid.xy] = LinearZToNdcDepth(g_FarZ);
        return;
    }
    float2 centerTan = centerRay.xy / centerRay.z;

    // Fast direct-eye ATW path: frame was already natively rendered by Teardown for this specific eye
    if ((g_Flags & FLAG_DIRECT_EYE) != 0u)
    {
        float2 directUV = float2(
            0.5f + 0.5f * (centerTan.x / centerTanHalfFovX),
            0.5f - 0.5f * (centerTan.y / centerTanHalfFovY)
        );
        float outDist = max(
            max(max(-directUV.x, directUV.x - 1.0f), max(-directUV.y, directUV.y - 1.0f)),
            0.0f
        );
        if (outDist >= 0.14f)
        {
            g_DstColor[dtid.xy] = float4(0.0f, 0.0f, 0.0f, 1.0f);
            g_DstDepth[dtid.xy] = LinearZToNdcDepth(g_FarZ);
            return;
        }
        // Bicubic Catmull-Rom + RCAS delivers razor-sharp voxel edges with zero bilinear mushiness.
        float3 col = (outDist <= 1e-4f)
            ? SampleDirectCrisp(directUV, srcSize, 0.95f)
            : g_SrcColor.SampleLevel(g_LinearClamp, saturate(directUV), 0).rgb;
        float edgeFade = 1.0f - smoothstep(0.0f, 0.14f, outDist);
        g_DstColor[dtid.xy] = float4(ApplyComfortVignette(col * edgeFade, dstUV), 1.0f);
        g_DstDepth[dtid.xy] = LinearZToNdcDepth(g_FarZ);
        return;
    }

    bool hasSceneDepth = ((gs_SceneDepthMode & 1u) != 0u);
    bool inputReversedZ = ((gs_SceneDepthMode & 2u) != 0u);

    // Pure 1:1 perspective projection (zero nonlinear edge warping / zero waves at top & bottom)
    float2 srcBaseUV = float2(
        0.5f + 0.5f * (centerTan.x / centerTanHalfFovX),
        0.5f - 0.5f * (centerTan.y / centerTanHalfFovY)
    );

    float outDist = max(
        max(max(-srcBaseUV.x, srcBaseUV.x - 1.0f), max(-srcBaseUV.y, srcBaseUV.y - 1.0f)),
        0.0f
    );
    if (outDist >= 0.14f)
    {
        g_DstColor[dtid.xy] = float4(0.0f, 0.0f, 0.0f, 1.0f);
        g_DstDepth[dtid.xy] = LinearZToNdcDepth(g_FarZ);
        return;
    }
    float edgeFade = 1.0f - smoothstep(0.0f, 0.14f, outDist);
    srcBaseUV = saturate(srcBaseUV);

    // If depth buffer is uniform (e.g. looking at sky) or unavailable, render full wrap-around world at farZ
    // instead of flashing to the 2D menu panel.
    if (!hasSceneDepth)
    {
        g_DstColor[dtid.xy] = float4(ApplyComfortVignette(SampleDirectCrisp(srcBaseUV, srcSize, 0.95f) * edgeFade, dstUV), 1.0f);
        g_DstDepth[dtid.xy] = LinearZToNdcDepth(g_FarZ);
        return;
    }

    float maxDispPx = clamp(g_MaxDisparityPx, 1.0f, 128.0f);

    // Fast path when eye offset is negligible (mono / zero-IPD fallback)
    if (abs(g_EyeOffset) < 1e-5f)
    {
        float z = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, srcBaseUV, 0), inputReversedZ);
        g_DstColor[dtid.xy] = float4(ApplyComfortVignette(SampleDirectCrisp(srcBaseUV, srcSize, 0.95f) * edgeFade, dstUV), 1.0f);
        g_DstDepth[dtid.xy] = LinearZToNdcDepth(z);
        return;
    }

    // Left eye (g_EyeOffset < 0) searches left (-X) in center texture; Right eye searches right (+X).
    float dirSign = (g_EyeOffset >= 0.0f) ? 1.0f : -1.0f;
    float invSrcWidth = 1.0f / max(srcSize.x, 1.0f);

    int numSteps = clamp((int)ceil(maxDispPx), 1, MAX_SEARCH_STEPS);
    float stepPx = maxDispPx / float(numSteps);
    float matchTolPx = max(stepPx * 0.75f, 0.85f);

    bool   foundHit  = false;
    float2 hitUV     = saturate(srcBaseUV);
    float  hitZ      = g_FarZ;

    // Best background candidate for disocclusion hole-filling (largest depth seen on background side of cliff)
    bool   foundBg   = false;
    float2 bestBgUV  = saturate(srcBaseUV);
    float  bestBgZ   = 0.0f;

    float  prevD         = maxDispPx;
    float2 prevUV        = saturate(srcBaseUV + float2(dirSign * prevD * invSrcWidth, 0.0f));
    float  prevZ         = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, prevUV, 0), inputReversedZ);
    float  prevSampleDisp = ComputeDisparityPx(prevZ, centerTanHalfFovX, maxDispPx);

    if (abs(prevSampleDisp - prevD) <= matchTolPx)
    {
        foundHit = true;
        hitUV = prevUV;
        hitZ  = prevZ;
    }
    else
    {
        foundBg = true;
        bestBgUV = prevUV;
        bestBgZ  = prevZ;
    }

    // March near -> far along the epipolar line so the first continuous surface intersection
    // is guaranteed to be the closest occluding foreground surface.
    [loop]
    for (int i = 1; i <= MAX_SEARCH_STEPS; ++i)
    {
        if (foundHit || i > numSteps)
        {
            break;
        }

        float d = maxDispPx - float(i) * stepPx;
        float2 currUV = saturate(srcBaseUV + float2(dirSign * d * invSrcWidth, 0.0f));
        float currZ = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, currUV, 0), inputReversedZ);
        float currSampleDisp = ComputeDisparityPx(currZ, centerTanHalfFovX, maxDispPx);

        float relDepthDiff = abs(currZ - prevZ) / max(min(currZ, prevZ), 1e-4f);
        bool isContinuous = (relDepthDiff <= g_DisocclusionThresh);

        // 1. Prefer subpixel-accurate continuous surface crossing BEFORE coarse step-snap
        //    so close-range surfaces & hands never stair-step or shimmer during head motion.
        if (isContinuous && (prevSampleDisp <= prevD) && (currSampleDisp >= d))
        {
            float fPrev = prevSampleDisp - prevD;
            float fCurr = currSampleDisp - d;
            float t = saturate(abs(fPrev) / max(abs(fPrev - fCurr), 1e-5f));
            foundHit = true;
            hitUV = lerp(prevUV, currUV, t);
            hitZ  = lerp(prevZ, currZ, t);
            break;
        }

        // 2. Direct sample hit for thin 1-step features or distant zero-disparity background
        if (abs(currSampleDisp - d) <= (matchTolPx * 0.55f) || (i == numSteps && currSampleDisp <= stepPx * 1.15f))
        {
            foundHit = true;
            hitUV = currUV;
            hitZ  = currZ;
            break;
        }

        // Track farthest background sample along the search ray (never smear foreground over holes)
        if (!foundBg || currZ > bestBgZ)
        {
            foundBg  = true;
            bestBgUV = currUV;
            bestBgZ  = currZ;
        }

        // If we jumped from background (prev) onto a foreground wall (curr), lock in the background neighbor
        if (!isContinuous && currZ < prevZ && prevZ >= bestBgZ)
        {
            bestBgUV = prevUV;
            bestBgZ  = prevZ;
            foundBg  = true;
        }

        prevD          = d;
        prevUV         = currUV;
        prevZ          = currZ;
        prevSampleDisp = currSampleDisp;
    }

    if (!foundHit)
    {
        if ((g_Flags & FLAG_ENABLE_HOLE_FILL) != 0u)
        {
            // Foreground/background-aware disocclusion fill:
            // Inspect a small 2D neighborhood around the best background candidate & srcBaseUV
            // and pick the farthest (background) neighbor so foreground objects never ghost/smear.
            float2 anchorUV = foundBg ? bestBgUV : saturate(srcBaseUV);
            float  fillZ    = foundBg ? bestBgZ : RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, anchorUV, 0), inputReversedZ);
            float2 fillUV   = anchorUV;

            static const float2 kBgOffsets[8] = {
                float2(-2.0f,  0.0f), float2( 2.0f,  0.0f),
                float2( 0.0f, -2.0f), float2( 0.0f,  2.0f),
                float2(-4.0f,  0.0f), float2( 4.0f,  0.0f),
                float2( 0.0f, -4.0f), float2( 0.0f,  4.0f)
            };

            float2 invSrcSize = 1.0f / max(srcSize, 1.0f);
            [unroll]
            for (int k = 0; k < 8; ++k)
            {
                float2 candUV = saturate(anchorUV + kBgOffsets[k] * invSrcSize);
                float  candZ  = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, candUV, 0), inputReversedZ);
                if (candZ > fillZ * (1.0f + 0.01f))
                {
                    fillZ  = candZ;
                    fillUV = candUV;
                }
            }

            hitUV = fillUV;
            hitZ  = fillZ;
        }
        else
        {
            hitUV = saturate(srcBaseUV);
            hitZ  = RawDepthToLinearZ(g_SrcDepth.SampleLevel(g_PointClamp, hitUV, 0), inputReversedZ);
        }
    }

    float3 outRgb = (outDist <= 1e-4f)
        ? SampleColorDepthAwareCas(hitUV, hitZ, srcSize, inputReversedZ, 0.58f)
        : SampleColorDepthAware(hitUV, hitZ, inputReversedZ).rgb;
    float  outDepth = LinearZToNdcDepth(hitZ);

    g_DstColor[dtid.xy] = float4(ApplyComfortVignette(outRgb * edgeFade, dstUV), 1.0f);
    g_DstDepth[dtid.xy] = outDepth;
}

// Secondary compute entry point: extracts 2D HUD overlay by diffing post-HUD backbuffer (g_SrcColor)
// against pre-HUD 3D world capture (g_PreHudColor) into straight-alpha RGBA (g_HudOut) for OpenXR Quad layer.
[numthreads(8, 8, 1)]
void CSHudDiff(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= g_SrcResolution.x || dtid.y >= g_SrcResolution.y)
    {
        return;
    }

    float3 postHud = g_SrcColor.Load(int3(dtid.xy, 0)).rgb;
    float3 preHud  = g_PreHudColor.Load(int3(dtid.xy, 0)).rgb;

    float3 diff = abs(postHud - preHud);
    float maxDelta = max(diff.r, max(diff.g, diff.b));
    float lumaDelta = dot(diff, float3(0.299f, 0.587f, 0.114f));
    float delta = max(maxDelta, lumaDelta * 1.25f);

    // Smooth anti-aliased straight alpha (matches XR_COMPOSITION_LAYER_UNPREMULTIPLIED_ALPHA_BIT)
    float alpha = smoothstep(0.015f, 0.065f, delta);
    g_HudOut[dtid.xy] = float4(postHud, alpha);
}

// Tertiary compute entry point: clean 16:9 cropped rectilinear desktop monitor mirror
// Zooms out ultra-wide ~120 deg VR peripheral distortion into a natural ~92 deg streaming/recording view.
[numthreads(8, 8, 1)]
void CSMirrorCrop(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= g_SrcResolution.x || dtid.y >= g_SrcResolution.y)
    {
        return;
    }

    float2 res = max(float2(g_SrcResolution), 1.0f);
    float2 dstUV = (float2(dtid.xy) + 0.5f) / res;
    float cropScale = clamp(g_FovScaleX, 0.55f, 1.0f);
    float2 srcUV = (dstUV - 0.5f) * cropScale + 0.5f;

    float3 col = g_SrcColor.SampleLevel(g_LinearClamp, saturate(srcUV), 0).rgb;
    g_HudOut[dtid.xy] = float4(col, 1.0f);
}
