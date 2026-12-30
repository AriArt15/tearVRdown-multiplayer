// stereo_hands.hlsl
// Per-eye 3D VR hand / tool / laser mesh shader.
// Renders per-eye stereo geometry with standard MVP matrices and tests each fragment
// against the reprojected per-eye depth texture so hands/tools occlude properly behind walls.
//
// Target profiles: vs_5_1 / ps_5_1 (compatible with fxc and dxc)
// Entry points: VSMain, PSMain

cbuffer HandPassParams : register(b0)
{
    // Offset 0 (64 bytes)
    float4x4 g_ModelViewProj;     // Per-eye Model-View-Projection (XMMatrixTranspose on C++ upload)

    // Offset 64 (64 bytes)
    float4x4 g_Model;             // Model matrix for normal transform (XMMatrixTranspose on C++ upload)

    // Offset 128 (16 bytes)
    float4   g_BaseColor;         // RGBA tint/albedo multiplier

    // Offset 144 (16 bytes)
    float4   g_LightDirIntensity; // xyz = normalized light direction, w = directional intensity

    // Offset 160 (16 bytes)
    uint2    g_ViewportSize;      // Per-eye render target dimensions (px)
    uint     g_Flags;             // Bit0: ReversedZ, Bit1: UnlitEmissive, Bit2: DisableDepthTest, Bit3: HoldingAccent
    float    g_DepthBias;         // Small bias against Z-fighting (e.g. 0.0005)

    // Offset 176 (16 bytes)
    float4   g_EyeWorldPos;       // xyz = per-eye world position for Fresnel rim, w = rim strength
};

Texture2D<float> g_ReprojectedEyeDepth : register(t0);

static const uint HAND_FLAG_REVERSED_Z         = 1u << 0;
static const uint HAND_FLAG_UNLIT_EMISSIVE     = 1u << 1;
static const uint HAND_FLAG_DISABLE_DEPTH_TEST = 1u << 2;
static const uint HAND_FLAG_HOLDING_ACCENT     = 1u << 3;
static const uint HAND_FLAG_LASER_BEAM         = 1u << 4;
static const uint HAND_FLAG_RETICLE_DOT        = 1u << 5;

struct VSInput
{
    float3 pos    : POSITION;
    float3 normal : NORMAL;
    float4 color  : COLOR;
    float2 uv     : TEXCOORD0;
};

struct PSInput
{
    float4 svPos       : SV_Position;
    float3 worldNormal : NORMAL;
    float3 worldPos    : TEXCOORD1;
    float4 color       : COLOR;
    float2 uv          : TEXCOORD0;
};

PSInput VSMain(VSInput input)
{
    PSInput output;
    output.svPos       = mul(g_ModelViewProj, float4(input.pos, 1.0f));
    output.worldNormal = mul((float3x3)g_Model, input.normal);
    output.worldPos    = mul(g_Model, float4(input.pos, 1.0f)).xyz;
    output.color       = input.color;
    output.uv          = input.uv;
    return output;
}

float4 PSMain(PSInput input) : SV_Target0
{
    // Occlude against reprojected per-eye Teardown world depth
    if ((g_Flags & HAND_FLAG_DISABLE_DEPTH_TEST) == 0u)
    {
        int2 maxCoord = max(int2(g_ViewportSize) - 1, int2(0, 0));
        int2 pixCoord = clamp(int2(input.svPos.xy), int2(0, 0), maxCoord);

        float sceneDepth = g_ReprojectedEyeDepth.Load(int3(pixCoord, 0));
        float fragDepth  = input.svPos.z;

        if ((g_Flags & HAND_FLAG_REVERSED_Z) != 0u)
        {
            if (fragDepth + g_DepthBias < sceneDepth)
            {
                discard;
            }
        }
        else
        {
            if (fragDepth - g_DepthBias > sceneDepth)
            {
                discard;
            }
        }
    }

    float4 albedo = input.color * g_BaseColor;

    // Sleek fading laser pointer ray (uv.x = cross-section 0..1, uv.y = length 0 near -> 1 far)
    if ((g_Flags & HAND_FLAG_LASER_BEAM) != 0u)
    {
        float nearFade = smoothstep(0.0f, 0.22f, input.uv.y);
        float farFade = (g_EyeWorldPos.w < 0.5f) ? (1.0f - smoothstep(0.45f, 1.0f, input.uv.y)) : 1.0f;
        float core = saturate(1.0f - abs(input.uv.x * 2.0f - 1.0f));
        float radial = 0.45f + 0.55f * pow(core, 1.4f);
        float3 beamRgb = lerp(albedo.rgb, float3(1.0f, 1.0f, 1.0f), pow(core, 3.0f) * 0.45f);
        return float4(beamRgb, albedo.a * nearFade * farFade * radial);
    }

    // Crisp anti-aliased glowing circular reticle hit dot on virtual screen
    if ((g_Flags & HAND_FLAG_RETICLE_DOT) != 0u)
    {
        float2 centered = (input.uv - 0.5f) * 2.0f;
        float r = length(centered);
        if (r >= 1.0f)
        {
            discard;
        }
        float coreMask = 1.0f - smoothstep(0.22f, 0.44f, r);
        float halo = pow(saturate(1.0f - r), 2.2f);
        float ring = exp(-pow((r - 0.48f) / 0.10f, 2.0f)) * 0.45f;
        float alpha = saturate(coreMask * 0.98f + ring + halo * 0.55f) * albedo.a;
        float3 dotRgb = lerp(albedo.rgb, float3(1.0f, 1.0f, 1.0f), coreMask * 0.80f);
        return float4(dotRgb, alpha);
    }

    // Unlit emissive path for generic markers
    if ((g_Flags & HAND_FLAG_UNLIT_EMISSIVE) != 0u)
    {
        return albedo;
    }

    // Lightweight hemisphere + directional lighting for 3D VR hands & voxel tools
    float3 N = input.worldNormal;
    float nLenSq = dot(N, N);
    N = (nLenSq > 1e-6f) ? (N * rsqrt(nLenSq)) : float3(0.0f, 1.0f, 0.0f);

    float3 L = g_LightDirIntensity.xyz;
    float lLenSq = dot(L, L);
    L = (lLenSq > 1e-6f) ? (L * rsqrt(lLenSq)) : normalize(float3(0.35f, 0.85f, 0.40f));

    float ndotl   = saturate(dot(N, L));
    float hemi    = 0.35f + 0.18f * N.y;
    float diffuse = ndotl * max(g_LightDirIntensity.w, 0.0f);
    float3 litRgb = albedo.rgb * (hemi + diffuse);

    // Subtle view-dependent Fresnel rim & grab accent tint when holding an object in VR
    if ((g_Flags & HAND_FLAG_HOLDING_ACCENT) != 0u)
    {
        float3 toEye = g_EyeWorldPos.xyz - input.worldPos;
        float toEyeLenSq = dot(toEye, toEye);
        float3 V = (toEyeLenSq > 1e-6f) ? (toEye * rsqrt(toEyeLenSq)) : float3(0.0f, 0.0f, 1.0f);
        float rim = pow(1.0f - saturate(dot(N, V)), 2.2f);
        float rimStrength = max(g_EyeWorldPos.w, 0.75f);
        litRgb += float3(0.18f, 0.78f, 1.00f) * (rim * 0.65f + 0.07f) * rimStrength;
    }

    return float4(litRgb, albedo.a);
}
