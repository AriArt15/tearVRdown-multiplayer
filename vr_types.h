#pragma once

#include <cstdint>
#include <cmath>
#include <array>

namespace tdvr {

inline constexpr const char* kRuntimeVersion = "1.0.0";
inline constexpr const char* kRuntimeVersionTag = "TDVR_RUNTIME_VERSION=1.0.0";

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

struct Mat4 {
    // Row-major 4x4 matrix (transposed as needed when uploading to HLSL cbuffer)
    std::array<float, 16> m = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    static Mat4 Identity() { return Mat4{}; }
};

struct Pose6DoF {
    Vec3 pos{};
    Quat quat{};
    bool valid = false;
};

struct ControllerState {
    Pose6DoF pose{};     // Aim pose (for laser pointer & aiming tools)
    Pose6DoF gripPose{}; // Grip pose (for accurate 3D hand placement on controller)
    Vec3 linearVel{};
    Vec3 angularVel{};
    float trigger = 0.0f;
    float grip = 0.0f;
    float thumbstickX = 0.0f;
    float thumbstickY = 0.0f;
    bool primaryBtn = false;
    bool secondaryBtn = false;
    bool thumbstickClick = false;
    bool menuBtn = false;
};

struct EyeFov {
    float angleLeft = -0.785398f;   // radians
    float angleRight = 0.785398f;
    float angleUp = 0.785398f;
    float angleDown = -0.785398f;
};

struct EyeRenderInfo {
    Pose6DoF pose{};
    EyeFov fov{};
    uint32_t width = 1832;
    uint32_t height = 1920;
};

enum class ToolId : int32_t {
    None = 0,
    Sledge = 1,
    Spraycan = 2,
    Extinguisher = 3,
    Blowtorch = 4,
    Shotgun = 5,
    Plank = 6,
    Pipebomb = 7,
    Gun = 8,
    Bomb = 9,
    Rocket = 10,
    Custom = 99
};

inline Quat NormalizeQuat(const Quat& q) {
    const float lenSq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (lenSq < 1e-12f) {
        return Quat{0.0f, 0.0f, 0.0f, 1.0f};
    }
    const float invLen = 1.0f / std::sqrt(lenSq);
    return Quat{q.x * invLen, q.y * invLen, q.z * invLen, q.w * invLen};
}

inline Quat SlerpQuat(const Quat& aIn, const Quat& bIn, float t) {
    Quat a = NormalizeQuat(aIn);
    Quat b = NormalizeQuat(bIn);
    float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (dot < 0.0f) {
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
        dot = -dot;
    }
    if (dot > 0.9995f) {
        return NormalizeQuat(Quat{
            a.x + t * (b.x - a.x),
            a.y + t * (b.y - a.y),
            a.z + t * (b.z - a.z),
            a.w + t * (b.w - a.w)
        });
    }
    const float theta0 = std::acos(dot);
    const float theta = theta0 * t;
    const float sinTheta = std::sin(theta);
    const float sinTheta0 = std::sin(theta0);
    const float s0 = std::cos(theta) - dot * sinTheta / sinTheta0;
    const float s1 = sinTheta / sinTheta0;
    return Quat{
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z,
        s0 * a.w + s1 * b.w
    };
}

inline Mat4 ComposeTRS(const Vec3& pos, const Quat& qIn, const Vec3& scale = {1.0f, 1.0f, 1.0f}) {
    const Quat q = NormalizeQuat(qIn);
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    Mat4 out{};
    out.m[0]  = (1.0f - 2.0f * (yy + zz)) * scale.x;
    out.m[1]  = (2.0f * (xy - wz)) * scale.y;
    out.m[2]  = (2.0f * (xz + wy)) * scale.z;
    out.m[3]  = pos.x;

    out.m[4]  = (2.0f * (xy + wz)) * scale.x;
    out.m[5]  = (1.0f - 2.0f * (xx + zz)) * scale.y;
    out.m[6]  = (2.0f * (yz - wx)) * scale.z;
    out.m[7]  = pos.y;

    out.m[8]  = (2.0f * (xz - wy)) * scale.x;
    out.m[9]  = (2.0f * (yz + wx)) * scale.y;
    out.m[10] = (1.0f - 2.0f * (xx + yy)) * scale.z;
    out.m[11] = pos.z;

    out.m[12] = 0.0f;
    out.m[13] = 0.0f;
    out.m[14] = 0.0f;
    out.m[15] = 1.0f;
    return out;
}

inline Mat4 MultiplyMat4(const Mat4& a, const Mat4& b) {
    Mat4 out{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += a.m[r * 4 + k] * b.m[k * 4 + c];
            }
            out.m[r * 4 + c] = sum;
        }
    }
    return out;
}

inline Mat4 ViewMatrixFromPose(const Pose6DoF& pose) {
    // View = inverse(T * R) = R^T * T^-1
    const Quat q = NormalizeQuat(pose.quat);
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    const float r00 = 1.0f - 2.0f * (yy + zz);
    const float r01 = 2.0f * (xy + wz);
    const float r02 = 2.0f * (xz - wy);

    const float r10 = 2.0f * (xy - wz);
    const float r11 = 1.0f - 2.0f * (xx + zz);
    const float r12 = 2.0f * (yz + wx);

    const float r20 = 2.0f * (xz + wy);
    const float r21 = 2.0f * (yz - wx);
    const float r22 = 1.0f - 2.0f * (xx + yy);

    Mat4 v{};
    v.m[0] = r00; v.m[1] = r01; v.m[2] = r02;
    v.m[3] = -(r00 * pose.pos.x + r01 * pose.pos.y + r02 * pose.pos.z);

    v.m[4] = r10; v.m[5] = r11; v.m[6] = r12;
    v.m[7] = -(r10 * pose.pos.x + r11 * pose.pos.y + r12 * pose.pos.z);

    v.m[8] = r20; v.m[9] = r21; v.m[10] = r22;
    v.m[11] = -(r20 * pose.pos.x + r21 * pose.pos.y + r22 * pose.pos.z);

    v.m[12] = 0.0f; v.m[13] = 0.0f; v.m[14] = 0.0f; v.m[15] = 1.0f;
    return v;
}

inline Mat4 AsymmetricPerspectiveRH(const EyeFov& fov, float nearZ, float farZ) {
    // DirectX-style [0, 1] depth, right-handed view space (-Z forward)
    const float tanLeft = std::tan(fov.angleLeft);
    const float tanRight = std::tan(fov.angleRight);
    const float tanDown = std::tan(fov.angleDown);
    const float tanUp = std::tan(fov.angleUp);

    const float width = tanRight - tanLeft;
    const float height = tanUp - tanDown;
    const float invW = (std::fabs(width) > 1e-6f) ? (1.0f / width) : 1.0f;
    const float invH = (std::fabs(height) > 1e-6f) ? (1.0f / height) : 1.0f;

    Mat4 p{};
    p.m[0] = 2.0f * invW;
    p.m[1] = 0.0f;
    p.m[2] = (tanRight + tanLeft) * invW;
    p.m[3] = 0.0f;

    p.m[4] = 0.0f;
    p.m[5] = 2.0f * invH;
    p.m[6] = (tanUp + tanDown) * invH;
    p.m[7] = 0.0f;

    p.m[8] = 0.0f;
    p.m[9] = 0.0f;
    p.m[10] = farZ / (nearZ - farZ);
    p.m[11] = (farZ * nearZ) / (nearZ - farZ);

    p.m[12] = 0.0f;
    p.m[13] = 0.0f;
    p.m[14] = -1.0f;
    p.m[15] = 0.0f;
    return p;
}

void LogInfo(const char* fmt, ...);
void LogError(const char* fmt, ...);

void SetProcessTerminating();
bool IsProcessTerminating();

} // namespace tdvr
