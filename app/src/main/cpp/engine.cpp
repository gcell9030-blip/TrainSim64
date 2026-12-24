#include <GLES3/gl3.h>
#include <android/log.h>
#include <jni.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>

#define LOG_TAG "TrainSim64"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace {

constexpr int kShadowSize = 2048;

struct Vec3 { float x, y, z; };
struct Mat4 { float m[16]; };

Vec3 vSub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 vCross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float vDot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 vNorm(Vec3 a) {
    float l = std::sqrt(vDot(a, a));
    return (l > 1e-6f) ? Vec3{a.x / l, a.y / l, a.z / l} : Vec3{0.0f, 1.0f, 0.0f};
}

Mat4 matIdentity() { Mat4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f; return r; }

Mat4 matMul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row)
            for (int k = 0; k < 4; ++k)
                r.m[c * 4 + row] += a.m[k * 4 + row] * b.m[c * 4 + k];
    return r;
}

Mat4 matBox(float tx, float ty, float tz, float sx, float sy, float sz) {
    Mat4 r{};
    r.m[0] = sx; r.m[5] = sy; r.m[10] = sz;
    r.m[12] = tx; r.m[13] = ty; r.m[14] = tz; r.m[15] = 1.0f;
    return r;
}

Mat4 matPerspective(float fovyRad, float aspect, float zNear, float zFar) {
    float f = 1.0f / std::tan(fovyRad * 0.5f);
    Mat4 r{};
    r.m[0] = f / aspect; r.m[5] = f;
    r.m[10] = (zFar + zNear) / (zNear - zFar);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zFar * zNear) / (zNear - zFar);
    return r;
}

Mat4 matOrtho(float l, float r, float b, float t, float n, float f) {
    Mat4 m = matIdentity();
    m.m[0] = 2.0f / (r - l); m.m[5] = 2.0f / (t - b); m.m[10] = -2.0f / (f - n);
    m.m[12] = -(r + l) / (r - l); m.m[13] = -(t + b) / (t - b); m.m[14] = -(f + n) / (f - n);
    return m;
}

Mat4 matLookAt(Vec3 eye, Vec3 center, Vec3 up) {
    Vec3 f = vNorm(vSub(center, eye));
    Vec3 s = vNorm(vCross(f, up));
    Vec3 u = vCross(s, f);
    Mat4 r = matIdentity();
    r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z;
    r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -vDot(s, eye); r.m[13] = -vDot(u, eye); r.m[14] = vDot(f, eye);
    return r;
}

const float kCubeVerts[] = {
    -0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f, 0.5f, 0.5f,  0, 0, 1,
    -0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f, 0.5f, 0.5f,  0, 0, 1,  -0.5f, 0.5f, 0.5f,  0, 0, 1,
     0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f, 0.5f,-0.5f,  0, 0,-1,
     0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f, 0.5f,-0.5f,  0, 0,-1,   0.5f, 0.5f,-0.5f,  0, 0,-1,
     0.5f,-0.5f, 0.5f,  1, 0, 0,   0.5f,-0.5f,-0.5f,  1, 0, 0,   0.5f, 0.5f,-0.5f,  1, 0, 0,
     0.5f,-0.5f, 0.5f,  1, 0, 0,   0.5f, 0.5f,-0.5f,  1, 0, 0,   0.5f, 0.5f, 0.5f,  1, 0, 0,
    -0.5f,-0.5f,-0.5f, -1, 0, 0,  -0.5f,-0.5f, 0.5f, -1, 0, 0,  -0.5f, 0.5f, 0.5f, -1, 0, 0,
    -0.5f,-0.5f,-0.5f, -1, 0, 0,  -0.5f, 0.5f, 0.5f, -1, 0, 0,  -0.5f, 0.5f,-0.5f, -1, 0, 0,
    -0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f,-0.5f,  0, 1, 0,
    -0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f,-0.5f,  0, 1, 0,  -0.5f, 0.5f,-0.5f,  0, 1, 0,
    -0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f, 0.5f,  0,-1, 0,
    -0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f, 0.5f,  0,-1, 0,  -0.5f,-0.5f, 0.5f,  0,-1, 0,
};

const char* kShadowVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
uniform mat4 uLightSpace;
uniform mat4 uModel;
void main() { gl_Position = uLightSpace * uModel * vec4(aPos, 1.0); }
)";

const char* kShadowFS = R"(#version 300 es
precision highp float;
void main() {}
)";

const char* kSkyVS = R"(#version 300 es
out vec2 vNdc;
void main() {
    float x = (gl_VertexID == 1) ? 3.0 : -1.0;
    float y = (gl_VertexID == 2) ? 3.0 : -1.0;
    vNdc = vec2(x, y);
    gl_Position = vec4(vNdc, 0.9999, 1.0);
}
)";

const char* kSkyFS = R"(#version 300 es
precision highp float;
uniform vec3 uSunDir, uCamForward, uCamRight, uCamUp;
uniform float uTanHalfFov, uAspect;
in vec2 vNdc;
out vec4 fragColor;
vec3 toLin(vec3 c) { return pow(max(c, vec3(0.0001)), vec3(2.2)); }
vec3 aces(vec3 x) { return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14), 0.0, 1.0); }
void main() {
    vec3 dir = normalize(uCamForward + vNdc.x * uAspect * uTanHalfFov * uCamRight + vNdc.y * uTanHalfFov * uCamUp);
    float h = clamp(dir.y, 0.0, 1.0);
    vec3 sky = mix(toLin(vec3(0.68, 0.80, 0.94)), toLin(vec3(0.14, 0.36, 0.78)), pow(max(h, 0.0001), 0.50));
    float sd = max(dot(dir, normalize(uSunDir)), 0.0001);
    sky += vec3(1.4, 1.2, 0.85) * pow(sd, 240.0) * 1.8 + vec3(0.85, 0.72, 0.50) * pow(sd, 10.0) * 0.14;
    fragColor = vec4(pow(max(aces(sky), vec3(0.0001)), vec3(1.0 / 2.2)), 1.0);
}
)";

const char* kMainVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uViewProj, uModel, uLightSpace;
out vec3 vWorldPos, vNormal;
out vec4 vLightSpacePos;
void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    vLightSpacePos = uLightSpace * wp;
    gl_Position = uViewProj * wp;
}
)";

const char* kMainFS = R"(#version 300 es
precision highp float;
uniform vec3 uBaseColor, uSunDir, uCamPos;
uniform float uSmoothness, uEmissive;
uniform int uPattern;
uniform highp sampler2D uShadowMap;
in vec3 vWorldPos, vNormal;
in vec4 vLightSpacePos;
out vec4 fragColor;

vec3 toLin(vec3 c) { return pow(max(c, vec3(0.0001)), vec3(2.2)); }
vec3 aces(vec3 x) { return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14), 0.0, 1.0); }
float hash21(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }

float shadowCalc(vec4 ls, float ndotl) {
    vec3 p = ls.xyz / ls.w * 0.5 + 0.5;
    if (p.x <= 0.0 || p.x >= 1.0 || p.y <= 0.0 || p.y >= 1.0 || p.z >= 1.0) return 0.0;
    float bias = max(0.0022 * (1.0 - ndotl), 0.0007);
    vec2 ts = 1.0 / vec2(textureSize(uShadowMap, 0));
    float s = 0.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            s += (p.z - bias > texture(uShadowMap, p.xy + vec2(float(x), float(y)) * ts).r) ? 1.0 : 0.0;
    return s / 9.0;
}

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(uSunDir);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);

    vec3 albedo = toLin(uBaseColor);
    if (uPattern == 1) {
        float n1 = hash21(floor(vWorldPos.xz * 0.35));
        float n2 = hash21(floor(vWorldPos.xz * 2.2));
        albedo *= mix(0.76, 1.24, n1 * 0.55 + n2 * 0.45);
    } else if (uPattern == 2) {
        albedo *= mix(0.68, 1.22, hash21(floor(vWorldPos.xz * 14.0)));
    }

    float ndotl = max(dot(N, L), 0.0);
    float sh = shadowCalc(vLightSpacePos, ndotl);
    vec3 ambient = mix(vec3(0.09, 0.10, 0.08), vec3(0.18, 0.25, 0.36), N.y * 0.5 + 0.5) * albedo;
    vec3 sunCol = vec3(1.68, 1.56, 1.38);
    vec3 diff = albedo * sunCol * ndotl * (1.0 - sh);
    float spec = pow(max(dot(N, H), 0.0001), mix(10.0, 96.0, uSmoothness)) * mix(0.03, 0.55, uSmoothness);
    vec3 col = ambient + diff + sunCol * spec * ndotl * (1.0 - sh) + albedo * uEmissive;

    float fog = clamp(1.0 - exp(-length(uCamPos - vWorldPos) * 0.0024), 0.0, 1.0);
    col = mix(col, toLin(vec3(0.68, 0.80, 0.94)), fog);
    fragColor = vec4(pow(max(aces(col), vec3(0.0001)), vec3(1.0 / 2.2)), 1.0);
}
)";

GLuint g_cubeVao = 0, g_cubeVbo = 0, g_skyVao = 0;
GLuint g_shadowFbo = 0, g_shadowTex = 0;
GLuint g_shadowProg = 0, g_skyProg = 0, g_mainProg = 0;

GLint uShLightSpace = -1, uShModel = -1;
GLint uSkySunDir = -1, uSkyFwd = -1, uSkyRight = -1, uSkyUp = -1, uSkyTanFov = -1, uSkyAspect = -1;
GLint uViewProj = -1, uModel = -1, uLightSpace = -1;
GLint uBaseColor = -1, uSunDir = -1, uCamPos = -1, uSmoothness = -1, uPattern = -1, uEmissive = -1, uShadowMap = -1;

int g_width = 1, g_height = 1;
float g_yaw = 2.45f, g_pitch = 0.25f, g_dist = 18.0f;
float g_cabYaw = 0.0f, g_cabPitch = -0.04f;

// Thread-safe controls & telemetry
std::atomic<int> g_reverser{1}, g_throttle{0}, g_dynBrake{0}, g_trainBrake{0}, g_indBrake{0}, g_camMode{0};
std::atomic<bool> g_headlightOn{true}, g_resetReq{false};
std::atomic<float> g_tSpeedKmh{0.0f}, g_tLimitKmh{70.0f}, g_tDistM{0.0f};
std::atomic<float> g_tMr{136.0f}, g_tBc{0.0f}, g_tTp{90.0f}, g_tEq{90.0f}, g_tLoad{0.0f}, g_tNextSig{400.0f}, g_tSignedSpd{0.0f};

// Physics state (GL thread only)
float g_distMeters = 0.0f, g_speedMps = 0.0f;
float g_mrPsi = 136.0f, g_eqPsi = 90.0f, g_tpPsi = 90.0f, g_bcPsi = 0.0f;
bool g_compOn = false;
std::chrono::steady_clock::time_point g_lastTime;

GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[1024]; glGetShaderInfoLog(s, sizeof(log), nullptr, log); LOGE("Shader: %s", log); }
    return s;
}

GLuint linkProgram(const char* vsSrc, const char* fsSrc) {
    GLuint vs = compileShader(GL_VERTEX_SHADER, vsSrc), fs = compileShader(GL_FRAGMENT_SHADER, fsSrc);
    GLuint p = glCreateProgram();
    glAttachShader(p, vs); glAttachShader(p, fs); glLinkProgram(p);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { char log[1024]; glGetProgramInfoLog(p, sizeof(log), nullptr, log); LOGE("Link: %s", log); }
    glDeleteShader(vs); glDeleteShader(fs);
    return p;
}

void drawBox(bool mainPass, float tx, float ty, float tz, float sx, float sy, float sz,
             float r, float g, float b, float smooth = 0.25f, int pattern = 0, float emissive = 0.0f) {
    Mat4 m = matBox(tx, ty, tz, sx, sy, sz);
    if (mainPass) {
        glUniformMatrix4fv(uModel, 1, GL_FALSE, m.m);
        glUniform3f(uBaseColor, r, g, b);
        glUniform1f(uSmoothness, smooth);
        glUniform1i(uPattern, pattern);
        glUniform1f(uEmissive, emissive);
    } else {
        glUniformMatrix4fv(uShModel, 1, GL_FALSE, m.m);
    }
    glDrawArrays(GL_TRIANGLES, 0, 36);
}

float routeSpeedLimit(float distM) {
    float c = std::fmod(std::max(0.0f, distM), 1600.0f);
    if (c < 600.0f) return 70.0f;
    if (c < 1000.0f) return 50.0f;
    return 80.0f;
}

void drawScene(bool mainPass, float tz, bool headlightOn, int rev) {
    float trackCenter = std::floor(tz / 24.0f) * 24.0f;
    if (mainPass) {
        drawBox(true, 0.0f, -0.05f, trackCenter, 520.0f, 0.1f, 520.0f, 0.30f, 0.37f, 0.21f, 0.04f, 1);
        drawBox(true, 0.0f, 0.08f, trackCenter, 4.9f, 0.18f, 360.0f, 0.37f, 0.33f, 0.29f, 0.05f, 2);
    }

    float sCenter = std::floor(tz / 1.2f) * 1.2f;
    for (int i = -30; i <= 30; ++i)
        drawBox(mainPass, 0.0f, 0.19f, sCenter + i * 1.2f, 2.35f, 0.10f, 0.24f, 0.44f, 0.42f, 0.40f, 0.10f);

    drawBox(mainPass, -0.5335f, 0.31f, trackCenter, 0.09f, 0.14f, 360.0f, 0.56f, 0.57f, 0.60f, 0.78f);
    drawBox(mainPass,  0.5335f, 0.31f, trackCenter, 0.09f, 0.14f, 360.0f, 0.56f, 0.57f, 0.60f, 0.78f);

    for (int p = -6; p <= 6; ++p) {
        float pz = trackCenter + p * 24.0f;
        drawBox(mainPass, -2.85f, 3.2f, pz, 0.24f, 6.4f, 0.24f, 0.42f, 0.44f, 0.46f, 0.35f);
        drawBox(mainPass,  2.85f, 3.2f, pz, 0.24f, 6.4f, 0.24f, 0.42f, 0.44f, 0.46f, 0.35f);
        drawBox(mainPass,  0.0f,  6.0f, pz, 6.1f, 0.22f, 0.22f, 0.42f, 0.44f, 0.46f, 0.35f);
    }
    if (mainPass) drawBox(true, 0.0f, 5.4f, trackCenter, 0.05f, 0.05f, 360.0f, 0.16f, 0.16f, 0.18f, 0.6f);

    // Scenery trees aligned deterministically to world index
    float treeBase = std::floor(tz / 36.0f) * 36.0f;
    for (int t = -5; t <= 5; ++t) {
        float wz = treeBase + t * 36.0f;
        int idx = static_cast<int>(std::round(wz / 36.0f));
        float h1 = std::fmod(std::abs(std::sin(idx * 12.9898f) * 43758.5453f), 1.0f);
        float h2 = std::fmod(std::abs(std::sin(idx * 78.233f) * 24634.6345f), 1.0f);
        float lx = -8.5f - h1 * 8.0f, rx = 8.5f + h2 * 9.0f;
        drawBox(mainPass, lx, 2.2f, wz, 0.55f, 4.4f, 0.55f, 0.32f, 0.23f, 0.16f, 0.05f);
        drawBox(mainPass, lx, 5.2f + h2 * 1.4f, wz, 3.6f, 3.2f, 3.6f, 0.20f, 0.31f, 0.15f, 0.08f);
        drawBox(mainPass, rx, 2.0f, wz + 14.0f, 0.55f, 4.0f, 0.55f, 0.32f, 0.23f, 0.16f, 0.05f);
        drawBox(mainPass, rx, 5.0f + h1 * 1.2f, wz + 14.0f, 3.4f, 3.0f, 3.4f, 0.22f, 0.34f, 0.16f, 0.08f);
    }

    // Green signals every 400m
    float sigBase = std::floor(tz / 400.0f) * 400.0f;
    for (int s = -1; s <= 1; ++s) {
        float sz = sigBase + s * 400.0f;
        drawBox(mainPass, 2.35f, 2.3f, sz, 0.16f, 4.6f, 0.16f, 0.50f, 0.52f, 0.54f, 0.35f);
        drawBox(mainPass, 2.35f, 4.5f, sz, 0.42f, 0.85f, 0.26f, 0.12f, 0.13f, 0.15f, 0.25f);
        if (mainPass) drawBox(true, 2.35f, 4.68f, sz + 0.14f, 0.20f, 0.20f, 0.05f, 0.15f, 0.98f, 0.38f, 0.9f, 0, 3.2f);
    }

    // KRL Dummy Car
    const float axles[4] = {-6.0f, -4.0f, 4.0f, 6.0f};
    for (float a : axles) drawBox(mainPass, 0.0f, 0.78f, tz + a, 1.35f, 0.80f, 0.80f, 0.20f, 0.21f, 0.24f, 0.55f);
    drawBox(mainPass, 0.0f, 0.90f, tz - 5.0f, 2.1f, 0.42f, 3.2f, 0.13f, 0.14f, 0.16f, 0.30f);
    drawBox(mainPass, 0.0f, 0.90f, tz + 5.0f, 2.1f, 0.42f, 3.2f, 0.13f, 0.14f, 0.16f, 0.30f);
    drawBox(mainPass, 0.0f, 1.30f, tz, 2.65f, 0.45f, 16.4f, 0.16f, 0.17f, 0.20f, 0.25f);
    drawBox(mainPass, 0.0f, 2.75f, tz, 2.85f, 2.55f, 17.0f, 0.85f, 0.87f, 0.89f, 0.55f);
    drawBox(mainPass, 0.0f, 2.24f, tz, 2.89f, 0.40f, 17.04f, 0.90f, 0.28f, 0.09f, 0.48f);
    drawBox(mainPass, 0.0f, 3.12f, tz, 2.88f, 0.88f, 15.2f, 0.08f, 0.12f, 0.17f, 0.88f);
    drawBox(mainPass, 0.0f, 3.18f, tz + 8.51f, 2.35f, 0.96f, 0.06f, 0.07f, 0.11f, 0.16f, 0.92f);
    drawBox(mainPass, 0.0f, 3.18f, tz - 8.51f, 2.35f, 0.96f, 0.06f, 0.07f, 0.11f, 0.16f, 0.92f);
    drawBox(mainPass, 0.0f, 4.10f, tz, 2.68f, 0.24f, 16.8f, 0.36f, 0.38f, 0.41f, 0.35f);
    drawBox(mainPass, 0.0f, 4.38f, tz - 3.8f, 1.75f, 0.34f, 2.7f, 0.62f, 0.64f, 0.67f, 0.40f);
    drawBox(mainPass, 0.0f, 4.38f, tz + 3.8f, 1.75f, 0.34f, 2.7f, 0.62f, 0.64f, 0.67f, 0.40f);
    drawBox(mainPass, 0.0f, 4.82f, tz, 0.08f, 1.15f, 0.08f, 0.28f, 0.29f, 0.31f, 0.50f);
    drawBox(mainPass, 0.0f, 5.38f, tz, 1.35f, 0.08f, 0.20f, 0.24f, 0.25f, 0.27f, 0.60f);

    if (mainPass) {
        float frontZ = (rev >= 0) ? (tz - 8.53f) : (tz + 8.53f);
        float rearZ  = (rev >= 0) ? (tz + 8.53f) : (tz - 8.53f);
        float hEm = headlightOn ? 4.2f : 0.0f;
        float hCol = headlightOn ? 0.98f : 0.28f;
        drawBox(true, -0.82f, 1.98f, frontZ, 0.28f, 0.22f, 0.06f, hCol, hCol * 0.95f, 0.78f, 0.9f, 0, hEm);
        drawBox(true,  0.82f, 1.98f, frontZ, 0.28f, 0.22f, 0.06f, hCol, hCol * 0.95f, 0.78f, 0.9f, 0, hEm);
        drawBox(true, -0.82f, 1.98f, rearZ,  0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, headlightOn ? 2.4f : 0.0f);
        drawBox(true,  0.82f, 1.98f, rearZ,  0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, headlightOn ? 2.4f : 0.0f);
    }
}

void stepPhysics(float dt) {
    if (g_resetReq.exchange(false)) {
        g_distMeters = 0.0f; g_speedMps = 0.0f;
        g_mrPsi = 136.0f; g_eqPsi = 90.0f; g_tpPsi = 90.0f; g_bcPsi = 0.0f;
    }

    int rev = g_reverser.load(), thr = g_throttle.load(), dyn = g_dynBrake.load();
    int trn = g_trainBrake.load(), ind = g_indBrake.load();

    // Air brake system
    float eqTarget = g_eqPsi, eqRate = 10.0f;
    if (trn == 0) { eqTarget = 90.0f; eqRate = 14.0f; }
    else if (trn == 2) { eqTarget = 78.0f; eqRate = 12.0f; }
    else if (trn == 3) { eqTarget = 60.0f; eqRate = 16.0f; }
    else if (trn == 4) { eqTarget = 0.0f; eqRate = 48.0f; }
    if (g_eqPsi < eqTarget) g_eqPsi = std::min(eqTarget, g_eqPsi + eqRate * dt);
    else g_eqPsi = std::max(eqTarget, g_eqPsi - eqRate * dt);

    float tpOld = g_tpPsi;
    if (g_tpPsi > g_eqPsi) g_tpPsi = std::max(g_eqPsi, g_tpPsi - ((trn == 4) ? 40.0f : 15.0f) * dt);
    else if (g_tpPsi < g_eqPsi && g_mrPsi > g_tpPsi + 3.0f)
        g_tpPsi = std::min(g_eqPsi, g_tpPsi + 10.0f * dt);
    if (g_tpPsi > tpOld) g_mrPsi = std::max(70.0f, g_mrPsi - (g_tpPsi - tpOld) * 0.35f);

    if (g_mrPsi < 126.0f) g_compOn = true;
    if (g_mrPsi >= 140.0f) g_compOn = false;
    if (g_compOn) g_mrPsi = std::min(140.0f, g_mrPsi + 3.5f * dt);

    float bcTarget = std::min(g_mrPsi, std::max(std::clamp((90.0f - g_tpPsi) * 1.65f, 0.0f, 64.0f), ind * 0.65f));
    if (g_bcPsi < bcTarget) g_bcPsi = std::min(bcTarget, g_bcPsi + 28.0f * dt);
    else g_bcPsi = std::max(bcTarget, g_bcPsi - 22.0f * dt);

    // Traction & braking
    float absV = std::abs(g_speedMps);
    float traction = 0.0f;
    if (rev != 0 && thr > 0 && dyn == 0) {
        float taper = std::clamp(1.0f - absV / 28.0f, 0.12f, 1.0f);
        traction = rev * (thr / 8.0f) * 1.25f * taper;
    }
    float drag = 0.03f + 0.0011f * absV * absV;
    float brake = (g_bcPsi / 64.0f) * 1.75f + (ind / 100.0f) * 0.70f;
    if (dyn > 0 && absV > 0.25f) brake += (dyn / 8.0f) * 0.95f * std::clamp(absV / 4.0f, 0.2f, 1.0f);

    if (absV < 0.08f && std::abs(traction) <= brake + drag) {
        g_speedMps = 0.0f;
    } else {
        float dir = (absV >= 0.08f) ? (g_speedMps > 0.0f ? 1.0f : -1.0f) : (traction > 0.0f ? 1.0f : -1.0f);
        float prevSign = (g_speedMps >= 0.0f) ? 1.0f : -1.0f;
        g_speedMps += (traction - dir * (drag + brake)) * dt;
        if (absV > 0.08f && ((g_speedMps >= 0.0f ? 1.0f : -1.0f) != prevSign) && std::abs(traction) < brake + drag)
            g_speedMps = 0.0f;
    }
    g_speedMps = std::clamp(g_speedMps, -16.7f, 25.0f);
    g_distMeters += g_speedMps * dt;

    float modSig = std::fmod(std::max(0.0f, g_distMeters), 400.0f);
    g_tSpeedKmh = std::abs(g_speedMps) * 3.6f;
    g_tLimitKmh = routeSpeedLimit(g_distMeters);
    g_tDistM = g_distMeters;
    g_tMr = g_mrPsi; g_tBc = g_bcPsi; g_tTp = g_tpPsi; g_tEq = g_eqPsi;
    g_tLoad = (dyn > 0) ? (dyn * 65.0f) : ((rev != 0 && thr > 0) ? (thr * 100.0f * std::clamp(1.0f - absV / 32.0f, 0.35f, 1.0f)) : 0.0f);
    g_tNextSig = 400.0f - modSig;
    g_tSignedSpd = g_speedMps;
}

} // namespace

extern "C" {

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeInit(JNIEnv*, jclass) {
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glCullFace(GL_BACK);
    glGenVertexArrays(1, &g_cubeVao); glGenBuffers(1, &g_cubeVbo);
    glBindVertexArray(g_cubeVao); glBindBuffer(GL_ARRAY_BUFFER, g_cubeVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kCubeVerts), kCubeVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0);
    glGenVertexArrays(1, &g_skyVao);

    g_shadowProg = linkProgram(kShadowVS, kShadowFS);
    uShLightSpace = glGetUniformLocation(g_shadowProg, "uLightSpace");
    uShModel = glGetUniformLocation(g_shadowProg, "uModel");

    g_skyProg = linkProgram(kSkyVS, kSkyFS);
    uSkySunDir = glGetUniformLocation(g_skyProg, "uSunDir");
    uSkyFwd = glGetUniformLocation(g_skyProg, "uCamForward");
    uSkyRight = glGetUniformLocation(g_skyProg, "uCamRight");
    uSkyUp = glGetUniformLocation(g_skyProg, "uCamUp");
    uSkyTanFov = glGetUniformLocation(g_skyProg, "uTanHalfFov");
    uSkyAspect = glGetUniformLocation(g_skyProg, "uAspect");

    g_mainProg = linkProgram(kMainVS, kMainFS);
    uViewProj = glGetUniformLocation(g_mainProg, "uViewProj");
    uModel = glGetUniformLocation(g_mainProg, "uModel");
    uLightSpace = glGetUniformLocation(g_mainProg, "uLightSpace");
    uBaseColor = glGetUniformLocation(g_mainProg, "uBaseColor");
    uSunDir = glGetUniformLocation(g_mainProg, "uSunDir");
    uCamPos = glGetUniformLocation(g_mainProg, "uCamPos");
    uSmoothness = glGetUniformLocation(g_mainProg, "uSmoothness");
    uPattern = glGetUniformLocation(g_mainProg, "uPattern");
    uEmissive = glGetUniformLocation(g_mainProg, "uEmissive");
    uShadowMap = glGetUniformLocation(g_mainProg, "uShadowMap");

    glGenFramebuffers(1, &g_shadowFbo); glGenTextures(1, &g_shadowTex);
    glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowSize, kShadowSize, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_shadowTex, 0);
    GLenum none = GL_NONE; glDrawBuffers(1, &none); glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    g_lastTime = std::chrono::steady_clock::now();
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeResize(JNIEnv*, jclass, jint w, jint h) {
    g_width = (w > 0) ? w : 1; g_height = (h > 0) ? h : 1;
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeDrag(JNIEnv*, jclass, jfloat dx, jfloat dy) {
    if (g_camMode.load() == 1) {
        g_cabYaw = std::clamp(g_cabYaw - dx * 0.0035f, -0.7f, 0.7f);
        g_cabPitch = std::clamp(g_cabPitch - dy * 0.003f, -0.35f, 0.35f);
    } else {
        g_yaw -= dx * 0.006f;
        g_pitch = std::clamp(g_pitch + dy * 0.005f, 0.06f, 1.35f);
    }
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeZoom(JNIEnv*, jclass, jfloat delta) {
    g_dist = std::clamp(g_dist + delta * 0.04f, 6.0f, 52.0f);
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeSetControls(JNIEnv*, jclass, jint rev, jint thr, jint dyn, jint trn, jint ind) {
    g_reverser = std::clamp((int)rev, -1, 1);
    g_throttle = std::clamp((int)thr, 0, 8);
    g_dynBrake = std::clamp((int)dyn, 0, 8);
    g_trainBrake = std::clamp((int)trn, 0, 4);
    g_indBrake = std::clamp((int)ind, 0, 100);
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeSetCamMode(JNIEnv*, jclass, jint m) {
    g_camMode = std::clamp((int)m, 0, 2);
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeToggleHeadlight(JNIEnv*, jclass) {
    g_headlightOn = !g_headlightOn.load();
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeResetTrain(JNIEnv*, jclass) {
    g_resetReq = true;
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeGetTelemetry(JNIEnv* env, jclass, jfloatArray out) {
    if (!out || env->GetArrayLength(out) < 10) return;
    float buf[10] = {g_tSpeedKmh, g_tLimitKmh, g_tDistM, g_tMr, g_tBc, g_tTp, g_tEq, g_tLoad, g_tNextSig, g_tSignedSpd};
    env->SetFloatArrayRegion(out, 0, 10, buf);
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeRender(JNIEnv*, jclass) {
    auto now = std::chrono::steady_clock::now();
    float dt = std::min(0.05f, std::chrono::duration<float>(now - g_lastTime).count());
    g_lastTime = now;
    stepPhysics(dt);

    float tz = -g_distMeters;
    bool hl = g_headlightOn.load();
    int rev = g_reverser.load();
    Vec3 sunDir = vNorm({0.58f, 0.72f, 0.38f});
    Vec3 lightTarget = {0.0f, 1.0f, tz};
    Vec3 lightPos = {lightTarget.x + sunDir.x * 48.0f, lightTarget.y + sunDir.y * 48.0f, lightTarget.z + sunDir.z * 48.0f};
    Mat4 lightSpace = matMul(matOrtho(-30.0f, 30.0f, -26.0f, 26.0f, 2.0f, 120.0f), matLookAt(lightPos, lightTarget, {0, 1, 0}));

    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glViewport(0, 0, kShadowSize, kShadowSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.0f, 4.0f);
    glUseProgram(g_shadowProg);
    glUniformMatrix4fv(uShLightSpace, 1, GL_FALSE, lightSpace.m);
    glBindVertexArray(g_cubeVao);
    drawScene(false, tz, hl, rev);
    glDisable(GL_POLYGON_OFFSET_FILL);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, g_width, g_height);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    int cm = g_camMode.load();
    Vec3 camPos, target;
    if (cm == 1) {
        camPos = {0.0f, 2.95f, tz - 8.65f};
        target = {camPos.x + std::sin(g_cabYaw) * 40.0f, camPos.y + std::sin(g_cabPitch) * 40.0f, camPos.z - std::cos(g_cabYaw) * 40.0f};
    } else if (cm == 2) {
        target = {0.0f, 2.2f, tz};
        camPos = {10.5f, 2.2f, tz - 22.0f};
    } else {
        target = {0.0f, 2.3f, tz};
        camPos = {target.x + g_dist * std::cos(g_pitch) * std::sin(g_yaw),
                  target.y + g_dist * std::sin(g_pitch),
                  target.z + g_dist * std::cos(g_pitch) * std::cos(g_yaw)};
    }
    Vec3 camFwd = vNorm(vSub(target, camPos));
    Vec3 camRight = vNorm(vCross(camFwd, {0, 1, 0}));
    Vec3 camUp = vCross(camRight, camFwd);
    float fovRad = 50.0f * (3.14159265f / 180.0f);
    float aspect = static_cast<float>(g_width) / static_cast<float>(g_height);
    Mat4 viewProj = matMul(matPerspective(fovRad, aspect, 0.2f, 360.0f), matLookAt(camPos, target, {0, 1, 0}));

    glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE);
    glUseProgram(g_skyProg);
    glUniform3f(uSkySunDir, sunDir.x, sunDir.y, sunDir.z);
    glUniform3f(uSkyFwd, camFwd.x, camFwd.y, camFwd.z);
    glUniform3f(uSkyRight, camRight.x, camRight.y, camRight.z);
    glUniform3f(uSkyUp, camUp.x, camUp.y, camUp.z);
    glUniform1f(uSkyTanFov, std::tan(fovRad * 0.5f));
    glUniform1f(uSkyAspect, aspect);
    glBindVertexArray(g_skyVao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);

    glUseProgram(g_mainProg);
    glUniformMatrix4fv(uViewProj, 1, GL_FALSE, viewProj.m);
    glUniformMatrix4fv(uLightSpace, 1, GL_FALSE, lightSpace.m);
    glUniform3f(uSunDir, sunDir.x, sunDir.y, sunDir.z);
    glUniform3f(uCamPos, camPos.x, camPos.y, camPos.z);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glUniform1i(uShadowMap, 0);
    glBindVertexArray(g_cubeVao);
    drawScene(true, tz, hl, rev);
    glBindVertexArray(0);
}

} // extern "C"
