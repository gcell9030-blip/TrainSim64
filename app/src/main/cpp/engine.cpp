#include <GLES3/gl3.h>
#include <android/log.h>
#include <jni.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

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
uniform mat4 uLightSpace, uModel;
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

// Controls & HUD state (GL thread)
int g_leverVal[5] = {2, 0, 0, 0, 0}; // rev(0=REV,1=N,2=FWD), thr(0..8), dyn(0..8), trn(0=REL..4=EMG), ind(0..20 x5%)
int g_camMode = 0; // 0=ORBIT, 1=KAB, 2=CHASE
bool g_headlightOn = true;
float g_hornFlash = 0.0f;
std::atomic<bool> g_hornTrig{false};
std::atomic<int> g_clockH{0}, g_clockM{0};

// Physics state
float g_distMeters = 0.0f, g_speedMps = 0.0f;
float g_mrPsi = 136.0f, g_eqPsi = 90.0f, g_tpPsi = 90.0f, g_bcPsi = 0.0f;
float g_loadVal = 0.0f;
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

void drawScene(bool mainPass, float tz) {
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

    // Trees (canopy always overlaps trunk top at y=4.8)
    float treeBase = std::floor(tz / 36.0f) * 36.0f;
    for (int t = -5; t <= 5; ++t) {
        float wz = treeBase + t * 36.0f;
        int idx = static_cast<int>(std::round(wz / 36.0f));
        float h1 = std::fmod(std::abs(std::sin(idx * 12.9898f) * 43758.5453f), 1.0f);
        float h2 = std::fmod(std::abs(std::sin(idx * 78.233f) * 24634.6345f), 1.0f);
        float lx = -8.5f - h1 * 8.0f, rx = 8.5f + h2 * 9.0f;
        drawBox(mainPass, lx, 2.4f, wz, 0.55f, 4.8f, 0.55f, 0.32f, 0.23f, 0.16f, 0.05f);
        drawBox(mainPass, lx, 5.0f + h2 * 0.7f, wz, 3.6f, 3.2f, 3.6f, 0.20f, 0.31f, 0.15f, 0.08f);
        drawBox(mainPass, rx, 2.3f, wz + 14.0f, 0.55f, 4.6f, 0.55f, 0.32f, 0.23f, 0.16f, 0.05f);
        drawBox(mainPass, rx, 4.8f + h1 * 0.7f, wz + 14.0f, 3.4f, 3.0f, 3.4f, 0.22f, 0.34f, 0.16f, 0.08f);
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
    int rev = g_leverVal[0] - 1;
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
        float hEm = g_headlightOn ? 4.2f : 0.0f;
        float hCol = g_headlightOn ? 0.98f : 0.28f;
        drawBox(true, -0.82f, 1.98f, frontZ, 0.28f, 0.22f, 0.06f, hCol, hCol * 0.95f, 0.78f, 0.9f, 0, hEm);
        drawBox(true,  0.82f, 1.98f, frontZ, 0.28f, 0.22f, 0.06f, hCol, hCol * 0.95f, 0.78f, 0.9f, 0, hEm);
        drawBox(true, -0.82f, 1.98f, rearZ,  0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, g_headlightOn ? 2.4f : 0.0f);
        drawBox(true,  0.82f, 1.98f, rearZ,  0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, g_headlightOn ? 2.4f : 0.0f);
    }
}

void stepPhysics(float dt) {
    if (g_hornFlash > 0.0f) g_hornFlash = std::max(0.0f, g_hornFlash - dt);

    int rev = g_leverVal[0] - 1;
    int thr = g_leverVal[1];
    int dyn = g_leverVal[2];
    int trn = g_leverVal[3];
    int ind = g_leverVal[4] * 5;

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
    g_loadVal = (dyn > 0) ? (dyn * 65.0f) : ((rev != 0 && thr > 0) ? (thr * 100.0f * std::clamp(1.0f - absV / 32.0f, 0.35f, 1.0f)) : 0.0f);
}

// 8x8 ASCII 32..95 bitmap font + solid white block at glyph 64
const unsigned char kFont8x8[65][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, {0x18,0x18,0x18,0x18,0x18,0x00,0x18,0x00},
    {0x66,0x66,0x24,0x00,0x00,0x00,0x00,0x00}, {0x24,0x7E,0x24,0x24,0x7E,0x24,0x00,0x00},
    {0x18,0x3E,0x58,0x3C,0x1A,0x7C,0x18,0x00}, {0x62,0x64,0x08,0x10,0x26,0x46,0x00,0x00},
    {0x30,0x48,0x30,0x4A,0x44,0x3A,0x00,0x00}, {0x18,0x18,0x10,0x00,0x00,0x00,0x00,0x00},
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00},
    {0x00,0x24,0x18,0x7E,0x18,0x24,0x00,0x00}, {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00},
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00},
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, {0x02,0x04,0x08,0x10,0x20,0x40,0x00,0x00},
    {0x3C,0x66,0x6E,0x76,0x66,0x66,0x3C,0x00}, {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00},
    {0x3C,0x66,0x06,0x1C,0x30,0x66,0x7E,0x00}, {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00},
    {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00}, {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00},
    {0x1C,0x30,0x60,0x7C,0x66,0x66,0x3C,0x00}, {0x7E,0x66,0x0C,0x18,0x18,0x18,0x18,0x00},
    {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00}, {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x38,0x00},
    {0x00,0x18,0x18,0x00,0x18,0x18,0x00,0x00}, {0x00,0x18,0x18,0x00,0x18,0x18,0x30,0x00},
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, {0x00,0x00,0x7E,0x00,0x7E,0x00,0x00,0x00},
    {0x60,0x30,0x18,0x0C,0x18,0x30,0x60,0x00}, {0x3C,0x66,0x0C,0x18,0x18,0x00,0x18,0x00},
    {0x3C,0x66,0x6E,0x6E,0x60,0x62,0x3C,0x00}, {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00},
    {0x7C,0x66,0x66,0x7C,0x66,0x66,0x7C,0x00}, {0x3C,0x66,0x60,0x60,0x60,0x66,0x3C,0x00},
    {0x78,0x6C,0x66,0x66,0x66,0x6C,0x78,0x00}, {0x7E,0x60,0x60,0x78,0x60,0x60,0x7E,0x00},
    {0x7E,0x60,0x60,0x78,0x60,0x60,0x60,0x00}, {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3E,0x00},
    {0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x00}, {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00},
    {0x1E,0x0C,0x0C,0x0C,0x6C,0x6C,0x38,0x00}, {0x66,0x6C,0x78,0x70,0x78,0x6C,0x66,0x00},
    {0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x00}, {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00},
    {0x66,0x76,0x7E,0x7E,0x6E,0x66,0x66,0x00}, {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00},
    {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00}, {0x3C,0x66,0x66,0x66,0x6A,0x6C,0x36,0x00},
    {0x7C,0x66,0x66,0x7C,0x6C,0x66,0x66,0x00}, {0x3C,0x66,0x60,0x3C,0x06,0x66,0x3C,0x00},
    {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, {0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00},
    {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00}, {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00},
    {0x66,0x66,0x3C,0x18,0x3C,0x66,0x66,0x00}, {0x66,0x66,0x66,0x3C,0x18,0x18,0x18,0x00},
    {0x7E,0x06,0x0C,0x18,0x30,0x60,0x7E,0x00}, {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00},
    {0x40,0x20,0x10,0x08,0x04,0x02,0x00,0x00}, {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00},
    {0x10,0x38,0x6C,0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7E},
    {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}
};

const char* kHudVS = R"(#version 300 es
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aCol;
uniform vec2 uScreen;
out vec2 vUv;
out vec4 vCol;
void main() {
    vec2 ndc = vec2((aPos.x / uScreen.x) * 2.0 - 1.0, 1.0 - (aPos.y / uScreen.y) * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    vUv = aUv;
    vCol = aCol;
}
)";

const char* kHudFS = R"(#version 300 es
precision mediump float;
uniform sampler2D uFontTex;
in vec2 vUv;
in vec4 vCol;
out vec4 fragColor;
void main() {
    float a = texture(uFontTex, vUv).r;
    fragColor = vec4(vCol.rgb, vCol.a * a);
}
)";

struct HudVert { float x, y, u, v, r, g, b, a; };
GLuint g_hudVao = 0, g_hudVbo = 0, g_hudTex = 0, g_hudProg = 0;
GLint uHudScreen = -1, uHudTex = -1;
std::vector<HudVert> g_hudVerts;

int g_leverPid[5] = {-1, -1, -1, -1, -1};
int g_camPid0 = -1, g_camPid1 = -1;
float g_camX0 = 0.0f, g_camY0 = 0.0f, g_pinchDist = -1.0f;

constexpr float kSolidU = (64.5f * 8.0f) / (65.0f * 8.0f);
constexpr float kSolidV = 0.5f;

void hudTri(float x0, float y0, float u0, float v0,
            float x1, float y1, float u1, float v1,
            float x2, float y2, float u2, float v2,
            float r, float g, float b, float a) {
    g_hudVerts.push_back({x0, y0, u0, v0, r, g, b, a});
    g_hudVerts.push_back({x1, y1, u1, v1, r, g, b, a});
    g_hudVerts.push_back({x2, y2, u2, v2, r, g, b, a});
}

void hudRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    hudTri(x, y, kSolidU, kSolidV, x + w, y, kSolidU, kSolidV, x + w, y + h, kSolidU, kSolidV, r, g, b, a);
    hudTri(x, y, kSolidU, kSolidV, x + w, y + h, kSolidU, kSolidV, x, y + h, kSolidU, kSolidV, r, g, b, a);
}

void hudGradV(float x, float y, float w, float h, float r, float g, float b, float aTop, float aBot) {
    g_hudVerts.push_back({x, y, kSolidU, kSolidV, r, g, b, aTop});
    g_hudVerts.push_back({x + w, y, kSolidU, kSolidV, r, g, b, aTop});
    g_hudVerts.push_back({x + w, y + h, kSolidU, kSolidV, r, g, b, aBot});
    g_hudVerts.push_back({x, y, kSolidU, kSolidV, r, g, b, aTop});
    g_hudVerts.push_back({x + w, y + h, kSolidU, kSolidV, r, g, b, aBot});
    g_hudVerts.push_back({x, y + h, kSolidU, kSolidV, r, g, b, aBot});
}

void hudBoxOutline(float x, float y, float w, float h, float t, float r, float g, float b, float a) {
    hudRect(x, y, w, t, r, g, b, a);
    hudRect(x, y + h - t, w, t, r, g, b, a);
    hudRect(x, y + t, t, h - 2.0f * t, r, g, b, a);
    hudRect(x + w - t, y + t, t, h - 2.0f * t, r, g, b, a);
}

void hudCircle(float cx, float cy, float rad, int segs, float r, float g, float b, float a) {
    for (int i = 0; i < segs; ++i) {
        float t0 = (i / (float)segs) * 6.2831853f;
        float t1 = ((i + 1) / (float)segs) * 6.2831853f;
        hudTri(cx, cy, kSolidU, kSolidV,
               cx + std::cos(t0) * rad, cy + std::sin(t0) * rad, kSolidU, kSolidV,
               cx + std::cos(t1) * rad, cy + std::sin(t1) * rad, kSolidU, kSolidV, r, g, b, a);
    }
}

void hudText(const char* str, float x, float y, float scale, int align, float r, float g, float b, float a) {
    int len = static_cast<int>(std::strlen(str));
    if (len == 0) return;
    float adv = 8.0f * scale, totalW = len * adv, sx = x;
    if (align == 1) sx -= totalW * 0.5f;
    else if (align == 2) sx -= totalW;

    for (int pass = 0; pass < 2; ++pass) {
        float ox = (pass == 0) ? scale * 0.85f : 0.0f, oy = (pass == 0) ? scale * 0.85f : 0.0f;
        float cr = (pass == 0) ? 0.02f : r, cg = (pass == 0) ? 0.03f : g;
        float cb = (pass == 0) ? 0.04f : b, ca = (pass == 0) ? a * 0.72f : a;
        for (int i = 0; i < len; ++i) {
            unsigned char ch = static_cast<unsigned char>(str[i]);
            if (ch >= 'a' && ch <= 'z') ch -= 32;
            int gi = (ch >= 32 && ch <= 95) ? (ch - 32) : 0;
            if (gi == 0) continue;
            float u0 = (gi * 8.0f) / (65.0f * 8.0f), u1 = ((gi + 1) * 8.0f) / (65.0f * 8.0f);
            float gx = sx + i * adv + ox, gy = y + oy, gw = 8.0f * scale;
            hudTri(gx, gy, u0, 0.0f, gx + gw, gy, u1, 0.0f, gx + gw, gy + gw, u1, 1.0f, cr, cg, cb, ca);
            hudTri(gx, gy, u0, 0.0f, gx + gw, gy + gw, u1, 1.0f, gx, gy + gw, u0, 1.0f, cr, cg, cb, ca);
        }
    }
}

struct HudLayout {
    float u, w, h, slotW, rightEnd, trackTop, trackBot, iconY, camY, panelRight, panelLeft;
};

HudLayout getHudLayout() {
    HudLayout L{};
    L.w = static_cast<float>(g_width); L.h = static_cast<float>(g_height);
    L.u = std::max(1.0f, std::min(L.h / 360.0f, L.w / 760.0f));
    L.slotW = 40.0f * L.u; L.rightEnd = L.w - 14.0f * L.u;
    L.trackBot = L.h - 24.0f * L.u; L.trackTop = L.h - 102.0f * L.u;
    L.iconY = L.h - 127.0f * L.u; L.camY = L.h - 14.0f * L.u;
    L.panelRight = L.rightEnd - 5.0f * L.slotW - 14.0f * L.u;
    L.panelLeft = L.panelRight - 142.0f * L.u;
    return L;
}

float hudSlotCx(const HudLayout& L, int idx) {
    return L.rightEnd - (4 - idx) * L.slotW - L.slotW * 0.5f;
}

void initHud() {
    unsigned char texData[8 * 65 * 8]{};
    for (int g = 0; g < 65; ++g)
        for (int row = 0; row < 8; ++row)
            for (int col = 0; col < 8; ++col)
                texData[row * (65 * 8) + g * 8 + col] = (kFont8x8[g][row] & (0x80 >> col)) ? 255 : 0;

    glGenTextures(1, &g_hudTex);
    glBindTexture(GL_TEXTURE_2D, g_hudTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, 65 * 8, 8, 0, GL_RED, GL_UNSIGNED_BYTE, texData);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    g_hudProg = linkProgram(kHudVS, kHudFS);
    uHudScreen = glGetUniformLocation(g_hudProg, "uScreen");
    uHudTex = glGetUniformLocation(g_hudProg, "uFontTex");

    glGenVertexArrays(1, &g_hudVao); glGenBuffers(1, &g_hudVbo);
    glBindVertexArray(g_hudVao); glBindBuffer(GL_ARRAY_BUFFER, g_hudVbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(HudVert), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(HudVert), reinterpret_cast<void*>(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(HudVert), reinterpret_cast<void*>(4 * sizeof(float)));
    glBindVertexArray(0);
}

void drawHud() {
    HudLayout L = getHudLayout();
    float u = L.u;
    g_hudVerts.clear();

    hudGradV(0.0f, 0.0f, L.w, 34.0f * u, 0.02f, 0.03f, 0.05f, 0.45f, 0.0f);
    hudGradV(0.0f, L.h - 144.0f * u, L.w, 144.0f * u, 0.02f, 0.03f, 0.05f, 0.0f, 0.68f);

    const char* camNames[3] = {"ORBIT", "KAB", "CHASE"};
    char topBuf[64], clkBuf[16];
    std::snprintf(topBuf, sizeof(topBuf), "TRAINSIM64  -  %s  -  %.2f KM", camNames[g_camMode], std::max(0.0f, g_distMeters) / 1000.0f);
    hudText(topBuf, 14.0f * u, 10.0f * u, 1.35f * u, 0, 0.94f, 0.96f, 0.98f, 0.92f);
    std::snprintf(clkBuf, sizeof(clkBuf), "%02d:%02d", g_clockH.load(), g_clockM.load());
    hudText(clkBuf, L.w - 14.0f * u, 10.0f * u, 1.45f * u, 2, 0.94f, 0.96f, 0.98f, 0.92f);

    float ax = 14.0f * u, ay = L.h - 52.0f * u, aw = 40.0f * u;
    hudRect(ax, ay, aw, aw, 0.08f, 0.10f, 0.13f, 0.72f);
    hudBoxOutline(ax, ay, aw, aw, 1.0f * u, 1.0f, 1.0f, 1.0f, 0.35f);
    hudCircle(ax + aw * 0.5f, ay + 16.0f * u, 7.0f * u, 14, 0.85f, 0.75f, 0.65f, 1.0f);
    hudRect(ax + 11.0f * u, ay + 8.0f * u, 18.0f * u, 5.0f * u, 0.16f, 0.27f, 0.44f, 1.0f);
    hudRect(ax + 8.0f * u, ay + 25.0f * u, 24.0f * u, 13.0f * u, 0.13f, 0.23f, 0.38f, 1.0f);

    float sx = ax + aw + 12.0f * u, ex = L.panelLeft - 14.0f * u;
    if (ex - sx > 80.0f * u) {
        float lineY = L.h - 22.0f * u, spanM = 1200.0f, pxM = (ex - sx) / spanM;
        float baseD = std::max(0.0f, g_distMeters);
        hudRect(sx, lineY - 0.8f * u, ex - sx, 1.6f * u, 1.0f, 1.0f, 1.0f, 0.80f);

        float firstTick = std::ceil(baseD / 200.0f) * 200.0f;
        for (float d = firstTick; d <= baseD + spanM; d += 200.0f) {
            float tx = sx + (d - baseD) * pxM;
            hudRect(tx - 0.5f * u, lineY - 16.0f * u, 1.0f * u, 20.0f * u, 1.0f, 1.0f, 1.0f, 0.32f);
            char dBuf[16]; std::snprintf(dBuf, sizeof(dBuf), "%.1f", d / 1000.0f);
            hudText(dBuf, tx, lineY + 6.0f * u, 0.95f * u, 1, 0.9f, 0.92f, 0.95f, 0.78f);
        }
        int cycStart = static_cast<int>(std::floor(baseD / 1600.0f));
        const float offs[3] = {0.0f, 600.0f, 1000.0f};
        const char* limStr[3] = {"70", "50", "80"};
        for (int cy = cycStart; cy <= cycStart + 2; ++cy) {
            for (int k = 0; k < 3; ++k) {
                float d = cy * 1600.0f + offs[k];
                if (d < baseD || d > baseD + spanM) continue;
                float tx = sx + (d - baseD) * pxM;
                hudRect(tx - 0.8f * u, lineY - 24.0f * u, 1.6f * u, 24.0f * u, 1.0f, 0.84f, 0.30f, 0.85f);
                hudText(limStr[k], tx, lineY - 34.0f * u, 1.05f * u, 1, 1.0f, 0.86f, 0.35f, 0.95f);
            }
        }
        float firstSig = std::ceil(baseD / 400.0f) * 400.0f;
        for (float d = firstSig; d <= baseD + spanM; d += 400.0f) {
            float tx = sx + (d - baseD) * pxM;
            hudCircle(tx, lineY, 5.2f * u, 12, 0.16f, 0.92f, 0.36f, 0.35f);
            hudCircle(tx, lineY, 2.6f * u, 12, 0.22f, 1.0f, 0.45f, 1.0f);
        }
        hudTri(sx - 2.0f * u, lineY - 4.5f * u, kSolidU, kSolidV,
               sx + 6.0f * u, lineY, kSolidU, kSolidV,
               sx - 2.0f * u, lineY + 4.5f * u, kSolidU, kSolidV, 1.0f, 1.0f, 1.0f, 1.0f);
    }

    int spdInt = static_cast<int>(std::round(std::abs(g_speedMps) * 3.6f));
    int limInt = static_cast<int>(std::round(routeSpeedLimit(g_distMeters)));
    char spdBuf[16], limBuf[16];
    std::snprintf(spdBuf, sizeof(spdBuf), "%d", spdInt);
    std::snprintf(limBuf, sizeof(limBuf), "/ %d", limInt);
    hudText(spdBuf, L.panelLeft + 62.0f * u, L.h - 92.0f * u, 4.2f * u, 2, 1.0f, 1.0f, 1.0f, 1.0f);
    hudText(limBuf, L.panelLeft + 68.0f * u, L.h - 79.0f * u, 1.9f * u, 0, 0.85f, 0.88f, 0.92f, 0.82f);
    hudText("KM/H", L.panelLeft + 92.0f * u, L.h - 62.0f * u, 1.05f * u, 0, 0.85f, 0.88f, 0.92f, 0.72f);

    char vCs[16], vMr[16], vTl[16], vBc[16], vEq[16], vTp[16];
    char revC = (g_leverVal[0] == 2) ? 'F' : (g_leverVal[0] == 1 ? 'N' : 'R');
    std::snprintf(vCs, sizeof(vCs), "%c-%d", revC, g_leverVal[1]);
    std::snprintf(vMr, sizeof(vMr), "%d", static_cast<int>(std::round(g_mrPsi)));
    std::snprintf(vTl, sizeof(vTl), "%d", static_cast<int>(std::round(g_loadVal)));
    std::snprintf(vBc, sizeof(vBc), "%d", static_cast<int>(std::round(g_bcPsi)));
    std::snprintf(vEq, sizeof(vEq), "%d", static_cast<int>(std::round(g_eqPsi)));
    std::snprintf(vTp, sizeof(vTp), "%d", static_cast<int>(std::round(g_tpPsi)));
    const char* gLbl[3][2] = {{"CS", "MR"}, {"TL", "BC"}, {"EQ", "TP"}};
    const char* gVal[3][2] = {{vCs, vMr}, {vTl, vBc}, {vEq, vTp}};
    float bw = 69.0f * u, bh = 14.5f * u, gap = 4.0f * u;
    for (int r = 0; r < 3; ++r) {
        float by = L.h - 50.0f * u + r * (bh + 3.0f * u);
        for (int c = 0; c < 2; ++c) {
            float bx = L.panelLeft + c * (bw + gap);
            hudRect(bx, by, bw, bh, 0.06f, 0.08f, 0.10f, 0.65f);
            hudBoxOutline(bx, by, bw, bh, 0.8f * u, 1.0f, 1.0f, 1.0f, 0.30f);
            hudText(gLbl[r][c], bx + 4.0f * u, by + 3.5f * u, 1.0f * u, 0, 0.8f, 0.85f, 0.9f, 0.78f);
            hudText(gVal[r][c], bx + bw - 4.0f * u, by + 3.5f * u, 1.05f * u, 2, 1.0f, 1.0f, 1.0f, 0.96f);
        }
    }

    const char* btnTags[5] = {"LMP", "KLK", "RST", "EMG", "CAM"};
    for (int i = 0; i < 5; ++i) {
        float cx = hudSlotCx(L, i);
        float br = 0.07f, bg = 0.09f, bb = 0.12f, ba = 0.55f;
        if (i == 0 && g_headlightOn) { br = 0.75f; bg = 0.58f; bb = 0.12f; ba = 0.82f; }
        else if (i == 1 && g_hornFlash > 0.0f) { br = 0.18f; bg = 0.52f; bb = 0.88f; ba = 0.88f; }
        else if (i == 3 && g_leverVal[3] == 4) { br = 0.82f; bg = 0.20f; bb = 0.18f; ba = 0.90f; }
        hudCircle(cx, L.iconY, 10.5f * u, 16, br, bg, bb, ba);
        hudText(btnTags[i], cx, L.iconY - 3.6f * u, 0.92f * u, 1, 1.0f, 1.0f, 1.0f, 0.95f);
    }

    const int maxV[5] = {2, 8, 8, 4, 20};
    const bool inv[5] = {false, false, false, true, false};
    const char* trnNames[5] = {"REL", "LAP", "INI", "APP", "EMG"};
    float span = L.trackBot - L.trackTop;
    for (int i = 0; i < 5; ++i) {
        float cx = hudSlotCx(L, i);
        char valStr[16];
        if (i == 0) std::snprintf(valStr, sizeof(valStr), "%s", g_leverVal[0] == 2 ? "FWD" : (g_leverVal[0] == 1 ? "N" : "REV"));
        else if (i == 1) std::snprintf(valStr, sizeof(valStr), "%d", g_leverVal[1]);
        else if (i == 2) { if (g_leverVal[2] == 0) std::snprintf(valStr, sizeof(valStr), "OFF"); else std::snprintf(valStr, sizeof(valStr), "D%d", g_leverVal[2]); }
        else if (i == 3) std::snprintf(valStr, sizeof(valStr), "%s", trnNames[g_leverVal[3]]);
        else std::snprintf(valStr, sizeof(valStr), "%d%%", g_leverVal[4] * 5);
        bool emgRed = (i == 3 && g_leverVal[3] == 4);
        hudText(valStr, cx, L.trackTop - 15.0f * u, 1.08f * u, 1, 1.0f, emgRed ? 0.35f : 1.0f, emgRed ? 0.35f : 1.0f, 0.96f);
        hudRect(cx - 2.5f * u, L.trackTop, 5.0f * u, span, 0.08f, 0.10f, 0.13f, 0.62f);

        float ratio = g_leverVal[i] / static_cast<float>(maxV[i]);
        float hy = inv[i] ? (L.trackTop + ratio * span) : (L.trackBot - ratio * span);
        float fr = 0.80f, fg = 0.84f, fb = 0.88f;
        if (i == 1) { fr = 0.28f; fg = 0.76f; fb = 0.96f; }
        else if (i == 2) { fr = 1.0f; fg = 0.72f; fb = 0.28f; }
        else if (i == 3) { fr = 0.90f; fg = 0.22f; fb = 0.20f; }
        if (inv[i]) hudRect(cx - 2.0f * u, L.trackTop, 4.0f * u, hy - L.trackTop, fr, fg, fb, 0.82f);
        else hudRect(cx - 2.0f * u, hy, 4.0f * u, L.trackBot - hy, fr, fg, fb, 0.82f);

        int ticks = (i == 4) ? 4 : maxV[i];
        for (int t = 0; t <= ticks; ++t)
            hudRect(cx - 6.5f * u, L.trackTop + (t / static_cast<float>(ticks)) * span - 0.5f * u, 13.0f * u, 1.0f * u, 1.0f, 1.0f, 1.0f, 0.42f);

        if (i == 3) {
            hudTri(cx - 9.5f * u, hy - 5.0f * u, kSolidU, kSolidV, cx + 9.5f * u, hy - 5.0f * u, kSolidU, kSolidV, cx + 6.5f * u, hy + 6.0f * u, kSolidU, kSolidV, 0.92f, 0.20f, 0.18f, 1.0f);
            hudTri(cx - 9.5f * u, hy - 5.0f * u, kSolidU, kSolidV, cx + 6.5f * u, hy + 6.0f * u, kSolidU, kSolidV, cx - 6.5f * u, hy + 6.0f * u, kSolidU, kSolidV, 0.92f, 0.20f, 0.18f, 1.0f);
        } else {
            hudRect(cx - 10.0f * u, hy - 4.2f * u, 20.0f * u, 8.4f * u, 0.93f, 0.95f, 0.97f, 1.0f);
            hudRect(cx - 7.0f * u, hy - 0.6f * u, 14.0f * u, 1.2f * u, 0.16f, 0.20f, 0.25f, 1.0f);
        }
    }

    float tabLeft = L.rightEnd - 5.0f * L.slotW, tabW = (5.0f * L.slotW) / 3.0f;
    for (int i = 0; i < 3; ++i) {
        float cx = tabLeft + tabW * (i + 0.5f); bool act = (i == g_camMode);
        if (act) hudRect(tabLeft + tabW * i + 4.0f * u, L.camY - 2.0f * u, tabW - 8.0f * u, 1.6f * u, 0.31f, 0.76f, 0.97f, 0.95f);
        hudText(camNames[i], cx, L.camY + 1.5f * u, 0.98f * u, 1, act ? 0.31f : 0.85f, act ? 0.76f : 0.88f, act ? 0.97f : 0.92f, act ? 1.0f : 0.60f);
    }

    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(g_hudProg); glUniform2f(uHudScreen, L.w, L.h);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_hudTex); glUniform1i(uHudTex, 0);
    glBindVertexArray(g_hudVao); glBindBuffer(GL_ARRAY_BUFFER, g_hudVbo);
    glBufferData(GL_ARRAY_BUFFER, g_hudVerts.size() * sizeof(HudVert), g_hudVerts.data(), GL_DYNAMIC_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(g_hudVerts.size()));
    glBindVertexArray(0);
    glDisable(GL_BLEND); glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
}

void updateLeverTouch(const HudLayout& L, int lv, float y) {
    const int maxV[5] = {2, 8, 8, 4, 20};
    const bool inv[5] = {false, false, false, true, false};
    float span = L.trackBot - L.trackTop;
    float frac = inv[lv] ? std::clamp((y - L.trackTop) / span, 0.0f, 1.0f)
                         : std::clamp((L.trackBot - y) / span, 0.0f, 1.0f);
    g_leverVal[lv] = static_cast<int>(std::lround(frac * maxV[lv]));
}

void processTouch(int action, int actionIdx, int count, const int* ids, const float* xs, const float* ys) {
    HudLayout L = getHudLayout(); float u = L.u;
    if (action == 0 || action == 5) {
        if (actionIdx < 0 || actionIdx >= count) return;
        int pid = ids[actionIdx]; float x = xs[actionIdx], y = ys[actionIdx];
        if (std::abs(y - L.iconY) <= 14.0f * u) {
            for (int i = 0; i < 5; ++i) {
                if (std::abs(x - hudSlotCx(L, i)) <= L.slotW * 0.46f) {
                    if (i == 0) g_headlightOn = !g_headlightOn;
                    else if (i == 1) { g_hornFlash = 0.55f; g_hornTrig = true; }
                    else if (i == 2) {
                        g_leverVal[0] = 2; g_leverVal[1] = 0; g_leverVal[2] = 0; g_leverVal[3] = 0; g_leverVal[4] = 0;
                        g_distMeters = 0.0f; g_speedMps = 0.0f; g_mrPsi = 136.0f; g_eqPsi = 90.0f; g_tpPsi = 90.0f; g_bcPsi = 0.0f;
                    } else if (i == 3) { g_leverVal[1] = 0; g_leverVal[3] = 4; }
                    else g_camMode = (g_camMode + 1) % 3;
                    return;
                }
            }
        }
        float tabLeft = L.rightEnd - 5.0f * L.slotW;
        if (y >= L.h - 20.0f * u && x >= tabLeft && x <= L.rightEnd) {
            g_camMode = std::clamp(static_cast<int>(((x - tabLeft) / (5.0f * L.slotW)) * 3.0f), 0, 2);
            return;
        }
        if (y >= L.trackTop - 12.0f * u && y <= L.trackBot + 12.0f * u) {
            for (int i = 0; i < 5; ++i) {
                if (std::abs(x - hudSlotCx(L, i)) <= L.slotW * 0.48f && g_leverPid[i] == -1) {
                    g_leverPid[i] = pid; updateLeverTouch(L, i, y); return;
                }
            }
        }
        if (g_camPid0 == -1) { g_camPid0 = pid; g_camX0 = x; g_camY0 = y; g_pinchDist = -1.0f; }
        else if (g_camPid1 == -1) {
            g_camPid1 = pid;
            for (int i = 0; i < count; ++i) if (ids[i] == g_camPid0) { g_pinchDist = std::hypot(xs[i] - x, ys[i] - y); break; }
        }
        return;
    }
    if (action == 2) {
        int i0 = -1, i1 = -1;
        for (int i = 0; i < count; ++i) {
            for (int lv = 0; lv < 5; ++lv) if (g_leverPid[lv] == ids[i]) updateLeverTouch(L, lv, ys[i]);
            if (ids[i] == g_camPid0) i0 = i;
            if (ids[i] == g_camPid1) i1 = i;
        }
        if (i0 >= 0 && i1 >= 0) {
            float d = std::hypot(xs[i0] - xs[i1], ys[i0] - ys[i1]);
            if (g_pinchDist > 0.0f) g_dist = std::clamp(g_dist + (g_pinchDist - d) * 0.04f, 6.0f, 52.0f);
            g_pinchDist = d;
        } else if (i0 >= 0 && g_camPid1 == -1) {
            float dx = xs[i0] - g_camX0, dy = ys[i0] - g_camY0; g_camX0 = xs[i0]; g_camY0 = ys[i0];
            if (g_camMode == 1) { g_cabYaw = std::clamp(g_cabYaw - dx * 0.0035f, -0.7f, 0.7f); g_cabPitch = std::clamp(g_cabPitch - dy * 0.003f, -0.35f, 0.35f); }
            else { g_yaw -= dx * 0.006f; g_pitch = std::clamp(g_pitch + dy * 0.005f, 0.06f, 1.35f); }
        }
        return;
    }
    if (action == 6) {
        if (actionIdx < 0 || actionIdx >= count) return;
        int pid = ids[actionIdx];
        for (int lv = 0; lv < 5; ++lv) if (g_leverPid[lv] == pid) g_leverPid[lv] = -1;
        if (g_camPid1 == pid) { g_camPid1 = -1; g_pinchDist = -1.0f; for (int i = 0; i < count; ++i) if (ids[i] == g_camPid0) { g_camX0 = xs[i]; g_camY0 = ys[i]; } }
        else if (g_camPid0 == pid) { g_camPid0 = g_camPid1; g_camPid1 = -1; g_pinchDist = -1.0f; for (int i = 0; i < count; ++i) if (ids[i] == g_camPid0) { g_camX0 = xs[i]; g_camY0 = ys[i]; } }
        return;
    }
    if (action == 1 || action == 3) { for (int lv = 0; lv < 5; ++lv) g_leverPid[lv] = -1; g_camPid0 = -1; g_camPid1 = -1; g_pinchDist = -1.0f; }
}

} // namespace

extern "C" {

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeInit(JNIEnv*, jclass) {
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glCullFace(GL_BACK);
    glGenVertexArrays(1, &g_cubeVao); glGenBuffers(1, &g_cubeVbo);
    glBindVertexArray(g_cubeVao); glBindBuffer(GL_ARRAY_BUFFER, g_cubeVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kCubeVerts), kCubeVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0); glGenVertexArrays(1, &g_skyVao);

    g_shadowProg = linkProgram(kShadowVS, kShadowFS);
    uShLightSpace = glGetUniformLocation(g_shadowProg, "uLightSpace"); uShModel = glGetUniformLocation(g_shadowProg, "uModel");
    g_skyProg = linkProgram(kSkyVS, kSkyFS);
    uSkySunDir = glGetUniformLocation(g_skyProg, "uSunDir"); uSkyFwd = glGetUniformLocation(g_skyProg, "uCamForward");
    uSkyRight = glGetUniformLocation(g_skyProg, "uCamRight"); uSkyUp = glGetUniformLocation(g_skyProg, "uCamUp");
    uSkyTanFov = glGetUniformLocation(g_skyProg, "uTanHalfFov"); uSkyAspect = glGetUniformLocation(g_skyProg, "uAspect");
    g_mainProg = linkProgram(kMainVS, kMainFS);
    uViewProj = glGetUniformLocation(g_mainProg, "uViewProj"); uModel = glGetUniformLocation(g_mainProg, "uModel");
    uLightSpace = glGetUniformLocation(g_mainProg, "uLightSpace"); uBaseColor = glGetUniformLocation(g_mainProg, "uBaseColor");
    uSunDir = glGetUniformLocation(g_mainProg, "uSunDir"); uCamPos = glGetUniformLocation(g_mainProg, "uCamPos");
    uSmoothness = glGetUniformLocation(g_mainProg, "uSmoothness"); uPattern = glGetUniformLocation(g_mainProg, "uPattern");
    uEmissive = glGetUniformLocation(g_mainProg, "uEmissive"); uShadowMap = glGetUniformLocation(g_mainProg, "uShadowMap");

    glGenFramebuffers(1, &g_shadowFbo); glGenTextures(1, &g_shadowTex);
    glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowSize, kShadowSize, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_shadowTex, 0);
    GLenum none = GL_NONE; glDrawBuffers(1, &none); glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    initHud();
    g_lastTime = std::chrono::steady_clock::now();
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeResize(JNIEnv*, jclass, jint w, jint h) { g_width = (w > 0) ? w : 1; g_height = (h > 0) ? h : 1; }
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeSetClock(JNIEnv*, jclass, jint h, jint m) { g_clockH = h; g_clockM = m; }
JNIEXPORT jboolean JNICALL Java_dev_trainsim64_MainActivity_nativeConsumeHorn(JNIEnv*, jclass) { return g_hornTrig.exchange(false) ? JNI_TRUE : JNI_FALSE; }

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeTouch(JNIEnv* env, jclass, jint action, jint actionIdx, jint count, jintArray jIds, jfloatArray jXs, jfloatArray jYs) {
    if (count <= 0 || count > 10) return;
    int ids[10]; float xs[10], ys[10];
    env->GetIntArrayRegion(jIds, 0, count, ids); env->GetFloatArrayRegion(jXs, 0, count, xs); env->GetFloatArrayRegion(jYs, 0, count, ys);
    processTouch(action, actionIdx, count, ids, xs, ys);
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeRender(JNIEnv*, jclass) {
    auto now = std::chrono::steady_clock::now();
    float dt = std::min(0.05f, std::chrono::duration<float>(now - g_lastTime).count()); g_lastTime = now;
    stepPhysics(dt);

    float tz = -g_distMeters;
    Vec3 sunDir = vNorm({0.58f, 0.72f, 0.38f}), lightTarget = {0.0f, 1.0f, tz};
    Vec3 lightPos = {lightTarget.x + sunDir.x * 48.0f, lightTarget.y + sunDir.y * 48.0f, lightTarget.z + sunDir.z * 48.0f};
    Mat4 lightSpace = matMul(matOrtho(-30.0f, 30.0f, -26.0f, 26.0f, 2.0f, 120.0f), matLookAt(lightPos, lightTarget, {0, 1, 0}));

    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo); glViewport(0, 0, kShadowSize, kShadowSize); glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.0f, 4.0f);
    glUseProgram(g_shadowProg); glUniformMatrix4fv(uShLightSpace, 1, GL_FALSE, lightSpace.m);
    glBindVertexArray(g_cubeVao); drawScene(false, tz); glDisable(GL_POLYGON_OFFSET_FILL);

    glBindFramebuffer(GL_FRAMEBUFFER, 0); glViewport(0, 0, g_width, g_height); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    Vec3 camPos, target;
    if (g_camMode == 1) { camPos = {0.0f, 2.95f, tz - 8.65f}; target = {camPos.x + std::sin(g_cabYaw) * 40.0f, camPos.y + std::sin(g_cabPitch) * 40.0f, camPos.z - std::cos(g_cabYaw) * 40.0f}; }
    else if (g_camMode == 2) { target = {0.0f, 2.2f, tz}; camPos = {10.5f, 2.2f, tz - 22.0f}; }
    else { target = {0.0f, 2.3f, tz}; camPos = {target.x + g_dist * std::cos(g_pitch) * std::sin(g_yaw), target.y + g_dist * std::sin(g_pitch), target.z + g_dist * std::cos(g_pitch) * std::cos(g_yaw)}; }
    Vec3 camFwd = vNorm(vSub(target, camPos)), camRight = vNorm(vCross(camFwd, {0, 1, 0})), camUp = vCross(camRight, camFwd);
    float fovRad = 50.0f * (3.14159265f / 180.0f), aspect = static_cast<float>(g_width) / static_cast<float>(g_height);
    Mat4 viewProj = matMul(matPerspective(fovRad, aspect, 0.2f, 360.0f), matLookAt(camPos, target, {0, 1, 0}));

    glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE); glUseProgram(g_skyProg);
    glUniform3f(uSkySunDir, sunDir.x, sunDir.y, sunDir.z); glUniform3f(uSkyFwd, camFwd.x, camFwd.y, camFwd.z);
    glUniform3f(uSkyRight, camRight.x, camRight.y, camRight.z); glUniform3f(uSkyUp, camUp.x, camUp.y, camUp.z);
    glUniform1f(uSkyTanFov, std::tan(fovRad * 0.5f)); glUniform1f(uSkyAspect, aspect);
    glBindVertexArray(g_skyVao); glDrawArrays(GL_TRIANGLES, 0, 3); glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);

    glUseProgram(g_mainProg); glUniformMatrix4fv(uViewProj, 1, GL_FALSE, viewProj.m); glUniformMatrix4fv(uLightSpace, 1, GL_FALSE, lightSpace.m);
    glUniform3f(uSunDir, sunDir.x, sunDir.y, sunDir.z); glUniform3f(uCamPos, camPos.x, camPos.y, camPos.z);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_shadowTex); glUniform1i(uShadowMap, 0);
    glBindVertexArray(g_cubeVao); drawScene(true, tz); glBindVertexArray(0);

    drawHud();
}

} // extern "C"
