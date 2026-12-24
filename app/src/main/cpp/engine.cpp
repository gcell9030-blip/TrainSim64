#include <GLES3/gl3.h>
#include <android/log.h>
#include <jni.h>

#include <chrono>
#include <cmath>
#include <cstdint>

#define LOG_TAG "TrainSim64"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

namespace {

constexpr int kShadowSize = 2048;

struct Vec3 {
    float x, y, z;
};

struct Mat4 {
    float m[16];
};

Vec3 vSub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 vCross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float vDot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 vNorm(Vec3 a) {
    float l = std::sqrt(vDot(a, a));
    return (l > 1e-6f) ? Vec3{a.x / l, a.y / l, a.z / l} : Vec3{0.0f, 1.0f, 0.0f};
}

Mat4 matIdentity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 matMul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) {
                s += a.m[k * 4 + row] * b.m[c * 4 + k];
            }
            r.m[c * 4 + row] = s;
        }
    }
    return r;
}

Mat4 matBox(float tx, float ty, float tz, float sx, float sy, float sz) {
    Mat4 r{};
    r.m[0] = sx;
    r.m[5] = sy;
    r.m[10] = sz;
    r.m[12] = tx;
    r.m[13] = ty;
    r.m[14] = tz;
    r.m[15] = 1.0f;
    return r;
}

Mat4 matPerspective(float fovyRad, float aspect, float zNear, float zFar) {
    float f = 1.0f / std::tan(fovyRad * 0.5f);
    Mat4 r{};
    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = (zFar + zNear) / (zNear - zFar);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zFar * zNear) / (zNear - zFar);
    return r;
}

Mat4 matOrtho(float l, float r, float b, float t, float n, float f) {
    Mat4 m = matIdentity();
    m.m[0] = 2.0f / (r - l);
    m.m[5] = 2.0f / (t - b);
    m.m[10] = -2.0f / (f - n);
    m.m[12] = -(r + l) / (r - l);
    m.m[13] = -(t + b) / (t - b);
    m.m[14] = -(f + n) / (f - n);
    return m;
}

Mat4 matLookAt(Vec3 eye, Vec3 center, Vec3 up) {
    Vec3 f = vNorm(vSub(center, eye));
    Vec3 s = vNorm(vCross(f, up));
    Vec3 u = vCross(s, f);
    Mat4 r = matIdentity();
    r.m[0] = s.x;  r.m[4] = s.y;  r.m[8]  = s.z;
    r.m[1] = u.x;  r.m[5] = u.y;  r.m[9]  = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -vDot(s, eye);
    r.m[13] = -vDot(u, eye);
    r.m[14] =  vDot(f, eye);
    return r;
}

const float kCubeVerts[] = {
    // +Z
    -0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f, 0.5f, 0.5f,  0, 0, 1,
    -0.5f,-0.5f, 0.5f,  0, 0, 1,   0.5f, 0.5f, 0.5f,  0, 0, 1,  -0.5f, 0.5f, 0.5f,  0, 0, 1,
    // -Z
     0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f, 0.5f,-0.5f,  0, 0,-1,
     0.5f,-0.5f,-0.5f,  0, 0,-1,  -0.5f, 0.5f,-0.5f,  0, 0,-1,   0.5f, 0.5f,-0.5f,  0, 0,-1,
    // +X
     0.5f,-0.5f, 0.5f,  1, 0, 0,   0.5f,-0.5f,-0.5f,  1, 0, 0,   0.5f, 0.5f,-0.5f,  1, 0, 0,
     0.5f,-0.5f, 0.5f,  1, 0, 0,   0.5f, 0.5f,-0.5f,  1, 0, 0,   0.5f, 0.5f, 0.5f,  1, 0, 0,
    // -X
    -0.5f,-0.5f,-0.5f, -1, 0, 0,  -0.5f,-0.5f, 0.5f, -1, 0, 0,  -0.5f, 0.5f, 0.5f, -1, 0, 0,
    -0.5f,-0.5f,-0.5f, -1, 0, 0,  -0.5f, 0.5f, 0.5f, -1, 0, 0,  -0.5f, 0.5f,-0.5f, -1, 0, 0,
    // +Y
    -0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f,-0.5f,  0, 1, 0,
    -0.5f, 0.5f, 0.5f,  0, 1, 0,   0.5f, 0.5f,-0.5f,  0, 1, 0,  -0.5f, 0.5f,-0.5f,  0, 1, 0,
    // -Y
    -0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f, 0.5f,  0,-1, 0,
    -0.5f,-0.5f,-0.5f,  0,-1, 0,   0.5f,-0.5f, 0.5f,  0,-1, 0,  -0.5f,-0.5f, 0.5f,  0,-1, 0,
};

const char* kShadowVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
uniform mat4 uLightSpace;
uniform mat4 uModel;
void main() {
    gl_Position = uLightSpace * uModel * vec4(aPos, 1.0);
}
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
uniform vec3 uSunDir;
uniform vec3 uCamForward;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform float uTanHalfFov;
uniform float uAspect;
in vec2 vNdc;
out vec4 fragColor;

vec3 acesFilm(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 dir = normalize(uCamForward + vNdc.x * uAspect * uTanHalfFov * uCamRight + vNdc.y * uTanHalfFov * uCamUp);
    float h = clamp(dir.y, 0.0, 1.0);
    vec3 horizon = vec3(0.68, 0.78, 0.90);
    vec3 zenith  = vec3(0.16, 0.36, 0.76);
    vec3 sky = mix(horizon, zenith, pow(h, 0.55));
    float sunDot = max(dot(dir, normalize(uSunDir)), 0.0);
    sky += vec3(1.0, 0.88, 0.65) * pow(sunDot, 220.0) * 2.5;
    sky += vec3(0.95, 0.80, 0.55) * pow(sunDot, 12.0) * 0.22;
    sky = pow(acesFilm(sky), vec3(1.0 / 2.2));
    fragColor = vec4(sky, 1.0);
}
)";

const char* kMainVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uViewProj;
uniform mat4 uModel;
uniform mat4 uLightSpace;
out vec3 vWorldPos;
out vec3 vNormal;
out vec4 vLightSpacePos;
void main() {
    vec4 worldPos = uModel * vec4(aPos, 1.0);
    vWorldPos = worldPos.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    vLightSpacePos = uLightSpace * worldPos;
    gl_Position = uViewProj * worldPos;
}
)";

const char* kMainFS = R"(#version 300 es
precision highp float;
uniform vec3 uBaseColor;
uniform vec3 uSunDir;
uniform vec3 uCamPos;
uniform float uSmoothness;
uniform int uPattern;
uniform highp sampler2D uShadowMap;
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vLightSpacePos;
out vec4 fragColor;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float computeShadow(vec4 lightSpacePos, float ndotl) {
    vec3 proj = lightSpacePos.xyz / lightSpacePos.w;
    proj = proj * 0.5 + 0.5;
    if (proj.x <= 0.0 || proj.x >= 1.0 || proj.y <= 0.0 || proj.y >= 1.0 || proj.z >= 1.0) {
        return 0.0;
    }
    float bias = max(0.0025 * (1.0 - ndotl), 0.0008);
    vec2 texelSize = 1.0 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float closest = texture(uShadowMap, proj.xy + vec2(float(x), float(y)) * texelSize).r;
            shadow += (proj.z - bias > closest) ? 1.0 : 0.0;
        }
    }
    return shadow / 9.0;
}

vec3 acesFilm(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(uSunDir);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);

    vec3 albedo = uBaseColor;
    if (uPattern == 1) {
        vec2 tile = floor(vWorldPos.xz * 0.5);
        float checker = mod(tile.x + tile.y, 2.0);
        float n = hash21(floor(vWorldPos.xz * 2.0));
        albedo *= mix(0.90, 1.08, checker * 0.55 + n * 0.45);
    } else if (uPattern == 2) {
        float n = hash21(floor(vWorldPos.xz * 12.0));
        albedo *= mix(0.75, 1.18, n);
    }

    float ndotl = max(dot(N, L), 0.0);
    float shadow = computeShadow(vLightSpacePos, ndotl);

    float hemi = N.y * 0.5 + 0.5;
    vec3 ambient = mix(vec3(0.18, 0.17, 0.15), vec3(0.30, 0.39, 0.52), hemi) * albedo;

    vec3 sunColor = vec3(2.1, 1.98, 1.78);
    vec3 diffuse = albedo * sunColor * ndotl * (1.0 - shadow);

    float shininess = mix(8.0, 96.0, uSmoothness);
    float specStrength = mix(0.03, 0.65, uSmoothness);
    float spec = pow(max(dot(N, H), 0.0), shininess) * specStrength;
    vec3 specular = sunColor * spec * ndotl * (1.0 - shadow);

    vec3 color = ambient + diffuse + specular;

    float dist = length(uCamPos - vWorldPos);
    float fogFactor = 1.0 - exp(-dist * 0.0085);
    vec3 fogColor = vec3(0.68, 0.78, 0.90);
    color = mix(color, fogColor, clamp(fogFactor, 0.0, 1.0));

    color = pow(acesFilm(color), vec3(1.0 / 2.2));
    fragColor = vec4(color, 1.0);
}
)";

GLuint g_cubeVao = 0, g_cubeVbo = 0, g_skyVao = 0;
GLuint g_shadowFbo = 0, g_shadowTex = 0;
GLuint g_shadowProg = 0, g_skyProg = 0, g_mainProg = 0;

GLint uShLightSpace = -1, uShModel = -1;
GLint uSkySunDir = -1, uSkyFwd = -1, uSkyRight = -1, uSkyUp = -1, uSkyTanFov = -1, uSkyAspect = -1;
GLint uViewProj = -1, uModel = -1, uLightSpace = -1;
GLint uBaseColor = -1, uSunDir = -1, uCamPos = -1, uSmoothness = -1, uPattern = -1, uShadowMap = -1;

int g_width = 1, g_height = 1;
float g_yaw = 0.65f;
float g_pitch = 0.30f;
float g_dist = 18.0f;
float g_trainZ = 0.0f;
float g_speed = 9.0f;
std::chrono::steady_clock::time_point g_lastTime;

GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        LOGE("Shader compile failed: %s", log);
    }
    return s;
}

GLuint linkProgram(const char* vsSrc, const char* fsSrc) {
    GLuint vs = compileShader(GL_VERTEX_SHADER, vsSrc);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fsSrc);
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        LOGE("Program link failed: %s", log);
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return p;
}

void drawBox(bool mainPass, float tx, float ty, float tz, float sx, float sy, float sz,
             float r, float g, float b, float smooth = 0.25f, int pattern = 0) {
    Mat4 model = matBox(tx, ty, tz, sx, sy, sz);
    if (mainPass) {
        glUniformMatrix4fv(uModel, 1, GL_FALSE, model.m);
        glUniform3f(uBaseColor, r, g, b);
        glUniform1f(uSmoothness, smooth);
        glUniform1i(uPattern, pattern);
    } else {
        glUniformMatrix4fv(uShModel, 1, GL_FALSE, model.m);
    }
    glDrawArrays(GL_TRIANGLES, 0, 36);
}

void drawScene(bool mainPass, float tz) {
    float trackCenter = std::floor(tz / 16.0f) * 16.0f;

    // Ground (skip in shadow pass)
    if (mainPass) {
        drawBox(true, 0.0f, -0.05f, trackCenter, 320.0f, 0.1f, 320.0f, 0.26f, 0.34f, 0.22f, 0.05f, 1);
        drawBox(true, 0.0f, 0.08f, trackCenter, 4.8f, 0.18f, 160.0f, 0.36f, 0.33f, 0.30f, 0.05f, 2);
    }

    // Sleepers (bantalan rel)
    float sCenter = std::floor(tz / 1.5f) * 1.5f;
    for (int i = -24; i <= 24; ++i) {
        drawBox(mainPass, 0.0f, 0.19f, sCenter + i * 1.5f, 2.4f, 0.10f, 0.26f, 0.48f, 0.47f, 0.45f, 0.10f);
    }

    // 1067mm rails
    drawBox(mainPass, -0.5335f, 0.31f, trackCenter, 0.09f, 0.14f, 160.0f, 0.55f, 0.56f, 0.58f, 0.75f);
    drawBox(mainPass,  0.5335f, 0.31f, trackCenter, 0.09f, 0.14f, 160.0f, 0.55f, 0.56f, 0.58f, 0.75f);

    // Overhead catenary portals (tiang LAA)
    for (int p = -3; p <= 3; ++p) {
        float pz = trackCenter + p * 16.0f;
        drawBox(mainPass, -2.8f, 3.2f, pz, 0.24f, 6.4f, 0.24f, 0.42f, 0.44f, 0.46f, 0.35f);
        drawBox(mainPass,  2.8f, 3.2f, pz, 0.24f, 6.4f, 0.24f, 0.42f, 0.44f, 0.46f, 0.35f);
        drawBox(mainPass,  0.0f, 6.0f, pz, 6.0f, 0.22f, 0.22f, 0.42f, 0.44f, 0.46f, 0.35f);
    }
    if (mainPass) {
        drawBox(true, 0.0f, 5.4f, trackCenter, 0.04f, 0.04f, 160.0f, 0.15f, 0.15f, 0.16f, 0.6f);
    }

    // Dummy KRL car centered at tz (wheels sit on rail top y = 0.38)
    const float axles[4] = {-6.0f, -4.0f, 4.0f, 6.0f};
    for (float a : axles) {
        drawBox(mainPass, 0.0f, 0.78f, tz + a, 1.35f, 0.80f, 0.80f, 0.22f, 0.23f, 0.25f, 0.55f);
    }
    drawBox(mainPass, 0.0f, 0.90f, tz - 5.0f, 2.1f, 0.42f, 3.2f, 0.14f, 0.15f, 0.17f, 0.30f);
    drawBox(mainPass, 0.0f, 0.90f, tz + 5.0f, 2.1f, 0.42f, 3.2f, 0.14f, 0.15f, 0.17f, 0.30f);
    drawBox(mainPass, 0.0f, 1.30f, tz, 2.65f, 0.45f, 16.4f, 0.18f, 0.19f, 0.22f, 0.25f);
    drawBox(mainPass, 0.0f, 2.75f, tz, 2.85f, 2.55f, 17.0f, 0.84f, 0.86f, 0.88f, 0.55f);
    drawBox(mainPass, 0.0f, 2.25f, tz, 2.89f, 0.38f, 17.04f, 0.86f, 0.25f, 0.12f, 0.45f);
    drawBox(mainPass, 0.0f, 3.10f, tz, 2.88f, 0.88f, 15.2f, 0.09f, 0.13f, 0.18f, 0.88f);
    drawBox(mainPass, 0.0f, 3.18f, tz + 8.51f, 2.35f, 0.96f, 0.06f, 0.08f, 0.12f, 0.17f, 0.92f);
    drawBox(mainPass, 0.0f, 3.18f, tz - 8.51f, 2.35f, 0.96f, 0.06f, 0.08f, 0.12f, 0.17f, 0.92f);
    drawBox(mainPass, 0.0f, 4.10f, tz, 2.68f, 0.24f, 16.8f, 0.36f, 0.38f, 0.40f, 0.35f);
    drawBox(mainPass, 0.0f, 4.38f, tz - 3.8f, 1.75f, 0.34f, 2.7f, 0.62f, 0.64f, 0.66f, 0.40f);
    drawBox(mainPass, 0.0f, 4.38f, tz + 3.8f, 1.75f, 0.34f, 2.7f, 0.62f, 0.64f, 0.66f, 0.40f);

    // Simple pantograph reaching contact wire at y = 5.4
    drawBox(mainPass, 0.0f, 4.82f, tz, 0.08f, 1.15f, 0.08f, 0.30f, 0.31f, 0.33f, 0.50f);
    drawBox(mainPass, 0.0f, 5.38f, tz, 1.35f, 0.08f, 0.20f, 0.25f, 0.26f, 0.28f, 0.60f);
}

} // namespace

extern "C" {

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeInit(JNIEnv*, jclass) {
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    glGenVertexArrays(1, &g_cubeVao);
    glGenBuffers(1, &g_cubeVbo);
    glBindVertexArray(g_cubeVao);
    glBindBuffer(GL_ARRAY_BUFFER, g_cubeVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kCubeVerts), kCubeVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0);

    glGenVertexArrays(1, &g_skyVao);

    g_shadowProg = linkProgram(kShadowVS, kShadowFS);
    uShLightSpace = glGetUniformLocation(g_shadowProg, "uLightSpace");
    uShModel      = glGetUniformLocation(g_shadowProg, "uModel");

    g_skyProg = linkProgram(kSkyVS, kSkyFS);
    uSkySunDir = glGetUniformLocation(g_skyProg, "uSunDir");
    uSkyFwd    = glGetUniformLocation(g_skyProg, "uCamForward");
    uSkyRight  = glGetUniformLocation(g_skyProg, "uCamRight");
    uSkyUp     = glGetUniformLocation(g_skyProg, "uCamUp");
    uSkyTanFov = glGetUniformLocation(g_skyProg, "uTanHalfFov");
    uSkyAspect = glGetUniformLocation(g_skyProg, "uAspect");

    g_mainProg = linkProgram(kMainVS, kMainFS);
    uViewProj   = glGetUniformLocation(g_mainProg, "uViewProj");
    uModel      = glGetUniformLocation(g_mainProg, "uModel");
    uLightSpace = glGetUniformLocation(g_mainProg, "uLightSpace");
    uBaseColor  = glGetUniformLocation(g_mainProg, "uBaseColor");
    uSunDir     = glGetUniformLocation(g_mainProg, "uSunDir");
    uCamPos     = glGetUniformLocation(g_mainProg, "uCamPos");
    uSmoothness = glGetUniformLocation(g_mainProg, "uSmoothness");
    uPattern    = glGetUniformLocation(g_mainProg, "uPattern");
    uShadowMap  = glGetUniformLocation(g_mainProg, "uShadowMap");

    // 2048x2048 Shadow Map FBO
    glGenFramebuffers(1, &g_shadowFbo);
    glGenTextures(1, &g_shadowTex);
    glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowSize, kShadowSize, 0,
                 GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);

    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_shadowTex, 0);
    GLenum none = GL_NONE;
    glDrawBuffers(1, &none);
    glReadBuffer(GL_NONE);
    GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        LOGE("Shadow FBO incomplete: 0x%x", status);
    } else {
        LOGI("TrainSim64 GLES3 initialized (shadow %dx%d)", kShadowSize, kShadowSize);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    g_lastTime = std::chrono::steady_clock::now();
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeResize(JNIEnv*, jclass, jint w, jint h) {
    g_width = (w > 0) ? w : 1;
    g_height = (h > 0) ? h : 1;
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeDrag(JNIEnv*, jclass, jfloat dx, jfloat dy) {
    g_yaw -= dx * 0.006f;
    g_pitch += dy * 0.005f;
    if (g_pitch < 0.06f) g_pitch = 0.06f;
    if (g_pitch > 1.35f) g_pitch = 1.35f;
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeZoom(JNIEnv*, jclass, jfloat delta) {
    g_dist += delta * 0.04f;
    if (g_dist < 6.0f) g_dist = 6.0f;
    if (g_dist > 50.0f) g_dist = 50.0f;
}

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeRender(JNIEnv*, jclass) {
    auto now = std::chrono::steady_clock::now();
    float dt = std::chrono::duration<float>(now - g_lastTime).count();
    g_lastTime = now;
    if (dt > 0.05f) dt = 0.05f;

    g_trainZ -= g_speed * dt;
    if (g_trainZ < -64.0f || g_trainZ > 64.0f) {
        g_speed = -g_speed;
    }

    Vec3 sunDir = vNorm({0.55f, 0.72f, 0.42f});
    Vec3 lightTarget = {0.0f, 1.0f, g_trainZ};
    Vec3 lightPos = {lightTarget.x + sunDir.x * 45.0f,
                     lightTarget.y + sunDir.y * 45.0f,
                     lightTarget.z + sunDir.z * 45.0f};
    Mat4 lightView = matLookAt(lightPos, lightTarget, {0.0f, 1.0f, 0.0f});
    Mat4 lightProj = matOrtho(-28.0f, 28.0f, -24.0f, 24.0f, 2.0f, 110.0f);
    Mat4 lightSpace = matMul(lightProj, lightView);

    // 1. Shadow Pass
    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glViewport(0, 0, kShadowSize, kShadowSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.0f, 4.0f);
    glUseProgram(g_shadowProg);
    glUniformMatrix4fv(uShLightSpace, 1, GL_FALSE, lightSpace.m);
    glBindVertexArray(g_cubeVao);
    drawScene(false, g_trainZ);
    glDisable(GL_POLYGON_OFFSET_FILL);

    // 2. Main Pass
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, g_width, g_height);
    glClearColor(0.5f, 0.65f, 0.85f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    Vec3 target = {0.0f, 2.3f, g_trainZ};
    Vec3 camPos = {
        target.x + g_dist * std::cos(g_pitch) * std::sin(g_yaw),
        target.y + g_dist * std::sin(g_pitch),
        target.z + g_dist * std::cos(g_pitch) * std::cos(g_yaw)
    };
    Vec3 camFwd = vNorm(vSub(target, camPos));
    Vec3 camRight = vNorm(vCross(camFwd, {0.0f, 1.0f, 0.0f}));
    Vec3 camUp = vCross(camRight, camFwd);

    float fovRad = 50.0f * (3.14159265f / 180.0f);
    float aspect = static_cast<float>(g_width) / static_cast<float>(g_height);
    Mat4 proj = matPerspective(fovRad, aspect, 0.2f, 250.0f);
    Mat4 view = matLookAt(camPos, target, {0.0f, 1.0f, 0.0f});
    Mat4 viewProj = matMul(proj, view);

    // Sky Dome
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glUseProgram(g_skyProg);
    glUniform3f(uSkySunDir, sunDir.x, sunDir.y, sunDir.z);
    glUniform3f(uSkyFwd, camFwd.x, camFwd.y, camFwd.z);
    glUniform3f(uSkyRight, camRight.x, camRight.y, camRight.z);
    glUniform3f(uSkyUp, camUp.x, camUp.y, camUp.z);
    glUniform1f(uSkyTanFov, std::tan(fovRad * 0.5f));
    glUniform1f(uSkyAspect, aspect);
    glBindVertexArray(g_skyVao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);

    // Lit & Shadowed Geometry
    glUseProgram(g_mainProg);
    glUniformMatrix4fv(uViewProj, 1, GL_FALSE, viewProj.m);
    glUniformMatrix4fv(uLightSpace, 1, GL_FALSE, lightSpace.m);
    glUniform3f(uSunDir, sunDir.x, sunDir.y, sunDir.z);
    glUniform3f(uCamPos, camPos.x, camPos.y, camPos.z);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glUniform1i(uShadowMap, 0);

    glBindVertexArray(g_cubeVao);
    drawScene(true, g_trainZ);
    glBindVertexArray(0);
}

} // extern "C"
