#include "sim.h"
#include "sv_io.h"
#include "sv_track.h"
#include <unordered_map>
#include "trainz_mod.h"
#include <vector>

namespace {

struct Mesh { GLuint vao = 0, vbo = 0; GLsizei count = 0; };
Mesh g_cube, g_cyl, g_cone, g_sphere, g_ring;
GLuint g_skyVao = 0, g_postVao = 0;
GLuint g_shadowFbo = 0, g_shadowTex = 0;
int g_curShadowSize = 0;
GLuint g_sceneFbo = 0, g_sceneTex = 0, g_sceneDepthRb = 0;
GLuint g_msaaFbo = 0, g_msaaColorRb = 0, g_msaaDepthRb = 0;
int g_curRw = 0, g_curRh = 0, g_curAa = -1;
bool g_msaaActive = false;

GLuint g_shadowProg = 0, g_skyProg = 0, g_mainProg = 0, g_postProg = 0;
GLint g_uGrS=-1,g_uGrV=-1,g_uGrC=-1;
float g_grX=0.5f,g_grY=0.7f,g_grV=0,g_grR=1,g_grG=0.88f,g_grB=0.68f;
GLint uShLS = -1, uShModel = -1;
GLint uSkySun = -1, uSkyFwd = -1, uSkyRight = -1, uSkyUp = -1, uSkyTan = -1, uSkyAsp = -1, uSkyHor = -1, uSkyZen = -1;
GLint uVP = -1, uModel = -1, uLS = -1, uCol = -1, uSun = -1, uCam = -1;
GLint uSmooth = -1, uPat = -1, uEm = -1, uFogD = -1, uShMode = -1, uStudio = -1, uShMap = -1, uSunCol = -1, uFogCol = -1;
GLint uPostTex = -1, uPostInv = -1, uPostFxaa = -1;

const char* kShVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
uniform mat4 uLightSpace, uModel;
void main() { gl_Position = uLightSpace * uModel * vec4(aPos, 1.0); }
)";
const char* kShFS = R"(#version 300 es
precision highp float; void main() {}
)";

const char* kSkyVS = R"(#version 300 es
out vec2 vNdc;
void main() {
    float x = (gl_VertexID == 1) ? 3.0 : -1.0;
    float y = (gl_VertexID == 2) ? 3.0 : -1.0;
    vNdc = vec2(x, y); gl_Position = vec4(vNdc, 0.9999, 1.0);
}
)";
const char* kSkyFS = R"(#version 300 es
precision highp float;
uniform vec3 uSunDir, uCamForward, uCamRight, uCamUp, uSkyHor, uSkyZen;
uniform float uTanHalfFov, uAspect, uTime;
in vec2 vNdc; out vec4 fragColor;
vec3 toLin(vec3 c) { return pow(max(c, vec3(0.0001)), vec3(2.2)); }
vec3 aces(vec3 x) { return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14), 0.0, 1.0); }
float h21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}
float vnoise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = h21(i), b = h21(i + vec2(1.0, 0.0));
    float c = h21(i + vec2(0.0, 1.0)), d = h21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}
float cloudFbm(vec2 p) {
    float v = 0.0, amp = 0.52;
    mat2 rot = mat2(0.80, 0.60, -0.60, 0.80);
    for (int i = 0; i < 4; ++i) {
        v += amp * vnoise(p);
        p = rot * p * 2.06 + vec2(1.7, 3.1);
        amp *= 0.50;
    }
    return v;
}
void main() {
    vec3 dir = normalize(uCamForward + vNdc.x * uAspect * uTanHalfFov * uCamRight + vNdc.y * uTanHalfFov * uCamUp);
    vec3 sunD = normalize(uSunDir);
    float h = clamp(dir.y, 0.0, 1.0);
    vec3 horL = toLin(uSkyHor), zenL = toLin(uSkyZen);
    vec3 sky = mix(horL, zenL, pow(max(h, 0.0001), 0.46));
    sky += horL * exp(-max(h, 0.0) * 9.0) * 0.16;
    float sd = max(dot(dir, sunD), 0.0001);
    sky += vec3(1.9,1.65,1.25)*pow(sd,480.0)*2.2
         + vec3(1.1,0.88,0.60)*pow(sd,40.0)*0.24
         + vec3(0.9,0.74,0.52)*pow(sd,7.0)*0.09;
    // Awan layered bergerak + pencahayaan matahari
    if (dir.y > 0.015) {
        vec2 wind = vec2(uTime * 0.028, uTime * 0.011);
        vec2 uv = dir.xz / (dir.y + 0.16) * 0.72 + wind;
        float n = cloudFbm(uv);
        float d = smoothstep(0.47, 0.79, n);
        // Sample tipis ke arah matahari buat bayangan & silver lining
        vec2 sOff = sunD.xz * 0.22;
        float nSun = cloudFbm(uv + sOff);
        float lit = clamp((n - nSun) * 2.8 + 0.58, 0.0, 1.0);
        float silver = pow(sd, 9.0) * (1.0 - d * 0.65) * 0.42;
        vec3 cShadow = mix(zenL * 0.58, horL * 0.72, 0.55);
        vec3 cLit = vec3(1.06, 1.01, 0.94);
        vec3 cCol = mix(cShadow, cLit, lit) + vec3(1.0, 0.90, 0.72) * silver;
        // Lapisan cirrus tinggi tipis
        float cir = smoothstep(0.58, 0.88, cloudFbm(uv * 1.9 - wind * 0.45 + 7.3)) * 0.28;
        float fade = smoothstep(0.015, 0.24, dir.y);
        sky = mix(sky, mix(cLit, horL, 0.25), cir * fade);
        sky = mix(sky, cCol, d * fade * 0.90);
    }
    fragColor = vec4(pow(max(aces(sky), vec3(0.0001)), vec3(1.0 / 2.2)), 1.0);
}
)";

const char* kMainVS = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uViewProj, uModel, uLightSpace;
out vec3 vWorldPos, vNormal; out vec4 vLightSpacePos;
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
uniform vec3 uBaseColor, uSunDir, uCamPos, uSunCol, uFogCol;
uniform float uSmoothness, uEmissive, uFogDensity;
uniform int uPattern, uShadowMode, uStudioMode;
uniform int uHLOn; uniform vec3 uHLPos, uHLDir;
uniform highp sampler2D uShadowMap;
in vec3 vWorldPos, vNormal; in vec4 vLightSpacePos; out vec4 fragColor;

vec3 toLin(vec3 c) { return pow(max(c, vec3(0.0001)), vec3(2.2)); }
vec3 aces(vec3 x) { return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14), 0.0, 1.0); }
float hash21(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }

float shadowCalc(vec4 ls, float ndotl) {
    if (uShadowMode == 0) return 0.0;
    vec3 p = ls.xyz / ls.w * 0.5 + 0.5;
    if (p.x <= 0.0 || p.x >= 1.0 || p.y <= 0.0 || p.y >= 1.0 || p.z >= 1.0) return 0.0;
    float bias = max(0.0022 * (1.0 - ndotl), 0.0007);
    if (uShadowMode == 1) {
        return (p.z - bias > texture(uShadowMap, p.xy).r) ? 1.0 : 0.0;
    }
    vec2 ts = 1.0 / vec2(textureSize(uShadowMap, 0));
    float s = 0.0;
    float rad = (uShadowMode >= 3) ? 1.25 : 1.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            s += (p.z - bias > texture(uShadowMap, p.xy + vec2(float(x), float(y)) * ts * rad).r) ? 1.0 : 0.0;
    return s / 9.0;
}

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(uSunDir);
    if (uPattern == 3) {
        float sh = shadowCalc(vLightSpacePos, 1.0);
        float fade = 1.0 - smoothstep(7.0, 20.0, length(vWorldPos.xz));
        float soft = 1.0 - 0.19 * sh * fade;
        fragColor = vec4(vec3(soft), 1.0);
        return;
    }
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);
    vec3 albedo = toLin(uBaseColor);
    if (uPattern == 1 || uPattern == 4) {
        float n1 = hash21(floor(vWorldPos.xz * 0.35));
        float n2 = hash21(floor(vWorldPos.xz * 2.2));
        float smoothMix = sin(vWorldPos.x * 0.15) * cos(vWorldPos.z * 0.12) * 0.08;
        albedo *= mix(0.82, 1.16, n1 * 0.45 + n2 * 0.35 + 0.20) + smoothMix;
        if (uPattern == 4) {
            vec2 p10 = vWorldPos.xz / 10.0;
            vec2 g10 = abs(fract(p10 - 0.5) - 0.5) / max(fwidth(p10), vec2(0.0001));
            float l10 = 1.0 - min(min(g10.x, g10.y), 1.0);
            vec2 p50 = vWorldPos.xz / 50.0;
            vec2 g50 = abs(fract(p50 - 0.5) - 0.5) / max(fwidth(p50), vec2(0.0001));
            float l50 = 1.0 - min(min(g50.x, g50.y), 1.0);
            vec2 axW = abs(vWorldPos.xz) / max(fwidth(vWorldPos.xz) * 1.6, vec2(0.0001));
            float fade = 1.0 - smoothstep(95.0, 340.0, length(vWorldPos.xz - uCamPos.xz));
            albedo = mix(albedo, vec3(0.16, 0.24, 0.16), l10 * 0.40 * fade);
            albedo = mix(albedo, vec3(0.50, 0.62, 0.45), l50 * 0.60 * fade);
            albedo = mix(albedo, vec3(0.88, 0.22, 0.20), (1.0 - clamp(axW.y, 0.0, 1.0)) * 0.72 * fade);
            albedo = mix(albedo, vec3(0.22, 0.50, 0.92), (1.0 - clamp(axW.x, 0.0, 1.0)) * 0.72 * fade);
        }
    } else if (uPattern == 2) {
        albedo *= mix(0.72, 1.20, hash21(floor(vWorldPos.xz * 14.0)));
    }
    float ndotl = max(dot(N, L), 0.0);
    float sh = shadowCalc(vLightSpacePos, ndotl);
    float hemi = N.y * 0.5 + 0.5;
    vec3 amb = (uStudioMode == 1)
        ? mix(vec3(0.28), vec3(0.55), hemi) * albedo
        : mix(vec3(0.09, 0.10, 0.08), vec3(0.18, 0.25, 0.36), hemi) * albedo;
    vec3 sunCol = (uStudioMode == 1) ? vec3(1.25, 1.24, 1.22) : uSunCol;
    vec3 diff = albedo * sunCol * ndotl * (1.0 - sh * (uStudioMode == 1 ? 0.55 : 1.0));
    float spec = pow(max(dot(N, H), 0.0001), mix(10.0, 96.0, uSmoothness)) * mix(0.03, 0.55, uSmoothness);
    vec3 col = amb + diff + sunCol * spec * ndotl * (1.0 - sh) + albedo * uEmissive;
    if (uHLOn == 1 && uStudioMode == 0) {
        vec3 toF = vWorldPos - uHLPos; float hd = length(toF);
        if (hd > 0.5 && hd < 130.0) {
            vec3 hDir = toF / hd;
            float cone = smoothstep(0.84, 0.985, dot(hDir, normalize(uHLDir)));
            float att = clamp(1.0 - hd / 130.0, 0.0, 1.0); att = att * att * (2.2 / (1.0 + 0.012 * hd));
            float nlH = max(dot(N, -hDir), 0.22);
            col += albedo * vec3(1.0, 0.90, 0.66) * (cone * att * nlH * 3.2);
            col += vec3(1.0, 0.92, 0.72) * (cone * att * pow(max(dot(N, normalize(-hDir + V)), 0.0), 32.0) * uSmoothness * 1.5);
        }
    }
    if (uStudioMode == 0) {
                vec3 _vd=normalize(uCamPos-vWorldPos),_sd=normalize(uSunDir);
        vec3 _nn=normalize(vNormal),_sc=toLin(uSunCol),_hc=toLin(uFogCol);
        float _fr=pow(max(1.0-max(dot(_nn,_vd),0.0),0.0001),4.0);
        float _nh=max(dot(_nn,normalize(_sd+_vd)),0.0001);
        float _g1=pow(_nh,110.0)*0.65+pow(_nh,18.0)*0.08;
        float _sh=smoothstep(0.03,0.35,dot(col,vec3(0.3,0.59,0.11)))*0.32+0.08;
        vec3 _sr=mix(_hc,_hc*vec3(0.62,0.8,1.25),max(_nn.y,0.0));
        float _sm=clamp(uSmoothness,0.0,1.0);col+=(_sr*_fr*_sh*0.65+_sc*_g1*(_sh+0.12))*mix(0.08,1.0,_sm);
        float _ms=pow(max(dot(-_vd,_sd),0.0001),5.0);
        vec3 _fc=mix(_hc,_sc,_ms*0.26);
        float fog = clamp(1.0 - exp(-length(uCamPos - vWorldPos) * uFogDensity), 0.0, 1.0);
        col=mix(col,_fc,fog);
    }
    fragColor = vec4(pow(max(aces(col), vec3(0.0001)), vec3(1.0 / 2.2)), 1.0);
}
)";

const char* kPostVS = R"(#version 300 es
out vec2 vUv;
void main() {
    float x = (gl_VertexID == 1) ? 3.0 : -1.0;
    float y = (gl_VertexID == 2) ? 3.0 : -1.0;
    vUv = vec2(x, y) * 0.5 + 0.5; gl_Position = vec4(x, y, 0.0, 1.0);
}
)";
const char* kPostFS = R"(#version 300 es
precision highp float;
in vec2 vUv; out vec4 fragColor;
uniform sampler2D uSceneTex;
uniform vec2 uGrSun; uniform float uGrVis; uniform vec3 uGrCol;
void main() {
  vec3 b = clamp(texture(uSceneTex, vUv).rgb, 0.0, 1.0);
  vec2 tx = 1.0 / max(vec2(textureSize(uSceneTex, 0)), vec2(1.0));
  vec3 bLin = b * b;
  vec2 g = vec2(0.0671, 0.0058);
  float ign = fract(52.98 * fract(dot(gl_FragCoord.xy, g)));
  vec2 dv = uGrSun - vUv; float dl = length(dv);
  vec2 dir = (dl > 0.001) ? (dv / dl) : vec2(0.0);
  vec2 dr = dir * min(dl, 0.72) * (0.75 / 12.0);
  vec2 q = vUv + dr * ign; vec3 ry = vec3(0.0); float wt = 1.0;
  if (uGrVis > 0.02) {
    for (int i = 0; i < 12; ++i) {
      vec3 sc = clamp(texture(uSceneTex, clamp(q,0.002,0.998)).rgb,0.0,1.0);
      float lm = dot(sc, vec3(0.299, 0.587, 0.114));
      ry += (sc * sc) * smoothstep(0.84, 0.99, lm) * wt;
      q += dr; wt *= 0.86;
    }
    ry *= (uGrVis * clamp(1.0 - dl * 0.95, 0.0, 1.0) * 0.065);
  }
  vec2 o = tx * 3.0;
  vec3 bs = (texture(uSceneTex, clamp(vUv + o, 0.002, 0.998)).rgb
    + texture(uSceneTex, clamp(vUv - o, 0.002, 0.998)).rgb
    + texture(uSceneTex, clamp(vUv + vec2(o.x,-o.y),0.002,0.998)).rgb
    + texture(uSceneTex, clamp(vUv + vec2(-o.x,o.y),0.002,0.998)).rgb)*0.25;
  bs = clamp(bs, 0.0, 1.0);
  float blm = smoothstep(0.82, 0.99, dot(bs, vec3(0.299,0.587,0.114)));
  vec3 bl = (bs * bs) * blm * 0.18;
  vec3 scN = clamp(uGrCol, 0.0, 1.2);
  float hB = clamp(1.0 - dl * 1.15, 0.0001, 1.0);
  float hl = pow(hB, 6.0) * uGrVis * 0.09;
  vec3 c = max(bLin + ry * scN + bl + scN * hl, vec3(0.0));
  c = c / (vec3(1.0) + max(c - vec3(0.75), vec3(0.0)) * 0.85);
  vec2 e = vUv - 0.5;
  c = clamp(c * (1.0 - dot(e, e) * 0.20), 0.0, 1.0);
  fragColor = vec4(sqrt(c), 1.0);
}
)";

void pushV(std::vector<float>& v, float x, float y, float z, float nx, float ny, float nz) {
    v.insert(v.end(), {x, y, z, nx, ny, nz});
}
Mesh uploadMesh(const std::vector<float>& v) {
    Mesh m; m.count = static_cast<GLsizei>(v.size() / 6);
    glGenVertexArrays(1, &m.vao); glGenBuffers(1, &m.vbo);
    glBindVertexArray(m.vao); glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
    glBufferData(GL_ARRAY_BUFFER, v.size() * sizeof(float), v.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0); return m;
}
void buildMeshes() {
    static const float kCube[] = {
        -0.5f,-0.5f, 0.5f, 0,0,1,  0.5f,-0.5f, 0.5f, 0,0,1,  0.5f, 0.5f, 0.5f, 0,0,1,
        -0.5f,-0.5f, 0.5f, 0,0,1,  0.5f, 0.5f, 0.5f, 0,0,1, -0.5f, 0.5f, 0.5f, 0,0,1,
         0.5f,-0.5f,-0.5f, 0,0,-1,-0.5f,-0.5f,-0.5f, 0,0,-1,-0.5f, 0.5f,-0.5f, 0,0,-1,
         0.5f,-0.5f,-0.5f, 0,0,-1,-0.5f, 0.5f,-0.5f, 0,0,-1, 0.5f, 0.5f,-0.5f, 0,0,-1,
         0.5f,-0.5f, 0.5f, 1,0,0,  0.5f,-0.5f,-0.5f, 1,0,0,  0.5f, 0.5f,-0.5f, 1,0,0,
         0.5f,-0.5f, 0.5f, 1,0,0,  0.5f, 0.5f,-0.5f, 1,0,0,  0.5f, 0.5f, 0.5f, 1,0,0,
        -0.5f,-0.5f,-0.5f,-1,0,0, -0.5f,-0.5f, 0.5f,-1,0,0, -0.5f, 0.5f, 0.5f,-1,0,0,
        -0.5f,-0.5f,-0.5f,-1,0,0, -0.5f, 0.5f, 0.5f,-1,0,0, -0.5f, 0.5f,-0.5f,-1,0,0,
        -0.5f, 0.5f, 0.5f, 0,1,0,  0.5f, 0.5f, 0.5f, 0,1,0,  0.5f, 0.5f,-0.5f, 0,1,0,
        -0.5f, 0.5f, 0.5f, 0,1,0,  0.5f, 0.5f,-0.5f, 0,1,0, -0.5f, 0.5f,-0.5f, 0,1,0,
        -0.5f,-0.5f,-0.5f, 0,-1,0, 0.5f,-0.5f,-0.5f, 0,-1,0, 0.5f,-0.5f, 0.5f, 0,-1,0,
        -0.5f,-0.5f,-0.5f, 0,-1,0, 0.5f,-0.5f, 0.5f, 0,-1,0,-0.5f,-0.5f, 0.5f, 0,-1,0,
    };
    g_cube = uploadMesh(std::vector<float>(kCube, kCube + sizeof(kCube)/sizeof(float)));

    std::vector<float> cy; const int S = 20;
    for (int i = 0; i < S; ++i) {
        float t0 = i * 6.2831853f / S, t1 = (i + 1) * 6.2831853f / S;
        float c0 = std::cos(t0), s0 = std::sin(t0), c1 = std::cos(t1), s1 = std::sin(t1);
        pushV(cy, 0.5f*c0,-0.5f,0.5f*s0, c0,0,s0); pushV(cy, 0.5f*c0, 0.5f,0.5f*s0, c0,0,s0); pushV(cy, 0.5f*c1, 0.5f,0.5f*s1, c1,0,s1);
        pushV(cy, 0.5f*c0,-0.5f,0.5f*s0, c0,0,s0); pushV(cy, 0.5f*c1, 0.5f,0.5f*s1, c1,0,s1); pushV(cy, 0.5f*c1,-0.5f,0.5f*s1, c1,0,s1);
        pushV(cy, 0,0.5f,0, 0,1,0); pushV(cy, 0.5f*c1,0.5f,0.5f*s1, 0,1,0); pushV(cy, 0.5f*c0,0.5f,0.5f*s0, 0,1,0);
        pushV(cy, 0,-0.5f,0, 0,-1,0); pushV(cy, 0.5f*c0,-0.5f,0.5f*s0, 0,-1,0); pushV(cy, 0.5f*c1,-0.5f,0.5f*s1, 0,-1,0);
    }
    g_cyl = uploadMesh(cy);

    std::vector<float> cn; const int C = 16;
    for (int i = 0; i < C; ++i) {
        float t0 = i * 6.2831853f / C, t1 = (i + 1) * 6.2831853f / C;
        float c0 = std::cos(t0), s0 = std::sin(t0), c1 = std::cos(t1), s1 = std::sin(t1), cm = std::cos((t0+t1)*0.5f), sm = std::sin((t0+t1)*0.5f);
        pushV(cn, 0.5f*c0,-0.5f,0.5f*s0, 0.894f*c0,0.447f,0.894f*s0);
        pushV(cn, 0,0.5f,0, 0.894f*cm,0.447f,0.894f*sm);
        pushV(cn, 0.5f*c1,-0.5f,0.5f*s1, 0.894f*c1,0.447f,0.894f*s1);
        pushV(cn, 0,-0.5f,0, 0,-1,0); pushV(cn, 0.5f*c0,-0.5f,0.5f*s0, 0,-1,0); pushV(cn, 0.5f*c1,-0.5f,0.5f*s1, 0,-1,0);
    }
    g_cone = uploadMesh(cn);

    std::vector<float> sp; const int ST = 10, SL = 16;
    for (int i = 0; i < ST; ++i) {
        float p0 = -1.5707963f + i * 3.1415926f / ST, p1 = -1.5707963f + (i + 1) * 3.1415926f / ST;
        for (int j = 0; j < SL; ++j) {
            float t0 = j * 6.2831853f / SL, t1 = (j + 1) * 6.2831853f / SL;
            auto pt = [&](float p, float t) {
                float nx = std::cos(p)*std::cos(t), ny = std::sin(p), nz = std::cos(p)*std::sin(t);
                pushV(sp, 0.5f*nx, 0.5f*ny, 0.5f*nz, nx, ny, nz);
            };
            pt(p0,t0); pt(p1,t0); pt(p1,t1); pt(p0,t0); pt(p1,t1); pt(p0,t1);
        }
    }
    g_sphere = uploadMesh(sp);
    std::vector<float> rg; const int RS = 24;
    const float rIn = 0.78f, rOut = 1.0f;
    for (int i = 0; i < RS; ++i) {
        float t0 = i * 6.2831853f / RS, t1 = (i + 1) * 6.2831853f / RS;
        float c0 = std::cos(t0), s0 = std::sin(t0), c1 = std::cos(t1), s1 = std::sin(t1);
        pushV(rg, rIn*c0, 0, rIn*s0, 0,1,0); pushV(rg, rOut*c1, 0, rOut*s1, 0,1,0); pushV(rg, rOut*c0, 0, rOut*s0, 0,1,0);
        pushV(rg, rIn*c0, 0, rIn*s0, 0,1,0); pushV(rg, rIn*c1, 0, rIn*s1, 0,1,0); pushV(rg, rOut*c1, 0, rOut*s1, 0,1,0);
    }
    g_ring = uploadMesh(rg);
}

void drawMesh(bool mainPass, const Mesh& mesh, const Mat4& model,
              float r, float g, float b, float smooth = 0.25f, int pat = 0, float em = 0.0f) {
    if (mainPass) {
        glUniformMatrix4fv(uModel, 1, GL_FALSE, model.m);
        glUniform3f(uCol, r, g, b); glUniform1f(uSmooth, smooth);
        glUniform1i(uPat, pat); glUniform1f(uEm, em);
    } else {
        glUniformMatrix4fv(uShModel, 1, GL_FALSE, model.m);
    }
    glBindVertexArray(mesh.vao);
    glDrawArrays(GL_TRIANGLES, 0, mesh.count);
}
void dBox(bool mp, float tx, float ty, float tz, float sx, float sy, float sz,
          float r, float g, float b, float sm = 0.25f, int pat = 0, float em = 0.0f) {
    drawMesh(mp, g_cube, matBox(tx, ty, tz, sx, sy, sz), r, g, b, sm, pat, em);
}
void dWheel(bool mp, float ty, float tz, float diam = 0.80f) {
    drawMesh(mp, g_cyl, matWheelX(-0.56f, ty, tz, 0.14f, diam), 0.24f, 0.25f, 0.28f, 0.70f);
    drawMesh(mp, g_cyl, matWheelX( 0.56f, ty, tz, 0.14f, diam), 0.24f, 0.25f, 0.28f, 0.70f);
    drawMesh(mp, g_cyl, matWheelX( 0.00f, ty, tz, 1.12f, 0.16f), 0.16f, 0.17f, 0.19f, 0.45f);
}

void drawTrain(bool mp, float tz, float yOff, int kind) {
    int rev = g_app.leverVal[0] - 1;
    bool hl = g_app.headlightOn;
    if (kind == 2) {
        // Lokomotif Diesel 03 (C-C bogie, 6 axles)
        const float ax[6] = {-6.6f, -5.2f, -3.8f, 3.8f, 5.2f, 6.6f};
        for (float a : ax) dWheel(mp, 0.83f + yOff, tz + a, 0.90f);
        dBox(mp, 0, 0.96f+yOff, tz-5.2f, 2.25f, 0.45f, 4.1f, 0.14f, 0.15f, 0.17f, 0.35f);
        dBox(mp, 0, 0.96f+yOff, tz+5.2f, 2.25f, 0.45f, 4.1f, 0.14f, 0.15f, 0.17f, 0.35f);
        dBox(mp, 0, 1.00f+yOff, tz, 2.40f, 0.78f, 4.8f, 0.15f, 0.16f, 0.18f, 0.30f);
        dBox(mp, 0, 1.48f+yOff, tz, 2.86f, 0.34f, 16.8f, 0.18f, 0.19f, 0.22f, 0.35f);
        dBox(mp, 0, 1.56f+yOff, tz-8.45f, 2.88f, 0.38f, 0.22f, 0.94f, 0.74f, 0.12f, 0.45f);
        dBox(mp, 0, 1.56f+yOff, tz+8.45f, 2.88f, 0.38f, 0.22f, 0.94f, 0.74f, 0.12f, 0.45f);
        dBox(mp, 0, 2.38f+yOff, tz-6.2f, 2.45f, 1.48f, 3.6f, 0.80f, 0.14f, 0.14f, 0.55f);
        dBox(mp, 0, 2.95f+yOff, tz-3.1f, 2.82f, 2.68f, 3.0f, 0.80f, 0.14f, 0.14f, 0.55f);
        dBox(mp, 0, 3.55f+yOff, tz-4.61f, 2.25f, 0.82f, 0.08f, 0.08f, 0.12f, 0.17f, 0.90f);
        dBox(mp, 0, 3.55f+yOff, tz-3.1f, 2.86f, 0.82f, 2.0f, 0.08f, 0.12f, 0.17f, 0.90f);
        dBox(mp, 0, 4.34f+yOff, tz-3.1f, 2.92f, 0.22f, 3.2f, 0.22f, 0.23f, 0.26f, 0.35f);
        dBox(mp, 0, 2.82f+yOff, tz+2.8f, 2.18f, 2.36f, 9.6f, 0.18f, 0.20f, 0.23f, 0.48f);
        dBox(mp, 0, 2.02f+yOff, tz+2.8f, 2.22f, 0.28f, 9.66f, 0.94f, 0.74f, 0.12f, 0.50f);
        dBox(mp, 0, 4.10f+yOff, tz+5.4f, 2.40f, 0.32f, 3.8f, 0.28f, 0.29f, 0.32f, 0.40f);
        drawMesh(mp, g_cyl, matBox(0, 4.28f+yOff, tz+1.2f, 0.52f, 0.65f, 0.52f), 0.14f, 0.14f, 0.16f, 0.5f);
        if (mp) {
            float fz = (rev >= 0) ? (tz - 8.03f) : (tz + 7.64f), hEm = hl ? 4.4f : 0.0f;
            dBox(true, 0, 2.88f+yOff, fz, 0.44f, 0.26f, 0.08f, hl?1:0.3f, hl?0.95f:0.3f, hl?0.8f:0.3f, 0.9f, 0, hEm);
            dBox(true, -0.78f, 1.98f+yOff, fz, 0.24f, 0.24f, 0.08f, hl?1:0.3f, hl?0.95f:0.3f, hl?0.8f:0.3f, 0.9f, 0, hEm);
            dBox(true,  0.78f, 1.98f+yOff, fz, 0.24f, 0.24f, 0.08f, hl?1:0.3f, hl?0.95f:0.3f, hl?0.8f:0.3f, 0.9f, 0, hEm);
        }
        return;
    }
    // EMU Commuter (0) & Express (1)
    bool exp = (kind == 1);
    float bR = exp?0.78f:0.86f, bG = exp?0.83f:0.88f, bB = exp?0.90f:0.90f;
    float sR = exp?0.09f:0.86f, sG = exp?0.36f:0.20f, sB = exp?0.76f:0.14f;
    const float axles[4] = {-6.0f, -4.0f, 4.0f, 6.0f};
    for (float a : axles) dWheel(mp, 0.78f + yOff, tz + a, 0.80f);
    dBox(mp, 0, 0.90f+yOff, tz-5.0f, 2.1f, 0.42f, 3.2f, 0.14f, 0.15f, 0.17f, 0.32f);
    dBox(mp, 0, 0.90f+yOff, tz+5.0f, 2.1f, 0.42f, 3.2f, 0.14f, 0.15f, 0.17f, 0.32f);
    dBox(mp, 0, 1.30f+yOff, tz, 2.68f, 0.46f, 16.5f, exp?0.10f:0.16f, exp?0.16f:0.17f, exp?0.26f:0.20f, 0.30f);
    dBox(mp, 0, 2.75f+yOff, tz, 2.86f, 2.55f, 17.0f, bR, bG, bB, 0.62f);
    dBox(mp, 0, 2.22f+yOff, tz, 2.90f, 0.40f, 17.06f, sR, sG, sB, 0.55f);
    if (exp) dBox(mp, 0, 2.48f+yOff, tz, 2.91f, 0.12f, 17.08f, 0.96f, 0.76f, 0.16f, 0.60f);
    dBox(mp, 0, 3.12f+yOff, tz, 2.89f, 0.88f, 15.2f, 0.08f, 0.12f, 0.18f, 0.92f);
    dBox(mp, 0, 3.18f+yOff, tz+8.51f, 2.38f, 0.96f, 0.06f, 0.07f, 0.11f, 0.17f, 0.94f);
    dBox(mp, 0, 3.18f+yOff, tz-8.51f, 2.38f, 0.96f, 0.06f, 0.07f, 0.11f, 0.17f, 0.94f);
    dBox(mp, 0, 4.10f+yOff, tz, 2.70f, 0.24f, 16.8f, 0.38f, 0.40f, 0.43f, 0.38f);
    dBox(mp, 0, 4.38f+yOff, tz-3.8f, 1.75f, 0.34f, 2.7f, 0.66f, 0.68f, 0.70f, 0.42f);
    dBox(mp, 0, 4.38f+yOff, tz+3.8f, 1.75f, 0.34f, 2.7f, 0.66f, 0.68f, 0.70f, 0.42f);
    dBox(mp, 0, 4.82f+yOff, tz, 0.08f, 1.15f, 0.08f, 0.28f, 0.29f, 0.31f, 0.55f);
    dBox(mp, 0, 5.38f+yOff, tz, 1.38f, 0.08f, 0.22f, 0.24f, 0.25f, 0.27f, 0.62f);
    if (mp) {
        float fz = (rev >= 0) ? (tz - 8.54f) : (tz + 8.54f), rz = (rev >= 0) ? (tz + 8.54f) : (tz - 8.54f);
        float hEm = hl ? 4.2f : 0.0f, hC = hl ? 0.98f : 0.28f;
        drawMesh(true, g_cyl, matBox(-0.82f, 1.98f+yOff, fz, 0.26f, 0.20f, 0.06f), hC, hC*0.95f, 0.78f, 0.9f, 0, hEm);
        drawMesh(true, g_cyl, matBox( 0.82f, 1.98f+yOff, fz, 0.26f, 0.20f, 0.06f), hC, hC*0.95f, 0.78f, 0.9f, 0, hEm);
        dBox(true, -0.82f, 1.98f+yOff, rz, 0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, hl ? 2.4f : 0.0f);
        dBox(true,  0.82f, 1.98f+yOff, rz, 0.26f, 0.18f, 0.06f, 0.92f, 0.14f, 0.12f, 0.8f, 0, hl ? 2.4f : 0.0f);
    }
}

void drawWorld(bool mp, float tz) {
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    bool hi = (g_app.cfg.detail == 1);
    float tc = std::floor(tz / 24.0f) * 24.0f;
    if (mp) {
        dBox(true, 0, -0.05f, tc, 560.0f, 0.1f, 560.0f, rt.groundCol[0], rt.groundCol[1], rt.groundCol[2], 0.04f, 1);
        dBox(true, 0,  0.08f, tc, 4.9f, 0.18f, 380.0f, 0.37f, 0.33f, 0.29f, 0.05f, 2);
    }
    int slCount = hi ? 30 : 18;
    float sc = std::floor(tz / 1.2f) * 1.2f;
    for (int i = -slCount; i <= slCount; ++i)
        dBox(mp, 0, 0.19f, sc + i * 1.2f, 2.35f, 0.10f, 0.24f, 0.44f, 0.42f, 0.40f, 0.10f);
    dBox(mp, -0.5335f, 0.31f, tc, 0.09f, 0.14f, 380.0f, 0.58f, 0.59f, 0.62f, 0.80f);
    dBox(mp,  0.5335f, 0.31f, tc, 0.09f, 0.14f, 380.0f, 0.58f, 0.59f, 0.62f, 0.80f);

    if (rt.hasLaa) {
int poles = hi ? 6 : 4;
    for (int p = -poles; p <= poles; ++p) {
        float pz = tc + p * 24.0f;
        drawMesh(mp, g_cyl, matBox(-2.85f, 3.2f, pz, 0.26f, 6.4f, 0.26f), 0.44f, 0.46f, 0.49f, 0.35f);
        drawMesh(mp, g_cyl, matBox( 2.85f, 3.2f, pz, 0.26f, 6.4f, 0.26f), 0.44f, 0.46f, 0.49f, 0.35f);
        dBox(mp, 0, 6.0f, pz, 6.0f, 0.20f, 0.20f, 0.44f, 0.46f, 0.49f, 0.35f);
    }
    if (mp) dBox(true, 0, 5.4f, tc, 0.045f, 0.045f, 380.0f, 0.16f, 0.16f, 0.18f, 0.6f);
}

    // Smooth non-blocky trees (round trunks + layered cone/sphere foliage)
    int tSpan = hi ? rt.treeStep : std::max(2, rt.treeStep - 2);
    float tb = std::floor(tz / 36.0f) * 36.0f;
    for (int t = -tSpan; t <= tSpan; ++t) {
        float wz = tb + t * 36.0f; int idx = static_cast<int>(std::round(wz / 36.0f));
        float h1 = std::fmod(std::abs(std::sin(idx * 12.9898f) * 43758.5453f), 1.0f);
        float h2 = std::fmod(std::abs(std::sin(idx * 78.233f) * 24634.6345f), 1.0f);
        float lx = -8.5f - h1 * 8.0f, rx = 8.5f + h2 * 9.0f;
        drawMesh(mp, g_cyl, matBox(lx, 2.3f, wz, 0.44f, 4.6f, 0.44f), 0.28f, 0.20f, 0.14f, 0.05f);
        drawMesh(mp, g_cone, matBox(lx, 4.4f, wz, 4.4f, 3.0f, 4.4f), 0.14f, 0.27f, 0.12f, 0.06f);
        drawMesh(mp, g_cone, matBox(lx, 5.9f+h2*0.4f, wz, 3.4f, 2.8f, 3.4f), 0.17f, 0.31f, 0.14f, 0.06f);
        drawMesh(mp, g_cone, matBox(lx, 7.2f+h2*0.5f, wz, 2.3f, 2.4f, 2.3f), 0.20f, 0.35f, 0.16f, 0.06f);
        drawMesh(mp, g_cyl, matBox(rx, 2.1f, wz+14.0f, 0.42f, 4.2f, 0.42f), 0.27f, 0.19f, 0.13f, 0.05f);
        drawMesh(mp, g_cone, matBox(rx, 4.1f, wz+14.0f, 4.0f, 3.4f, 4.0f), 0.13f, 0.26f, 0.12f, 0.06f);
        drawMesh(mp, g_cone, matBox(rx, 5.8f, wz+14.0f, 3.0f, 3.0f, 3.0f), 0.17f, 0.32f, 0.15f, 0.06f);
        drawMesh(mp, g_cone, matBox(rx, 7.1f, wz+14.0f, 2.0f, 2.4f, 2.0f), 0.21f, 0.37f, 0.17f, 0.06f);
    }

    float sb = std::floor(tz / 400.0f) * 400.0f;
    for (int s = -1; s <= 1; ++s) {
        float sz = sb + s * 400.0f;
        drawMesh(mp, g_cyl, matBox(2.35f, 2.3f, sz, 0.15f, 4.6f, 0.15f), 0.52f, 0.54f, 0.56f, 0.35f);
        dBox(mp, 2.35f, 4.5f, sz, 0.42f, 0.85f, 0.26f, 0.12f, 0.13f, 0.15f, 0.25f);
        if (mp) drawMesh(true, g_sphere, matBox(2.35f, 4.68f, sz + 0.14f, 0.22f, 0.22f, 0.10f), 0.15f, 0.98f, 0.38f, 0.9f, 0, 3.2f);
    }
    if (g_app.selectedMod < 0) drawTrain(mp, tz, 0.0f, g_app.selectedTrain);
}

void drawSvSplines(bool hiSel) {
    const auto& sv = g_app.sv;
    for (size_t si=0; si<sv.spSegs.size(); ++si) {
        const auto& sg=sv.spSegs[si]; int ia=svNFind(sv.spNodes,sg.a), ib=svNFind(sv.spNodes,sg.b); if(ia<0||ib<0) continue;
        float clen=std::hypot(sv.spNodes[ib].x-sv.spNodes[ia].x, sv.spNodes[ib].z-sv.spNodes[ia].z); bool sel=(hiSel && (int)si==sv.spSelSeg);
        int steps=std::clamp((int)std::ceil(clen/2.8f),4,24); float x0=0,z0=0,fx=0,fz=1,cl=0; if(!svEvalG(sv.spNodes,sv.spSegs,sg,0,x0,z0,fx,fz,cl)) continue;
        float acc=0.f; for (int k=1; k<=steps; ++k) {
            float x1=0,z1=0,fx1=0,fz1=1; svEvalG(sv.spNodes,sv.spSegs,sg,k/(float)steps,x1,z1,fx1,fz1,cl);
            float dx=x1-x0,dz=z1-z0,L=std::hypot(dx,dz); if (L>0.05f) {
                float sx=dx/L,sz=dz/L,mx=(x0+x1)*0.5f,mz=(z0+z1)*0.5f,yo=(k&1)*0.003f+(si&3)*0.005f;
                if (sg.style==0) { drawMesh(true,g_cube,matSegBox(mx,0.06f+yo,mz,sx,sz,5.2f,0.12f,L+0.12f),sel?0.36f:0.23f,sel?0.36f:0.24f,sel?0.30f:0.27f,0.08f,0,sel?0.3f:0.f);
                    for(acc+=L;acc>=6.f;acc-=6.f){float u=std::clamp(1.f-(acc-6.f)/L,0.f,1.f);drawMesh(true,g_cube,matSegBox(x0+dx*u,0.13f,z0+dz*u,sx,sz,0.16f,0.03f,2.2f),0.90f,0.90f,0.86f,0.1f);} }
                else if (sg.style==1) { drawMesh(true,g_cube,matSegBox(mx,1.25f,mz,sx,sz,0.06f,0.06f,L+0.18f),sel?1.f:0.50f,sel?0.8f:0.54f,sel?0.2f:0.58f,0.5f);
                    drawMesh(true,g_cube,matSegBox(mx,0.75f,mz,sx,sz,0.05f,0.05f,L+0.18f),0.46f,0.50f,0.54f,0.5f);
                    for(acc+=L;acc>=4.f;acc-=4.f){float u=std::clamp(1.f-(acc-4.f)/L,0.f,1.f);drawMesh(true,g_cyl,matSegBox(x0+dx*u,0.75f,z0+dz*u,sx,sz,0.12f,1.5f,0.12f),0.36f,0.34f,0.32f,0.3f);} }
                else if (sg.style==2) { drawMesh(true,g_cube,matSegBox(mx,6.2f,mz,sx,sz,0.05f,0.05f,L+0.18f),0.14f,0.14f,0.16f,0.6f);
                    for(acc+=L;acc>=20.f;acc-=20.f){float u=std::clamp(1.f-(acc-20.f)/L,0.f,1.f),px=x0+dx*u,pz=z0+dz*u;drawMesh(true,g_cyl,matSegBox(px,3.4f,pz,sx,sz,0.26f,6.8f,0.26f),0.42f,0.40f,0.36f,0.25f);drawMesh(true,g_cube,matSegBox(px,6.2f,pz,sx,sz,2.6f,0.18f,0.18f),0.42f,0.40f,0.36f,0.25f);} }
                else { drawMesh(true,g_cube,matSegBox(mx,0.475f+yo,mz,sx,sz,3.4f,0.95f,L+0.60f),sel?0.66f:0.58f,sel?0.64f:0.58f,sel?0.48f:0.56f,0.1f,0,sel?0.25f:0.f);
                    drawMesh(true,g_cube,matSegBox(mx-sz*1.55f,0.96f,mz+sx*1.55f,sx,sz,0.18f,0.04f,L+0.40f),0.96f,0.78f,0.16f,0.2f); drawMesh(true,g_cube,matSegBox(mx+sz*1.55f,0.96f,mz-sx*1.55f,sx,sz,0.18f,0.04f,L+0.40f),0.96f,0.78f,0.16f,0.2f); }
            } x0=x1; z0=z1;
        }
    }
    for (const auto& n : sv.spNodes) {
        bool rd = false;
        for (const auto& g : sv.spSegs) if (g.style==0 && (g.a==n.id || g.b==n.id)) { rd = true; break; }
        if (rd) drawMesh(true, g_cyl, matBox(n.x, 0.0595f, n.z, 5.2f, 0.119f, 5.2f), 0.23f, 0.24f, 0.27f, 0.08f, 0, 0.0f);
    }
}

static void drawSvTracksOnly(const SurveyorState& sv, float cx, float cz, float slStep, bool showSel) {
    for (size_t si=0; si<sv.segs.size(); ++si) {
        const auto& sg = sv.segs[si]; int ia=svNFind(sv.nodes,sg.a), ib=svNFind(sv.nodes,sg.b); if(ia<0||ib<0) continue;
        const auto& na=sv.nodes[ia]; const auto& nb=sv.nodes[ib]; float clen=std::hypot(nb.x-na.x, nb.z-na.z);
        if (std::hypot((na.x+nb.x)*0.5f-cx, (na.z+nb.z)*0.5f-cz) > clen*0.6f+460.f) continue;
        bool sel = showSel && ((int)si==sv.selSeg); int steps = std::clamp((int)std::ceil(clen/2.2f), 4, 28);
        float sR=sg.style==0?0.34f:0.44f, sG=sg.style==0?0.24f:0.42f, sB=sg.style==0?0.16f:0.40f;
        float rR=sel?1.f:0.58f, rG=sel?0.72f:0.60f, rB=sel?0.18f:0.64f, rE=sel?1.4f:0.f;
        float bR=sel?0.56f:0.37f, bG=sel?0.44f:0.33f, bB=sel?0.24f:0.29f;
        float x0=0,z0=0,fx=0,fz=1,cl=0; if(!svEvalG(sv.nodes,sv.segs,sg,0,x0,z0,fx,fz,cl)) continue;
        float y0=na.y, accSl=0.f, accLaa=12.f;
        for (int k=1; k<=steps; ++k) {
            float t=k/(float)steps, x1=0,z1=0,fx1=0,fz1=1; svEvalG(sv.nodes,sv.segs,sg,t,x1,z1,fx1,fz1,cl);
            float y1=na.y+(nb.y-na.y)*t, my=(y0+y1)*0.5f;
            float dx=x1-x0, dz=z1-z0, L=std::hypot(dx,dz);
            if (L > 0.05f) {
                float sx=dx/L, sz=dz/L, mx=(x0+x1)*0.5f, mz=(z0+z1)*0.5f, yo=(k&1)*0.004f;
                drawMesh(true,g_cube,matSegBox(mx,0.080f+my+yo,mz,sx,sz,4.1f,0.16f,L+0.65f),bR,bG,bB,0.05f,2,sel?0.25f:0.f);
                drawMesh(true,g_cube,matSegBox(mx-sz*0.5335f,0.30f+my,mz+sx*0.5335f,sx,sz,0.095f,0.13f,L+0.24f),rR,rG,rB,0.78f,0,rE);
                drawMesh(true,g_cube,matSegBox(mx+sz*0.5335f,0.30f+my,mz-sx*0.5335f,sx,sz,0.095f,0.13f,L+0.24f),rR,rG,rB,0.78f,0,rE);
                if (sg.style==2) { drawMesh(true,g_cube,matSegBox(mx,5.4f+my,mz,sx,sz,0.05f,0.05f,L+0.20f),0.16f,0.16f,0.18f,0.6f);
                    for (accLaa+=L; accLaa>=24.f; accLaa-=24.f) { float u=std::clamp(1.f-(accLaa-24.f)/L,0.f,1.f),px=x0+dx*u,pz=z0+dz*u,uy=y0+(y1-y0)*u;
                        drawMesh(true,g_cyl,matSegBox(px-sz*2.85f,3.2f+uy,pz+sx*2.85f,sx,sz,0.24f,6.4f,0.24f),0.44f,0.46f,0.49f,0.35f);
                        drawMesh(true,g_cyl,matSegBox(px+sz*2.85f,3.2f+uy,pz-sx*2.85f,sx,sz,0.24f,6.4f,0.24f),0.44f,0.46f,0.49f,0.35f);
                        drawMesh(true,g_cube,matSegBox(px,6.f+uy,pz,sx,sz,6.f,0.20f,0.20f),0.44f,0.46f,0.49f,0.35f); } }
                if (std::hypot(mx-cx,mz-cz)<165.f) { for (accSl+=L; accSl>=slStep; accSl-=slStep) {
                    float u=std::clamp(1.f-(accSl-slStep)/L,0.f,1.f),uy=y0+(y1-y0)*u; drawMesh(true,g_cube,matSegBox(x0+dx*u,0.19f+uy,z0+dz*u,sx,sz,2.30f,0.09f,0.24f),sR,sG,sB,0.10f); } }
            } x0=x1; z0=z1; y0=y1;
        }
    }
}
void drawSurveyorWorld() {
    svEnsureStarter(g_app.sv); const auto& sv = g_app.sv;
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    float gx = std::floor(sv.camX/50.f)*50.f, gz = std::floor(sv.camZ/50.f)*50.f;
    dBox(true, gx, -0.05f, gz, 800.f, 0.10f, 800.f, rt.groundCol[0], rt.groundCol[1], rt.groundCol[2], 0.04f, sv.showGrid?4:1);
    float slStep = sv.dist>165.f?3.8f:(sv.dist>95.f?2.4f:1.55f);
    drawSvTracksOnly(sv, sv.camX, sv.camZ, slStep, true);
    drawSvSplines(true);
    float rb = std::clamp(sv.dist * 0.017f, 0.75f, 2.3f);
    for (const auto& n : sv.nodes) { if (std::hypot(n.x-sv.camX,n.z-sv.camZ)>460.f) continue;
        bool sel=(n.id==sv.selNode), jnc=(svNDeg(sv.segs,n.id)>=3); float r=sel?1.f:(jnc?0.24f:0.96f),g=sel?0.80f:(jnc?0.94f:0.98f),b=sel?0.18f:(jnc?0.56f:1.f),em=sel?2.f:(jnc?1.4f:0.9f),rad=rb*(sel?1.24f:(jnc?1.12f:1.f));
        drawMesh(true,g_ring,matBox(n.x,n.y+0.42f,n.z,rad,1.f,rad),r,g,b,0.5f,0,em);
        if (sel) { drawMesh(true,g_cyl,matBox(n.x,n.y+1.5f,n.z,0.16f,2.4f,0.16f),r,g,b,0.5f,0,1.4f); drawMesh(true,g_sphere,matBox(n.x,n.y+2.9f,n.z,0.55f,0.55f,0.55f),r,g,b,0.8f,0,2.2f); }
        if (jnc) {
            auto br = svGetBr(sv, n.id); int cnt = (int)br.size();
            int actBi=0, effIdx=0, effCnt=cnt, trunkBi=-1, actS=-1, actNb=-1;
            if (cnt >= 3 && svSwitchDisplayState(sv, n.id, actBi, effIdx, effCnt, trunkBi, actS, actNb)) {
                for (int bi = 0; bi < cnt; ++bi) {
                    if (bi == trunkBi) continue;
                    const auto& sgt = sv.segs[br[bi].s];
                    int ia = svNFind(sv.nodes, sgt.a), ib = svNFind(sv.nodes, sgt.b);
                    if (ia < 0 || ib < 0) continue;
                    float cl0 = std::hypot(sv.nodes[ib].x-sv.nodes[ia].x, sv.nodes[ib].z-sv.nodes[ia].z);
                    bool isAct = (bi == actBi);
                    float dt = std::min(0.46f, (isAct ? 6.2f : 3.8f) / std::max(5.f, cl0));
                    float tt = (sgt.a == n.id) ? dt : (1.f - dt);
                    float ax = n.x, az = n.z, fx = 0, fz = 1, cl = 0;
                    svEvalG(sv.nodes, sv.segs, sgt, tt, ax, az, fx, fz, cl);
                    float dx = ax - n.x, dz = az - n.z, L = std::hypot(dx, dz);
                    if (L < 0.1f) continue;
                    float sx = dx/L, sz = dz/L, mx = (n.x+ax)*0.5f, mz = (n.z+az)*0.5f;
                    if (isAct) {
                        bool alt = (effIdx & 1) != 0;
                        drawMesh(true,g_cube,matSegBox(mx,n.y+0.54f,mz,sx,sz,0.38f,0.16f,L),0.12f,1.f,0.42f,0.4f,0,2.4f);
                        drawMesh(true,g_sphere,matBox(ax,n.y+0.72f,az,0.52f,0.52f,0.52f),alt?1.f:0.20f,alt?0.84f:1.f,alt?0.16f:0.46f,0.6f,0,2.5f);
                        drawMesh(true,g_cyl,matBox(n.x-sz*2.6f,n.y+1.0f,n.z+sx*2.6f,0.13f,2.0f,0.13f),0.32f,0.34f,0.38f,0.4f);
                        drawMesh(true,g_cube,matBox(n.x-sz*2.6f,n.y+2.1f,n.z+sx*2.6f,0.68f,0.68f,0.68f),alt?1.f:0.12f,alt?0.72f:1.f,0.14f,0.5f,0,2.2f);
                    } else {
                        drawMesh(true,g_cube,matSegBox(mx,n.y+0.48f,mz,sx,sz,0.24f,0.11f,L),0.98f,0.18f,0.16f,0.35f,0,1.8f);
                    }
                }
            }
        } }
    for (const auto& n : sv.spNodes) { if (std::hypot(n.x-sv.camX,n.z-sv.camZ)>460.f) continue;
        bool sel=(n.id==sv.spSelNode); float rad=rb*(sel?1.0f:0.78f);
        drawMesh(true,g_ring,matBox(n.x,0.40f,n.z,rad,1.f,rad),sel?1.f:0.22f,sel?0.82f:0.88f,sel?0.20f:1.f,0.5f,0,sel?2.f:1.1f); }
    if (sv.selObj >= 0) {
        int oi = svOFind(sv.objs, sv.selObj);
        if (oi >= 0) {
            const auto& o = sv.objs[oi];
            float rad = std::clamp(sv.dist * 0.032f, 2.2f, 5.2f);
            drawMesh(true, g_ring, matBox(o.x, 0.25f, o.z, rad, 1.f, rad), 1.f, 0.78f, 0.18f, 0.5f, 0, 2.0f);
            float fx = std::sin(o.yaw), fz = std::cos(o.yaw);
            drawMesh(true, g_cube, matSegBox(o.x + fx*rad*0.55f, 0.30f, o.z + fz*rad*0.55f, fx, fz, 0.24f, 0.12f, rad*0.9f), 1.f, 0.88f, 0.24f, 0.5f, 0, 2.2f);
        }
    }
    if (sv.dragging) {
        const auto& ns=sv.dragIsSpline?sv.spNodes:sv.nodes; const auto& ss=sv.dragIsSpline?sv.spSegs:sv.segs;
        float clen=std::hypot(sv.dragX1-sv.dragX0,sv.dragZ1-sv.dragZ0); float gr=sv.dragIsSpline?0.24f:1.f, gg=sv.dragIsSpline?0.90f:0.78f, gb=sv.dragIsSpline?1.f:0.18f;
        drawMesh(true,g_ring,matBox(sv.dragX0,0.48f,sv.dragZ0,rb*1.2f,1.f,rb*1.2f),sv.dragStartNode>=0?0.28f:gr,sv.dragStartNode>=0?1.f:gg,sv.dragStartNode>=0?0.48f:gb,0.5f,0,2.4f);
        drawMesh(true,g_ring,matBox(sv.dragX1,0.48f,sv.dragZ1,rb*1.2f,1.f,rb*1.2f),sv.dragEndNode>=0?0.28f:gr,sv.dragEndNode>=0?1.f:gg,sv.dragEndNode>=0?0.48f:gb,0.5f,0,2.4f);
        if (clen >= 2.5f) { int steps=std::clamp((int)std::ceil(clen/2.5f),4,24); float x0=0,z0=0,fx=0,fz=1,cl=0;
            if (svEvalPreview(ns,ss,sv.dragStartNode,sv.dragX0,sv.dragZ0,sv.dragEndNode,sv.dragX1,sv.dragZ1,0,x0,z0,fx,fz,cl))
                for (int k=1;k<=steps;++k) { float x1=0,z1=0; svEvalPreview(ns,ss,sv.dragStartNode,sv.dragX0,sv.dragZ0,sv.dragEndNode,sv.dragX1,sv.dragZ1,k/(float)steps,x1,z1,fx,fz,cl);
                    float dx=x1-x0,dz=z1-z0,L=std::hypot(dx,dz); if(L>0.05f){ float sx=dx/L,sz=dz/L,mx=(x0+x1)*0.5f,mz=(z0+z1)*0.5f;
                    if(sv.dragIsSpline) drawMesh(true,g_cube,matSegBox(mx,0.36f,mz,sx,sz,0.45f,0.14f,L+0.25f),gr,gg,gb,0.4f,0,2.0f);
                    else { drawMesh(true,g_cube,matSegBox(mx-sz*0.5335f,0.36f,mz+sx*0.5335f,sx,sz,0.16f,0.16f,L+0.25f),gr,gg,gb,0.4f,0,2.0f); drawMesh(true,g_cube,matSegBox(mx+sz*0.5335f,0.36f,mz-sx*0.5335f,sx,sz,0.16f,0.16f,L+0.25f),gr,gg,gb,0.4f,0,2.0f); } } x0=x1;z0=z1; } }
    } else if (sv.hasCursor) {
        static const float kTC[6][3]={{0.30f,0.72f,1.f},{0.98f,0.80f,0.24f},{0.26f,0.90f,0.56f},{0.24f,0.90f,1.f},{0.96f,0.28f,0.26f},{0.74f,0.42f,0.96f}};
        int ti=std::clamp(sv.tool,0,5); float r=kTC[ti][0],g=kTC[ti][1],b=kTC[ti][2];
        dBox(true,sv.cursorX,0.06f,sv.cursorZ,2.0f,0.08f,0.24f,r,g,b,0.5f,0,1.8f); dBox(true,sv.cursorX,0.06f,sv.cursorZ,0.24f,0.08f,2.0f,r,g,b,0.5f,0,1.8f);
        drawMesh(true,g_cyl,matBox(sv.cursorX,1.1f,sv.cursorZ,0.12f,2.2f,0.12f),r,g,b,0.5f,0,1.2f); drawMesh(true,g_sphere,matBox(sv.cursorX,2.3f,sv.cursorZ,0.45f,0.45f,0.45f),r,g,b,0.8f,0,2.0f);
    }
}

void ensureShadow(int sq) {
    int sz = (sq == 0) ? 0 : (sq == 1 ? 512 : (sq == 2 ? 1024 : 2048));
    if (sz == g_curShadowSize) return;
    g_curShadowSize = sz;
    if (sz == 0) return;
    if (!g_shadowFbo) glGenFramebuffers(1, &g_shadowFbo);
    if (!g_shadowTex) glGenTextures(1, &g_shadowTex);
    glBindTexture(GL_TEXTURE_2D, g_shadowTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, sz, sz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_shadowTex, 0);
    GLenum none = GL_NONE; glDrawBuffers(1, &none); glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void ensureSceneFbos(int rw, int rh, int aaMode) {
    if (rw == g_curRw && rh == g_curRh && aaMode == g_curAa) return;
    g_curRw = rw; g_curRh = rh; g_curAa = aaMode; g_msaaActive = false;
    if (!g_sceneFbo) glGenFramebuffers(1, &g_sceneFbo);
    if (!g_sceneTex) glGenTextures(1, &g_sceneTex);
    if (!g_sceneDepthRb) glGenRenderbuffers(1, &g_sceneDepthRb);
    glBindTexture(GL_TEXTURE_2D, g_sceneTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, rw, rh, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindRenderbuffer(GL_RENDERBUFFER, g_sceneDepthRb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, rw, rh);
    glBindFramebuffer(GL_FRAMEBUFFER, g_sceneFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, g_sceneTex, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, g_sceneDepthRb);

    if (aaMode == 2) {
        GLint maxS = 0; glGetIntegerv(GL_MAX_SAMPLES, &maxS);
        int samples = std::min(4, maxS);
        if (samples >= 2) {
            if (!g_msaaFbo) glGenFramebuffers(1, &g_msaaFbo);
            if (!g_msaaColorRb) glGenRenderbuffers(1, &g_msaaColorRb);
            if (!g_msaaDepthRb) glGenRenderbuffers(1, &g_msaaDepthRb);
            glBindRenderbuffer(GL_RENDERBUFFER, g_msaaColorRb);
            glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, rw, rh);
            glBindRenderbuffer(GL_RENDERBUFFER, g_msaaDepthRb);
            glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, rw, rh);
            glBindFramebuffer(GL_FRAMEBUFFER, g_msaaFbo);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, g_msaaColorRb);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, g_msaaDepthRb);
            if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) g_msaaActive = true;
        }
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

} // namespace

float routeSpeedLimit(float distM) {
    float c = std::fmod(std::max(0.0f, distM), 1600.0f);
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    return (c < 600.0f) ? rt.lim0 : ((c < 1000.0f) ? rt.lim1 : rt.lim2);
}
static SvTrackPos g_drvTrack;
static int g_drvRoute = -1;
static size_t g_drvSegCnt = 0;
static void drvSyncTrack() {
    int rIdx = std::clamp(g_app.selectedRoute, 0, kRouteCount - 1);
    svEnsureRouteLoaded(g_app.sv, rIdx);
    if (g_app.sv.segs.empty()) { g_drvTrack = SvTrackPos{}; g_drvRoute = rIdx; g_drvSegCnt = 0; return; }
    if (!g_drvTrack.valid || g_drvRoute != rIdx || g_drvSegCnt != g_app.sv.segs.size() || g_drvTrack.segIdx >= (int)g_app.sv.segs.size()) {
        g_drvRoute = rIdx; g_drvSegCnt = g_app.sv.segs.size();
        svTrackInit(g_app.sv, g_drvTrack, 0.0f, 0.0f);
    }
}
static bool drvCarPoseFn(float zOff, TrainzPose& out) {
    if (!g_drvTrack.valid || g_app.sv.segs.empty()) return false;
    SvTrackPos tp = g_drvTrack;
    if (std::fabs(zOff) > 0.01f) svTrackAdvance(g_app.sv, tp, -zOff);
    out = {tp.x, tp.y, tp.z, tp.fx, tp.fz};
    return true;
}
int drvAheadSwitch(float* outDist) {
    if (!g_drvTrack.valid || g_app.sv.segs.empty()) return -1;
    float d = 0.0f; int nid = svNextSwitchAhead(g_app.sv, g_drvTrack, 120.0f, d);
    if (outDist) *outDist = d;
    return nid;
}
static std::vector<SwMarker> g_swMarkers;
static char g_drvToast[80] = "";
static float g_drvToastT = 0.0f;
static bool g_fcInit = false;
static float g_fcX = 0.0f, g_fcY = 6.0f, g_fcZ = 0.0f, g_fcYaw = 0.0f, g_fcPitch = -0.18f;
static void drvSetToast(const char* msg) {
    std::snprintf(g_drvToast, sizeof(g_drvToast), "%s", msg ? msg : "");
    g_drvToastT = 2.4f;
}
int drvGetSwMarkers(const SwMarker** out) {
    if (out) *out = g_swMarkers.empty() ? nullptr : g_swMarkers.data();
    return (int)g_swMarkers.size();
}
void drvGetToast(char* out, int cap, float* outAlpha) {
    if (out && cap > 0) std::snprintf(out, cap, "%s", g_drvToast);
    if (outAlpha) *outAlpha = std::clamp(g_drvToastT / 0.6f, 0.0f, 1.0f);
}
void drvFreeCamMove(float fwd, float right, float up) {
    float fx = std::sin(g_fcYaw), fz = std::cos(g_fcYaw);
    float rx = -fz, rz = fx;
    g_fcX += fx * fwd + rx * right;
    g_fcZ += fz * fwd + rz * right;
    g_fcY = std::clamp(g_fcY + up, 1.0f, 120.0f);
}
void drvFreeCamLook(float dYaw, float dPitch) {
    g_fcYaw += dYaw;
    g_fcPitch = std::clamp(g_fcPitch + dPitch, -1.25f, 1.25f);
}
void drvFreeCamReset() { g_fcInit = false; }
int svFlipSwitchSmart(int nid, int* outEff, int* outCnt, int* outNb) {
    auto br = svGetBr(g_app.sv, nid);
    int n = (int)br.size();
    if (n < 3) return -1;
    int oldActBi = 0, oldEff = 0, effCnt = 0, trunkBi = -1, oldS = -1, oldNb = -1;
    svSwitchDisplayState(g_app.sv, nid, oldActBi, oldEff, effCnt, trunkBi, oldS, oldNb);
    int newActBi = oldActBi, newEff = oldEff, newS = oldS, nb = oldNb;
    for (int t = 0; t < n; ++t) {
        nb = svToggleSwitch(g_app.sv, nid);
        int rawBi = ((svGetSw(g_app.sv, nid) % n) + n) % n;
        svSwitchDisplayState(g_app.sv, nid, newActBi, newEff, effCnt, trunkBi, newS, nb);
        if (rawBi != trunkBi && newActBi != oldActBi) break;
    }
    if (outEff) *outEff = newEff;
    if (outCnt) *outCnt = effCnt;
    if (outNb) *outNb = nb;
    return nid;
}
int svFlipNearestSwitchSmart(int* outEff, int* outCnt, int* outNb) {
    const auto& sv = g_app.sv;
    int target = -1;
    if (sv.selNode >= 0 && svNDeg(sv.segs, sv.selNode) >= 3) {
        target = sv.selNode;
    } else {
        float rx = sv.hasCursor ? sv.cursorX : sv.camX;
        float rz = sv.hasCursor ? sv.cursorZ : sv.camZ;
        float best = 1e9f;
        for (const auto& n : sv.nodes) if (svNDeg(sv.segs, n.id) >= 3) {
            float d = std::hypot(n.x - rx, n.z - rz);
            if (d < best) { best = d; target = n.id; }
        }
    }
    if (target < 0) return -1;
    svPushUndo(g_app.sv);
    g_app.sv.selNode = target; g_app.sv.selSeg = -1;
    int ni = svNFind(g_app.sv.nodes, target);
    if (ni >= 0) { g_app.sv.cursorX = g_app.sv.nodes[ni].x; g_app.sv.cursorZ = g_app.sv.nodes[ni].z; g_app.sv.hasCursor = true; }
    g_app.sv.dirty = true;
    return svFlipSwitchSmart(target, outEff, outCnt, outNb);
}
int drvToggleSwitchById(int id, int* outIdx, int* outCnt, int* outNb) {
    int eff = 0, cnt = 0, nb = -1;
    if (svFlipSwitchSmart(id, &eff, &cnt, &nb) < 0) return -1;
    if (outIdx) *outIdx = eff;
    if (outCnt) *outCnt = cnt;
    if (outNb) *outNb = nb;
    char msg[80];
    if (cnt == 2) std::snprintf(msg, sizeof(msg), "WESEL #%d -> %s (ke #%d)", id, eff == 0 ? "LURUS" : "BELOK", nb);
    else std::snprintf(msg, sizeof(msg), "WESEL #%d -> cabang %d/%d (#%d)", id, eff + 1, cnt, nb);
    drvSetToast(msg);
    return id;
}
int drvToggleAheadSwitch(int* outNb) {
    float d = 0.0f; int nid = drvAheadSwitch(&d);
    if (nid < 0 && !g_swMarkers.empty()) nid = g_swMarkers[0].id;
    if (nid < 0) return -1;
    return drvToggleSwitchById(nid, nullptr, nullptr, outNb);
}
void resetTrainState() {
    g_app.leverVal[0] = 2; g_app.leverVal[1] = 0; g_app.leverVal[2] = 0; g_app.leverVal[3] = 0; g_app.leverVal[4] = 0;
    g_app.distMeters = 0.0f; g_app.speedMps = 0.0f;
    g_app.mrPsi = 136.0f; g_app.eqPsi = 90.0f; g_app.tpPsi = 90.0f; g_app.bcPsi = 0.0f; g_app.loadVal = 0.0f;
    g_drvRoute = -1; g_drvTrack = SvTrackPos{}; g_fcInit = false; drvSyncTrack();
}
void stepPhysics(float dt) {
    if (g_app.hornFlash > 0.0f) g_app.hornFlash = std::max(0.0f, g_app.hornFlash - dt);
    if (g_drvToastT > 0.0f) g_drvToastT = std::max(0.0f, g_drvToastT - dt);
    if (g_app.screen != SCR_DRIVE) return;
    int rev = g_app.leverVal[0] - 1, thr = g_app.leverVal[1], dyn = g_app.leverVal[2], trn = g_app.leverVal[3], ind = g_app.leverVal[4] * 5;
    float eqT = g_app.eqPsi, eqR = 10.0f;
    if (trn == 0) { eqT = 90.0f; eqR = 14.0f; } else if (trn == 2) { eqT = 78.0f; eqR = 12.0f; }
    else if (trn == 3) { eqT = 60.0f; eqR = 16.0f; } else if (trn == 4) { eqT = 0.0f; eqR = 48.0f; }
    g_app.eqPsi = (g_app.eqPsi < eqT) ? std::min(eqT, g_app.eqPsi + eqR * dt) : std::max(eqT, g_app.eqPsi - eqR * dt);
    float tpO = g_app.tpPsi;
    if (g_app.tpPsi > g_app.eqPsi) g_app.tpPsi = std::max(g_app.eqPsi, g_app.tpPsi - (trn == 4 ? 40.0f : 15.0f) * dt);
    else if (g_app.tpPsi < g_app.eqPsi && g_app.mrPsi > g_app.tpPsi + 3.0f) g_app.tpPsi = std::min(g_app.eqPsi, g_app.tpPsi + 10.0f * dt);
    if (g_app.tpPsi > tpO) g_app.mrPsi = std::max(70.0f, g_app.mrPsi - (g_app.tpPsi - tpO) * 0.35f);
    if (g_app.mrPsi < 126.0f) g_app.compOn = true; if (g_app.mrPsi >= 140.0f) g_app.compOn = false;
    if (g_app.compOn) g_app.mrPsi = std::min(140.0f, g_app.mrPsi + 3.5f * dt);
    float bcT = std::min(g_app.mrPsi, std::max(std::clamp((90.0f - g_app.tpPsi) * 1.65f, 0.0f, 64.0f), ind * 0.65f));
    g_app.bcPsi = (g_app.bcPsi < bcT) ? std::min(bcT, g_app.bcPsi + 28.0f * dt) : std::max(bcT, g_app.bcPsi - 22.0f * dt);
    float maxMps = kTrains[g_app.selectedTrain].maxKmh / 3.6f, absV = std::abs(g_app.speedMps);
    float eMax=0, eAcc=1.25f, eDec=1.0f, eDrag=0.0011f;
    if (g_app.selectedMod >= 0 && trainzGetEngineSpec(eMax, eAcc, eDec, eDrag)) maxMps = eMax;
    float trac = (rev != 0 && thr > 0 && dyn == 0) ? rev * (thr / 8.0f) * eAcc * std::clamp(1.0f - absV / (maxMps + 4.0f), 0.12f, 1.0f) : 0.0f;
    float drag = 0.03f + eDrag * absV * absV;
    float brk = ((g_app.bcPsi / 64.0f) * 1.75f + (ind / 100.0f) * 0.70f) * eDec + (dyn > 0 && absV > 0.25f ? (dyn / 8.0f) * 0.95f * std::clamp(absV / 4.0f, 0.2f, 1.0f) : 0.0f);
    if (absV < 0.08f && std::abs(trac) <= brk + drag) g_app.speedMps = 0.0f;
    else {
        float dir = (absV >= 0.08f) ? (g_app.speedMps > 0 ? 1.0f : -1.0f) : (trac > 0 ? 1.0f : -1.0f);
        float ps = g_app.speedMps >= 0 ? 1.0f : -1.0f;
        g_app.speedMps += (trac - dir * (drag + brk)) * dt;
        if (absV > 0.08f && (g_app.speedMps >= 0 ? 1.0f : -1.0f) != ps && std::abs(trac) < brk + drag) g_app.speedMps = 0.0f;
    }
    g_app.speedMps = std::clamp(g_app.speedMps, -16.7f, maxMps);
    g_app.distMeters += g_app.speedMps * dt;
    drvSyncTrack();
    if (g_drvTrack.valid) { svTrackAdvance(g_app.sv, g_drvTrack, g_app.speedMps * dt); if (g_drvTrack.hitEnd) g_app.speedMps = 0.0f; }
    g_app.loadVal = (dyn > 0) ? dyn * 65.0f : ((rev != 0 && thr > 0) ? thr * 100.0f * std::clamp(1.0f - absV / 32.0f, 0.35f, 1.0f) : 0.0f);
}
static GLint uHLOn=-1, uHLPos=-1, uHLDir=-1;
void sceneInit() {
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glCullFace(GL_BACK);
    buildMeshes(); glGenVertexArrays(1, &g_skyVao); glGenVertexArrays(1, &g_postVao);
    trainzSetCarPoseFn(drvCarPoseFn);
    g_shadowProg = linkProgram(kShVS, kShFS); uShLS = glGetUniformLocation(g_shadowProg, "uLightSpace"); uShModel = glGetUniformLocation(g_shadowProg, "uModel");
    g_skyProg = linkProgram(kSkyVS, kSkyFS); uSkySun = glGetUniformLocation(g_skyProg, "uSunDir");
    uSkyFwd = glGetUniformLocation(g_skyProg, "uCamForward"); uSkyRight = glGetUniformLocation(g_skyProg, "uCamRight");
    uSkyUp = glGetUniformLocation(g_skyProg, "uCamUp"); uSkyTan = glGetUniformLocation(g_skyProg, "uTanHalfFov"); uSkyAsp = glGetUniformLocation(g_skyProg, "uAspect"); uSkyHor = glGetUniformLocation(g_skyProg, "uSkyHor"); uSkyZen = glGetUniformLocation(g_skyProg, "uSkyZen");
    g_mainProg = linkProgram(kMainVS, kMainFS); uVP = glGetUniformLocation(g_mainProg, "uViewProj");
    uModel = glGetUniformLocation(g_mainProg, "uModel"); uLS = glGetUniformLocation(g_mainProg, "uLightSpace");
    uCol = glGetUniformLocation(g_mainProg, "uBaseColor"); uSun = glGetUniformLocation(g_mainProg, "uSunDir");
    uCam = glGetUniformLocation(g_mainProg, "uCamPos"); uSmooth = glGetUniformLocation(g_mainProg, "uSmoothness");
    uPat = glGetUniformLocation(g_mainProg, "uPattern"); uEm = glGetUniformLocation(g_mainProg, "uEmissive");
    uFogD = glGetUniformLocation(g_mainProg, "uFogDensity"); uShMode = glGetUniformLocation(g_mainProg, "uShadowMode");
    uStudio = glGetUniformLocation(g_mainProg, "uStudioMode"); uShMap = glGetUniformLocation(g_mainProg, "uShadowMap"); uSunCol = glGetUniformLocation(g_mainProg, "uSunCol"); uFogCol = glGetUniformLocation(g_mainProg, "uFogCol"); uHLOn=glGetUniformLocation(g_mainProg,"uHLOn"); uHLPos=glGetUniformLocation(g_mainProg,"uHLPos"); uHLDir=glGetUniformLocation(g_mainProg,"uHLDir");
    g_postProg = linkProgram(kPostVS, kPostFS); g_uGrS=glGetUniformLocation(g_postProg,"uGrSun"); g_uGrV=glGetUniformLocation(g_postProg,"uGrVis"); g_uGrC=glGetUniformLocation(g_postProg,"uGrCol"); uPostTex = glGetUniformLocation(g_postProg, "uSceneTex");
    uPostInv = glGetUniformLocation(g_postProg, "uInvRes"); uPostFxaa = glGetUniformLocation(g_postProg, "uFxaa");
    g_curShadowSize = -1; g_curRw = -1;
}
void sceneRenderFrame(float dt) {
    bool studio = (g_app.screen == SCR_RAILYARD);
    bool surveyor = (g_app.screen == SCR_SURVEYOR || (g_app.screen == SCR_OPTIONS && g_app.prevScreen == SCR_SURVEYOR));
    float scale = (g_app.cfg.renderScale == 0) ? 0.75f : 1.0f;
    int rw = std::max(1, static_cast<int>(g_app.width * scale));
    int rh = std::max(1, static_cast<int>(g_app.height * scale));
    ensureShadow(g_app.cfg.shadowQ);
    ensureSceneFbos(rw, rh, surveyor ? 0 : g_app.cfg.aaMode);

    float tz = studio ? 0.0f : -g_app.distMeters;
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    bool driveView = (g_app.screen == SCR_DRIVE || g_app.screen == SCR_LOADING || (g_app.screen == SCR_OPTIONS && g_app.prevScreen == SCR_DRIVE));
    if (driveView) drvSyncTrack();
    bool drvOnSv = driveView && !surveyor && !studio && (g_app.selectedMod >= 0) && g_drvTrack.valid && !g_app.sv.segs.empty();
    float pX = drvOnSv ? g_drvTrack.x : 0.0f, pY = drvOnSv ? g_drvTrack.y : 0.0f, pZ = drvOnSv ? g_drvTrack.z : tz;
    float pFx = drvOnSv ? g_drvTrack.fx : 0.0f, pFz = drvOnSv ? g_drvTrack.fz : -1.0f;
    float pRx = -pFz, pRz = pFx, pBx = -pFx, pBz = -pFz, pYaw = std::atan2(pFx, -pFz);
    trainzSetPose(drvOnSv, pX, pY, pZ, pFx, pFz);
    Vec3 sunDir = studio ? vNorm({0.55f, 0.80f, 0.45f}) : vNorm({rt.sunDir[0], rt.sunDir[1], rt.sunDir[2]});
    float sCol[3] = {rt.sunCol[0], rt.sunCol[1], rt.sunCol[2]};
    float sHor[3] = {rt.skyHor[0], rt.skyHor[1], rt.skyHor[2]};
    float sZen[3] = {rt.skyZen[0], rt.skyZen[1], rt.skyZen[2]};
    if (driveView) {
        static const float kTP[5] = {-1.0f, 6.7f, 12.2f, 17.5f, 21.5f};
        int tp = std::clamp(g_app.cfg.timePreset, 0, 4);
        float hr = (tp == 0) ? std::fmod(g_app.clockH.load() + g_app.clockM.load() / 60.0f, 24.0f) : kTP[tp];
        if (hr < 0.0f) hr += 24.0f;
        struct SkyKf { float h, el, az, sr, sg, sb, hr_, hg, hb, zr, zg, zb; };
        static const SkyKf kK[] = {
            { 0.0f, 0.50f, 0.55f, 0.38f,0.46f,0.72f, 0.08f,0.12f,0.22f, 0.03f,0.05f,0.13f},
            { 5.0f, 0.18f, 1.35f, 0.50f,0.46f,0.66f, 0.24f,0.23f,0.36f, 0.07f,0.10f,0.22f},
            { 6.5f, 0.18f, 1.45f, 1.00f,0.72f,0.46f, 0.90f,0.62f,0.42f, 0.24f,0.42f,0.74f},
            { 9.5f, 0.68f, 0.95f, 1.00f,0.96f,0.88f, 0.72f,0.84f,0.96f, 0.24f,0.52f,0.92f},
            {12.5f, 1.02f, 0.25f, 1.00f,0.98f,0.94f, 0.74f,0.86f,0.98f, 0.20f,0.48f,0.94f},
            {16.5f, 0.46f,-0.85f, 1.00f,0.86f,0.68f, 0.86f,0.74f,0.58f, 0.26f,0.46f,0.82f},
            {17.8f, 0.16f,-1.28f, 1.00f,0.58f,0.32f, 0.94f,0.52f,0.28f, 0.26f,0.34f,0.64f},
            {18.9f, 0.12f,-1.42f, 0.82f,0.44f,0.36f, 0.56f,0.30f,0.32f, 0.11f,0.14f,0.32f},
            {20.0f, 0.44f,-0.65f, 0.38f,0.46f,0.72f, 0.08f,0.12f,0.22f, 0.03f,0.05f,0.13f},
            {24.0f, 0.50f, 0.55f, 0.38f,0.46f,0.72f, 0.08f,0.12f,0.22f, 0.03f,0.05f,0.13f},
        };
        int ki = 0; while (ki < 8 && hr > kK[ki+1].h) ++ki;
        const auto& a = kK[ki]; const auto& b = kK[ki+1];
        float t = std::clamp((hr - a.h) / std::max(0.001f, b.h - a.h), 0.0f, 1.0f);
        t = t * t * (3.0f - 2.0f * t);
        auto L = [&](float x, float y){ return x + (y - x) * t; };
        float el = L(a.el, b.el), az = L(a.az, b.az);
        sunDir = vNorm({std::sin(az)*std::cos(el), std::sin(el), std::cos(az)*std::cos(el)});
        sCol[0]=L(a.sr,b.sr); sCol[1]=L(a.sg,b.sg); sCol[2]=L(a.sb,b.sb);
        sHor[0]=L(a.hr_,b.hr_); sHor[1]=L(a.hg,b.hg); sHor[2]=L(a.hb,b.hb);
        sZen[0]=L(a.zr,b.zr); sZen[1]=L(a.zg,b.zg); sZen[2]=L(a.zb,b.zb);
    }
    Vec3 lTarget = {pX, pY + 1.0f, pZ};
    Vec3 lPos = {lTarget.x + sunDir.x * 48.0f, lTarget.y + sunDir.y * 48.0f, lTarget.z + sunDir.z * 48.0f};
    Mat4 lightSpace = matMul(matOrtho(-28.0f, 28.0f, -24.0f, 24.0f, 2.0f, 120.0f), matLookAt(lPos, lTarget, {0,1,0}));

    if (!surveyor && g_app.cfg.shadowQ > 0 && g_curShadowSize > 0) {
        glBindFramebuffer(GL_FRAMEBUFFER, g_shadowFbo); glViewport(0, 0, g_curShadowSize, g_curShadowSize);
        glClear(GL_DEPTH_BUFFER_BIT); glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.0f, 4.0f);
        glUseProgram(g_shadowProg); glUniformMatrix4fv(uShLS, 1, GL_FALSE, lightSpace.m);
        if (studio) { if (g_app.selectedMod >= 0) trainzDrawShadow(uShLS, glGetUniformLocation(g_shadowProg, "uModel"), lightSpace.m, -0.38f, 0.0f); else drawTrain(false, 0.0f, -0.38f, g_app.selectedTrain); } else { if (!drvOnSv) drawWorld(false, tz); if (g_app.selectedMod >= 0) trainzDrawShadow(uShLS, glGetUniformLocation(g_shadowProg, "uModel"), lightSpace.m, 0.0f, tz); }
        glDisable(GL_POLYGON_OFFSET_FILL);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, g_msaaActive ? g_msaaFbo : g_sceneFbo);
    g_grV=0.0f;
    glViewport(0, 0, rw, rh);
    if (studio) glClearColor(1.0f, 1.0f, 1.0f, 1.0f); else glClearColor(sHor[0], sHor[1], sHor[2], 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    Vec3 camPos, target;
    if (studio) {
        Vec3 base = {0.0f, 1.95f, 0.0f};
        Vec3 eye = {g_app.ryDist * std::cos(g_app.ryPitch) * std::sin(g_app.ryYaw),
                    1.95f + g_app.ryDist * std::sin(g_app.ryPitch),
                    g_app.ryDist * std::cos(g_app.ryPitch) * std::cos(g_app.ryYaw)};
        Vec3 fwd = vNorm(vSub(base, eye)), rgt = vNorm(vCross(fwd, {0,1,0}));
        target = {base.x - rgt.x * 2.5f, base.y, base.z - rgt.z * 2.5f};
        camPos = {eye.x - rgt.x * 2.5f, eye.y, eye.z - rgt.z * 2.5f};
    } else if (surveyor) {
        const auto& sv = g_app.sv;
        target = {sv.camX, 0.2f, sv.camZ};
        camPos = {
            target.x + sv.dist * std::cos(sv.pitch) * std::sin(sv.yaw),
            target.y + sv.dist * std::sin(sv.pitch),
            target.z + sv.dist * std::cos(sv.pitch) * std::cos(sv.yaw)
        };
    } else if (!driveView) {
        g_app.menuAngle += dt * 0.14f;
        Vec3 base = {0.0f, 2.2f, tz};
        float d = 19.5f, pt = 0.22f;
        Vec3 eye = {d * std::cos(pt) * std::sin(g_app.menuAngle), 2.2f + d * std::sin(pt), tz + d * std::cos(pt) * std::cos(g_app.menuAngle)};
        Vec3 fwd = vNorm(vSub(base, eye)), rgt = vNorm(vCross(fwd, {0,1,0}));
        target = {base.x - rgt.x * 2.6f, base.y, base.z - rgt.z * 2.6f};
        camPos = {eye.x - rgt.x * 2.6f, eye.y, eye.z - rgt.z * 2.6f};
    } else if (g_app.camMode == 1) {
        float cp[3], cy = 0.0f, cpt = 0.0f;
        if (g_app.selectedMod >= 0 && trainzGetCabCam(cp, cy, cpt)) {
            camPos = {pX + pRx*cp[0] + pBx*cp[2], pY + cp[1], pZ + pRz*cp[0] + pBz*cp[2]};
            float yw = pYaw + cy + g_app.cabYaw;
            float pt = std::clamp(cpt + g_app.cabPitch, -1.48f, 1.48f);
            target = {camPos.x + std::sin(yw) * std::cos(pt) * 40.0f,
                      camPos.y + std::sin(pt) * 40.0f,
                      camPos.z - std::cos(yw) * std::cos(pt) * 40.0f};
        } else {
            camPos = {pX + pFx*8.65f, pY + 2.95f, pZ + pFz*8.65f};
            float yw=pYaw+g_app.cabYaw, pt=std::clamp(g_app.cabPitch,-1.48f,1.48f);
            target = {camPos.x + std::sin(yw)*std::cos(pt)*40.0f, camPos.y + std::sin(pt)*40.0f, camPos.z - std::cos(yw)*std::cos(pt)*40.0f};
        }
    } else if (g_app.camMode == 2) {
        target = {pX, pY + 2.2f, pZ}; camPos = {pX + pRx*10.5f + pFx*22.0f, pY + 2.2f, pZ + pRz*10.5f + pFz*22.0f};
    } else if (g_app.camMode == 3) {
        if (!g_fcInit) {
            g_fcInit = true;
            g_fcX = pX + pRx * 11.0f + pFx * 16.0f;
            g_fcY = pY + 6.5f;
            g_fcZ = pZ + pRz * 11.0f + pFz * 16.0f;
            g_fcYaw = std::atan2(pX - g_fcX, pZ - g_fcZ);
            g_fcPitch = -0.18f;
        }
        camPos = {g_fcX, g_fcY, g_fcZ};
        float cp_ = std::cos(g_fcPitch);
        target = {g_fcX + std::sin(g_fcYaw) * cp_ * 30.0f,
                  g_fcY + std::sin(g_fcPitch) * 30.0f,
                  g_fcZ + std::cos(g_fcYaw) * cp_ * 30.0f};
    } else {
        target = {pX, pY + 2.3f, pZ}; float oy = pYaw + g_app.yaw;
        camPos = {target.x + g_app.dist * std::cos(g_app.pitch) * std::sin(oy),
                  target.y + g_app.dist * std::sin(g_app.pitch),
                  target.z + g_app.dist * std::cos(g_app.pitch) * std::cos(oy)};
    }
    Vec3 camFwd = vNorm(vSub(target, camPos)), camRight = vNorm(vCross(camFwd, {0,1,0})), camUp = vCross(camRight, camFwd);
    float fovRad = ((g_app.camMode==1&&driveView)?65.0f:48.0f) * (3.14159265f / 180.0f), aspect = static_cast<float>(g_app.width) / static_cast<float>(g_app.height);
    Mat4 vp = matMul(matPerspective(fovRad, aspect, 0.2f, (surveyor || g_app.camMode==3) ? 650.0f : 380.0f), matLookAt(camPos, target, {0,1,0}));
    g_swMarkers.clear();
    if (drvOnSv || surveyor) {
        float maxSwD = surveyor ? 320.0f : 240.0f;
        float refX = surveyor ? g_app.sv.camX : pX, refZ = surveyor ? g_app.sv.camZ : pZ;
        for (const auto& n : g_app.sv.nodes) {
            auto br = svGetBr(g_app.sv, n.id); int cnt = (int)br.size(); if (cnt < 3) continue;
            float dn = std::hypot(n.x - camPos.x, n.z - camPos.z); if (dn > maxSwD) continue;
            float wx = n.x, wy = n.y + 3.4f, wz = n.z;
            float cx = vp.m[0]*wx + vp.m[4]*wy + vp.m[8]*wz + vp.m[12];
            float cy = vp.m[1]*wx + vp.m[5]*wy + vp.m[9]*wz + vp.m[13];
            float cw = vp.m[3]*wx + vp.m[7]*wy + vp.m[11]*wz + vp.m[15];
            if (cw > 0.25f) {
                float nx = cx / cw, ny = cy / cw;
                if (nx >= -0.98f && nx <= 0.98f && ny >= -0.98f && ny <= 0.98f) {
                    int actBi=0, effIdx=0, effCnt=cnt, trunkBi=-1, actS=-1, actNb=-1;
                    svSwitchDisplayState(g_app.sv, n.id, actBi, effIdx, effCnt, trunkBi, actS, actNb);
                    g_swMarkers.push_back({n.id, effIdx, effCnt, actNb, nx*0.5f+0.5f, 0.5f-ny*0.5f, std::hypot(n.x-refX, n.z-refZ)});
                }
            }
        }
        std::sort(g_swMarkers.begin(), g_swMarkers.end(), [](const SwMarker& a, const SwMarker& b){ return a.dist < b.dist; });
        if (g_swMarkers.size() > 8) g_swMarkers.resize(8);
    }

    if (!studio) {
        glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE); glUseProgram(g_skyProg);
        glUniform3f(uSkySun, sunDir.x, sunDir.y, sunDir.z); glUniform3f(uSkyFwd, camFwd.x, camFwd.y, camFwd.z);
        glUniform3f(uSkyRight, camRight.x, camRight.y, camRight.z); glUniform3f(uSkyUp, camUp.x, camUp.y, camUp.z);
        glUniform1f(uSkyTan, std::tan(fovRad * 0.5f)); glUniform1f(uSkyAsp, aspect);
        glUniform3f(uSkyHor, sHor[0], sHor[1], sHor[2]); glUniform3f(uSkyZen, sZen[0], sZen[1], sZen[2]);
        { static float _clT = 0.0f; _clT += 0.016f; GLint _ut = glGetUniformLocation(g_skyProg, "uTime"); if (_ut >= 0) glUniform1f(_ut, _clT); }
        {float _sx=(sunDir.x),_sy=(sunDir.y),_sz=(sunDir.z),_fx=(camFwd.x),_fy=(camFwd.y),_fz=(camFwd.z),_rx=(camRight.x),_ry=(camRight.y),_rz=(camRight.z),_ux=(camUp.x),_uy=(camUp.y),_uz=(camUp.z),_zf=_sx*_fx+_sy*_fy+_sz*_fz;if(_zf>0.05f){float _nx=(_sx*_rx+_sy*_ry+_sz*_rz)/(_zf*(aspect)*(std::tan(fovRad * 0.5f)));float _ny=(_sx*_ux+_sy*_uy+_sz*_uz)/(_zf*(std::tan(fovRad * 0.5f)));float _ed=std::max(std::abs(_nx)-1.f,std::abs(_ny)-1.f);g_grX=_nx*0.5f+0.5f;g_grY=_ny*0.5f+0.5f;g_grV=std::clamp(_zf*1.3f,0.f,1.f)*std::clamp(1.f-_ed*0.65f,0.f,1.f)*std::clamp((_sy+0.02f)*6.f,0.f,1.f);}g_grR=sCol[0];g_grG=sCol[1];g_grB=sCol[2];}
        glBindVertexArray(g_skyVao); glDrawArrays(GL_TRIANGLES, 0, 3);
        glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);
    }
    float fogD = surveyor ? 0.0014f : (((g_app.cfg.fogDist == 0) ? 0.0050f : ((g_app.cfg.fogDist == 2) ? 0.0012f : 0.0024f)) * rt.fogMul);
    glUseProgram(g_mainProg); glUniformMatrix4fv(uVP, 1, GL_FALSE, vp.m); glUniformMatrix4fv(uLS, 1, GL_FALSE, lightSpace.m);
    glUniform3f(uSun, sunDir.x, sunDir.y, sunDir.z); glUniform3f(uCam, camPos.x, camPos.y, camPos.z);
    glUniform1f(uFogD, fogD); glUniform1i(uShMode, surveyor ? 0 : g_app.cfg.shadowQ); glUniform1i(uStudio, studio ? 1 : 0);
    glUniform3f(uSunCol, sCol[0], sCol[1], sCol[2]); glUniform3f(uFogCol, sHor[0], sHor[1], sHor[2]);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_shadowTex); glUniform1i(uShMap, 0);
    bool hlFwd=(g_app.leverVal[0]!=0); float hs=hlFwd?1.0f:-1.0f; glUniform1i(uHLOn,(!studio&&!surveyor&&g_app.headlightOn)?1:0); glUniform3f(uHLPos,pX+pFx*6.2f*hs,pY+2.85f,pZ+pFz*6.2f*hs); glUniform3f(uHLDir,pFx*hs,-0.08f,pFz*hs);
    auto drawSvObjs = [&](bool hiSel) {
        svEnsureRouteLoaded(g_app.sv, std::clamp(g_app.selectedRoute, 0, kRouteCount - 1));
        if (g_app.sv.objs.empty()) return;
        const auto& assets = sceneryGetAssets();
        if (assets.empty()) return;
        static uint64_t sHash = 0; static size_t sCnt = 0;
        static std::unordered_map<std::string, int> aMap;
        uint64_t h = 1469598103934665603ULL;
        for (const auto& a : assets) {
            for (unsigned char c : a.name) h = (h ^ c) * 1099511628211ULL;
            h = (h ^ 0xffULL) * 1099511628211ULL;
        }
        if (h != sHash || assets.size() != sCnt) {
            aMap.clear(); aMap.reserve(assets.size());
            for (size_t x = 0; x < assets.size(); ++x) aMap[assets[x].name] = (int)x;
            sHash = h; sCnt = assets.size();
        }
        static std::vector<SceneryInstDraw> batch;
        batch.clear(); batch.reserve(g_app.sv.objs.size());
        for (const auto& o : g_app.sv.objs) {
            auto it = aMap.find(o.name);
            if (it == aMap.end()) continue;
            batch.push_back({it->second, o.x, o.y, o.z, o.yaw, o.scale, hiSel && o.id == g_app.sv.selObj});
        }
        if (!batch.empty())
            sceneryDrawBatch(g_mainProg, vp.m, lightSpace.m, &sunDir.x,
                sCol, sHor, fogD, batch.data(), (int)batch.size());
    };
    if (studio) {
        dBox(true, 0, -0.02f, 0, 80.0f, 0.04f, 80.0f, 1, 1, 1, 0.0f, 3);
        { if (g_app.selectedMod >= 0) trainzDrawMain(g_mainProg, vp.m, lightSpace.m, &sunDir.x, sCol, sHor, fogD, g_app.cfg.shadowQ, true, -0.38f, 0.0f); else drawTrain(true, 0.0f, -0.38f, g_app.selectedTrain); }
    } else if (surveyor) {
        drawSurveyorWorld();
        if (g_app.selectedMod >= 0)
            trainzDrawMain(g_mainProg, vp.m, lightSpace.m, &sunDir.x,
                sCol, sHor, fogD, g_app.cfg.shadowQ, false, 0.0f, 0.0f);
        drawSvObjs(true);
    } else {
        if (drvOnSv) {
            float gx = std::floor(pX/50.f)*50.f, gz = std::floor(pZ/50.f)*50.f;
            dBox(true, gx, -0.05f, gz, 900.f, 0.10f, 900.f, rt.groundCol[0], rt.groundCol[1], rt.groundCol[2], 0.04f, 1);
            drawSvTracksOnly(g_app.sv, pX, pZ, (g_app.cfg.detail == 1) ? 1.55f : 2.6f, false);
            for (const auto& n : g_app.sv.nodes) {
                auto br = svGetBr(g_app.sv, n.id); int cnt = (int)br.size();
                if (cnt < 3 || std::hypot(n.x-pX, n.z-pZ) > 260.f) continue;
                int actBi=0, effIdx=0, effCnt=cnt, trunkBi=-1, actS=-1, actNb=-1;
                svSwitchDisplayState(g_app.sv, n.id, actBi, effIdx, effCnt, trunkBi, actS, actNb);
                for (int bi = 0; bi < cnt; ++bi) {
                    if (bi == trunkBi) continue;
                    const auto& sgt = g_app.sv.segs[br[bi].s];
                    int ia = svNFind(g_app.sv.nodes, sgt.a), ib = svNFind(g_app.sv.nodes, sgt.b);
                    if (ia < 0 || ib < 0) continue;
                    float cl0 = std::hypot(g_app.sv.nodes[ib].x-g_app.sv.nodes[ia].x, g_app.sv.nodes[ib].z-g_app.sv.nodes[ia].z);
                    bool isAct = (bi == actBi);
                    float dt = std::min(0.48f, (isAct ? 7.0f : 4.2f) / std::max(5.f, cl0));
                    float tt = (sgt.a == n.id) ? dt : (1.f - dt);
                    float ax = n.x, az = n.z, fx = 0, fz = 1, cl = 0;
                    svEvalG(g_app.sv.nodes, g_app.sv.segs, sgt, tt, ax, az, fx, fz, cl);
                    float dx = ax - n.x, dz = az - n.z, L = std::hypot(dx, dz);
                    if (L < 0.15f) continue;
                    float sx = dx/L, sz = dz/L, mx = (n.x+ax)*0.5f, mz = (n.z+az)*0.5f;
                    if (isAct) {
                        drawMesh(true, g_cube, matSegBox(mx, n.y+0.58f, mz, sx, sz, 0.44f, 0.18f, L), 0.12f, 1.0f, 0.42f, 0.4f, 0, 2.5f);
                        drawMesh(true, g_sphere, matBox(ax, n.y+0.78f, az, 0.60f, 0.60f, 0.60f), 0.22f, 1.0f, 0.48f, 0.6f, 0, 2.7f);
                        drawMesh(true, g_cyl, matBox(n.x-sz*2.6f, n.y+1.15f, n.z+sx*2.6f, 0.14f, 2.3f, 0.14f), 0.30f, 0.32f, 0.36f, 0.4f);
                        bool alt = (effIdx & 1) != 0;
                        drawMesh(true, g_cube, matBox(n.x-sz*2.6f, n.y+2.45f, n.z+sx*2.6f, 0.78f, 0.78f, 0.78f), alt?1.f:0.12f, alt?0.72f:1.f, 0.14f, 0.5f, 0, 2.4f);
                    } else {
                        drawMesh(true, g_cube, matSegBox(mx, n.y+0.48f, mz, sx, sz, 0.28f, 0.12f, L), 0.98f, 0.18f, 0.16f, 0.35f, 0, 1.9f);
                    }
                }
            }
        } else { drawWorld(true, tz); }
        if (g_app.selectedMod >= 0)
            trainzDrawMain(g_mainProg, vp.m, lightSpace.m, &sunDir.x,
                sCol, sHor, fogD, g_app.cfg.shadowQ, false, 0.0f, tz);
        drawSvObjs(false);
        drawSvSplines(false);
    }

    if (g_msaaActive) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, g_msaaFbo); glBindFramebuffer(GL_DRAW_FRAMEBUFFER, g_sceneFbo);
        glBlitFramebuffer(0, 0, rw, rh, 0, 0, rw, rh, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0); glViewport(0, 0, g_app.width, g_app.height);
    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
    glUseProgram(g_postProg); glUniform2f(g_uGrS,g_grX,g_grY); glUniform1f(g_uGrV,g_grV); glUniform3f(g_uGrC,g_grR,g_grG,g_grB);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_sceneTex); glUniform1i(uPostTex, 0);
    glUniform2f(uPostInv, 1.0f / static_cast<float>(rw), 1.0f / static_cast<float>(rh));
    glUniform1i(uPostFxaa, (!surveyor && (g_app.cfg.aaMode == 1 || (g_app.cfg.aaMode == 2 && !g_msaaActive))) ? 1 : 0);
    glBindVertexArray(g_postVao); glDrawArrays(GL_TRIANGLES, 0, 3);
    glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST); glBindVertexArray(0);
}
