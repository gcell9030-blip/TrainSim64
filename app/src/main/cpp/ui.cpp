#include <chrono>
#include "sim.h"
#include "sv_io.h"
#include "trainz_mod.h"
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

const char* kUiVS = R"(#version 300 es
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aCol;
layout(location = 3) in vec4 aParam;
layout(location = 4) in float aType;
uniform vec2 uScreen;
out vec2 vUv; out vec4 vCol, vParam; out float vType;
void main() {
    vec2 ndc = vec2((aPos.x / uScreen.x) * 2.0 - 1.0, 1.0 - (aPos.y / uScreen.y) * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    vUv = aUv; vCol = aCol; vParam = aParam; vType = aType;
}
)";

const char* kUiFS = R"(#version 300 es
precision mediump float;
uniform sampler2D uFontTex;
in vec2 vUv; in vec4 vCol, vParam; in float vType;
out vec4 fragColor;
float sdRoundBox(vec2 p, vec2 b, float r) {
    vec2 q = abs(p) - b + vec2(r);
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
}
void main() {
    if (vType < 0.5) {
        fragColor = vec4(vCol.rgb, vCol.a * texture(uFontTex, vUv).r);
    } else if (vType < 1.5) {
        float r = min(vParam.z, min(vParam.x, vParam.y));
        float d = sdRoundBox(vUv, vParam.xy, r);
        float aa = max(fwidth(d), 0.65);
        float a = (vParam.w <= 0.001)
            ? (1.0 - smoothstep(-aa * 0.5, aa * 0.5, d))
            : (1.0 - smoothstep(vParam.w * 0.5 - aa * 0.5, vParam.w * 0.5 + aa * 0.5, abs(d + vParam.w * 0.5)));
        fragColor = vec4(vCol.rgb, vCol.a * a);
    } else {
        fragColor = vCol;
    }
}
)";

struct UiVert { float x, y, u, v, r, g, b, a, px, py, pz, pw, type; };
GLuint g_uiVao = 0, g_uiVbo = 0, g_uiProg = 0, g_fontTex = 0;
GLint uUiScreen = -1, uUiFont = -1;
std::vector<UiVert> g_verts;
float g_adv[192];
bool g_fontReady = false;
int g_fontW = 1024, g_fontH = 768;

int g_leverPid[5] = {-1, -1, -1, -1, -1};
int g_camPid0 = -1, g_camPid1 = -1;
float g_camX0 = 0, g_camY0 = 0, g_pinchDist = -1;
bool g_svUiTouch = false, g_svDragged = false;
float g_svStartX = 0, g_svStartY = 0;
int g_camPadPid = -1, g_camBtnPid = -1, g_camBtnIdx = -1;
float g_camPadDx = 0, g_camPadDy = 0, g_pinchMidX = 0, g_pinchMidY = 0, g_pinchAng = 0;
double g_svLastT = 0;

struct Rect { float x, y, w, h; };
bool inRect(const Rect& r, float x, float y) { return x >= r.x && x <= r.x + r.w && y >= r.y && y <= r.y + r.h; }

void uiTri(float x0, float y0, float u0, float v0, float x1, float y1, float u1, float v1,
           float x2, float y2, float u2, float v2, float r, float g, float b, float a,
           float px, float py, float pz, float pw, float tp) {
    g_verts.push_back({x0,y0,u0,v0,r,g,b,a,px,py,pz,pw,tp});
    g_verts.push_back({x1,y1,u1,v1,r,g,b,a,px,py,pz,pw,tp});
    g_verts.push_back({x2,y2,u2,v2,r,g,b,a,px,py,pz,pw,tp});
}
void uiSolidTri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
    uiTri(x0,y0,0,0, x1,y1,0,0, x2,y2,0,0, r,g,b,a, 0,0,0,0, 2.0f);
}
void uiGradV(float x, float y, float w, float h, float r, float g, float b, float a0, float a1) {
    g_verts.push_back({x,y,0,0,r,g,b,a0,0,0,0,0,2}); g_verts.push_back({x+w,y,0,0,r,g,b,a0,0,0,0,0,2}); g_verts.push_back({x+w,y+h,0,0,r,g,b,a1,0,0,0,0,2});
    g_verts.push_back({x,y,0,0,r,g,b,a0,0,0,0,0,2}); g_verts.push_back({x+w,y+h,0,0,r,g,b,a1,0,0,0,0,2}); g_verts.push_back({x,y+h,0,0,r,g,b,a1,0,0,0,0,2});
}
void uiRRect(float x, float y, float w, float h, float rad, float r, float g, float b, float a, float border = 0.0f) {
    float hw = w * 0.5f, hh = h * 0.5f, pad = 2.0f;
    float x0 = x - pad, y0 = y - pad, x1 = x + w + pad, y1 = y + h + pad;
    float u0 = -hw - pad, v0 = -hh - pad, u1 = hw + pad, v1 = hh + pad;
    uiTri(x0,y0,u0,v0, x1,y0,u1,v0, x1,y1,u1,v1, r,g,b,a, hw,hh,rad,border, 1.0f);
    uiTri(x0,y0,u0,v0, x1,y1,u1,v1, x0,y1,u0,v1, r,g,b,a, hw,hh,rad,border, 1.0f);
}
void uiCircle(float cx, float cy, float rad, float r, float g, float b, float a, float border = 0.0f) {
    uiRRect(cx - rad, cy - rad, rad * 2.0f, rad * 2.0f, rad, r, g, b, a, border);
}

float textWidth(const char* s, float pxH, bool bold) {
    if (!g_fontReady) return 0.0f;
    float sc = pxH / 42.0f, w = 0.0f; int base = bold ? 96 : 0;
    for (const char* p = s; *p; ++p) {
        int c = static_cast<unsigned char>(*p);
        if (c >= 32 && c <= 126) w += g_adv[base + (c - 32)] * sc;
    }
    return w;
}
void uiText(const char* s, float x, float cy, float pxH, int align, bool bold,
            float r, float g, float b, float a, bool shadow = true) {
    if (!g_fontReady || !s || !*s) return;
    float sc = pxH / 42.0f, tw = textWidth(s, pxH, bold), sx = x;
    if (align == 1) sx -= tw * 0.5f; else if (align == 2) sx -= tw;
    int base = bold ? 96 : 0;
    float yTop = cy - 31.0f * sc;
    int passes = shadow ? 2 : 1;
    for (int pass = 0; pass < passes; ++pass) {
        bool isSh = shadow && (pass == 0);
        float ox = isSh ? std::max(1.0f, pxH * 0.07f) : 0.0f, oy = ox;
        float cr = isSh ? 0.02f : r, cg = isSh ? 0.03f : g, cb = isSh ? 0.05f : b, ca = isSh ? a * 0.65f : a;
        float cur = sx;
        for (const char* p = s; *p; ++p) {
            int c = static_cast<unsigned char>(*p);
            if (c < 32 || c > 126) continue;
            int idx = base + (c - 32);
            if (c > 32) {
                int col = idx % 16, row = idx / 16;
                float u0 = (col * 64.0f) / g_fontW, u1 = ((col + 1) * 64.0f) / g_fontW;
                float v0 = (row * 64.0f) / g_fontH, v1 = ((row + 1) * 64.0f) / g_fontH;
                float gx = cur - 6.0f * sc + ox, gy = yTop + oy, gs = 64.0f * sc;
                uiTri(gx,gy,u0,v0, gx+gs,gy,u1,v0, gx+gs,gy+gs,u1,v1, cr,cg,cb,ca, 0,0,0,0, 0.0f);
                uiTri(gx,gy,u0,v0, gx+gs,gy+gs,u1,v1, gx,gy+gs,u0,v1, cr,cg,cb,ca, 0,0,0,0, 0.0f);
            }
            cur += g_adv[idx] * sc;
        }
    }
}

struct Metrics { float u, w, h, slotW, rightEnd, trackTop, trackBot, iconY, camY, panelLeft, panelRight; };
Metrics getM() {
    Metrics m{}; m.w = static_cast<float>(g_app.width); m.h = static_cast<float>(g_app.height);
    m.u = std::max(1.0f, std::min(m.h / 360.0f, m.w / 760.0f));
    m.slotW = 42.0f * m.u; m.rightEnd = m.w - 14.0f * m.u;
    m.trackBot = m.h - 28.0f * m.u; m.trackTop = m.h - 98.0f * m.u;
    m.iconY = m.h - 135.0f * m.u; m.camY = m.h - 13.0f * m.u;
    m.panelRight = m.rightEnd - 5.0f * m.slotW - 14.0f * m.u;
    m.panelLeft = m.panelRight - 148.0f * m.u;
    return m;
}
float slotCx(const Metrics& m, int i) { return m.rightEnd - (4 - i) * m.slotW - m.slotW * 0.5f; }
Rect menuBtnRect(const Metrics& m, int i) { float u = m.u; return {22.0f*u, (86.0f + i * 52.0f)*u, 206.0f*u, 46.0f*u}; }
Rect backBtnRect(const Metrics& m) { float u = m.u; return {m.w - 122.0f*u, m.h - 48.0f*u, 102.0f*u, 34.0f*u}; }

void drawMainMenu(const Metrics& m) {
    float u = m.u;
    // Sleek dark metallic Trainz 12-inspired left dock
    for (int _k = 0; _k < 24; ++_k) { float _t = _k / 24.0f, _sw = (m.w * 0.58f) / 24.0f;
        float _a = 0.62f * (1.0f - _t) * (1.0f - _t);
        uiGradV(_k * _sw, 0, _sw + 1.0f, m.h, 0.03f, 0.05f, 0.08f, _a, _a); }
    uiRRect(14*u, 14*u, 222*u, m.h - 28*u, 12*u, 0.07f, 0.09f, 0.13f, 0.84f);
    uiRRect(14*u, 14*u, 222*u, m.h - 28*u, 12*u, 0.72f, 0.80f, 0.90f, 0.28f, 1.2f*u);
    uiRRect(24*u, 72*u, 202*u, 2.5f*u, 1.2f*u, 0.22f, 0.62f, 0.96f, 0.95f);

    uiText("TRAINSIM", 26*u, 40*u, 24*u, 0, true, 0.95f, 0.97f, 1.0f, 1.0f);
    uiText("64", 155*u, 40*u, 24*u, 0, true, 0.30f, 0.74f, 1.0f, 1.0f);
    uiText("SIMULATOR KERETA  -  v0.9.5", 26*u, 61*u, 9.5f*u, 0, false, 0.74f, 0.80f, 0.88f, 0.85f, false);

    const char* titles[4] = {"RUTE", "RAILYARD", "SURVEYOR", "OPTIONS"};
    const char* subs[4] = {"Pilih jalur & mulai jalan", "Daftar & galeri armada", "Editor rute, rel & objek", "Anti-aliasing, shadow & FPS"};
    for (int i = 0; i < 4; ++i) {
        Rect r = menuBtnRect(m, i);
        bool pr = (g_app.pressBtn == 10 + i);
        uiRRect(r.x, r.y, r.w, r.h, 8*u, pr ? 0.18f : 0.12f, pr ? 0.42f : 0.16f, pr ? 0.70f : 0.22f, pr ? 0.96f : 0.88f);
        uiRRect(r.x, r.y, r.w, r.h, 8*u, pr ? 0.42f : 0.76f, pr ? 0.78f : 0.84f, pr ? 1.0f : 0.92f, pr ? 0.9f : 0.24f, 1.0f*u);
        float ar = (i == 0) ? 0.25f : ((i == 1) ? 0.95f : ((i == 2) ? 0.24f : 0.56f));
        float ag = (i == 0) ? 0.72f : ((i == 1) ? 0.65f : ((i == 2) ? 0.82f : 0.68f));
        float ab = (i == 0) ? 1.00f : ((i == 1) ? 0.18f : ((i == 2) ? 0.56f : 0.84f));
        uiRRect(r.x + 2*u, r.y + 7*u, 4*u, r.h - 14*u, 2*u, ar, ag, ab, 0.95f);
        uiText(titles[i], r.x + 16*u, r.y + 17*u, 14.5f*u, 0, true, 0.97f, 0.98f, 1.0f, 1.0f);
        uiText(subs[i], r.x + 16*u, r.y + 33*u, 8.6f*u, 0, false, 0.72f, 0.79f, 0.88f, 0.86f, false);
        uiText(">", r.x + r.w - 14*u, r.y + r.h * 0.5f, 15*u, 1, true, 0.60f, 0.78f, 0.96f, 0.85f, false);
    }

    // Active train pill at bottom of menu dock
    uiRRect(24*u, m.h - 56*u, 202*u, 32*u, 6*u, 0.05f, 0.07f, 0.10f, 0.75f);
    uiText("ARMADA AKTIF", 34*u, m.h - 46*u, 7.6f*u, 0, true, 0.52f, 0.74f, 0.96f, 0.9f, false);
    { const char* _at = (g_app.selectedMod >= 0 ? (trainzGetConsistCount()>1 ? trainzGetConsistSummary() : trainzGetActiveName()) : kTrains[g_app.selectedTrain].name);
      std::string _as = _at ? _at : ""; if (_as.size() > 30) _as = _as.substr(0, 28) + "..";
      uiText(_as.c_str(), 34*u, m.h - 33*u, (_as.size() > 22 ? 8.8f : 10.2f)*u, 0, true, 0.94f, 0.96f, 0.98f, 0.95f, false); }
}

void drawRoutes(const Metrics& m) {
    float u = m.u;
    uiGradV(0, 0, m.w, m.h, 0.02f, 0.04f, 0.07f, 0.56f, 0.66f);
    float px = 24*u, py = 22*u, pw = m.w - 48*u, ph = m.h - 44*u;
    uiRRect(px, py, pw, ph, 12*u, 0.07f, 0.09f, 0.13f, 0.92f);
    uiRRect(px, py, pw, ph, 12*u, 0.72f, 0.80f, 0.90f, 0.28f, 1.2f*u);
    uiText("PILIH RUTE", px + 20*u, py + 26*u, 17*u, 0, true, 0.96f, 0.98f, 1.0f, 1.0f);
    uiRRect(px + 20*u, py + 43*u, pw - 40*u, 1.5f*u, 0.8f*u, 0.24f, 0.64f, 0.98f, 0.80f);

    for (int i = 0; i < kRouteCount; ++i) {
        Rect r = {px + 18*u, py + 58*u + i * 58*u, 210*u, 50*u};
        bool sel = (i == g_app.selectedRoute);
        uiRRect(r.x, r.y, r.w, r.h, 8*u, sel ? 0.16f : 0.11f, sel ? 0.44f : 0.14f, sel ? 0.76f : 0.19f, sel ? 0.96f : 0.88f);
        uiRRect(r.x, r.y, r.w, r.h, 8*u, sel ? 0.42f : 0.74f, sel ? 0.80f : 0.82f, sel ? 1.0f : 0.90f, sel ? 0.95f : 0.18f, 1.1f*u);
        uiText(kRoutes[i].name, r.x + 12*u, r.y + 18*u, 11.2f*u, 0, true, 1, 1, 1, 1);
        uiText(kRoutes[i].sub, r.x + 12*u, r.y + 34*u, 8.4f*u, 0, false, 0.76f, 0.84f, 0.94f, 0.88f, false);
    }

    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    float dx = px + 242*u, dy = py + 58*u, dw = pw - 260*u, dh = ph - 118*u;
    uiRRect(dx, dy, dw, dh, 9*u, 0.11f, 0.15f, 0.22f, 0.90f);
    uiRRect(dx, dy, dw, dh, 9*u, 0.30f, 0.72f, 1.0f, 0.65f, 1.2f*u);
    uiText(rt.name, dx + 18*u, dy + 28*u, 15.5f*u, 0, true, 0.98f, 0.99f, 1.0f, 1.0f);
    uiText(rt.sub, dx + 18*u, dy + 50*u, 10.2f*u, 0, false, 0.68f, 0.80f, 0.95f, 0.92f, false);
    uiText(rt.spec, dx + 18*u, dy + 78*u, 9.8f*u, 0, false, 0.85f, 0.90f, 0.96f, 0.90f, false);
    char tBuf[96]; std::snprintf(tBuf, sizeof(tBuf), "Armada: %s", (g_app.selectedMod >= 0 ? trainzGetActiveName() : kTrains[g_app.selectedTrain].name));
    uiText(tBuf, dx + 18*u, dy + 106*u, 10.5f*u, 0, true, 0.98f, 0.80f, 0.30f, 0.96f, false);
    uiText(rt.hasLaa ? "Elektrifikasi: Tiang & LAA aktif" : "Elektrifikasi: Non-LAA (Cocok Diesel)",
           dx + 18*u, dy + 128*u, 9.4f*u, 0, false, 0.72f, 0.82f, 0.92f, 0.86f, false);

    Rect go = {m.w - 240*u, m.h - 48*u, 108*u, 34*u};
    uiRRect(go.x, go.y, go.w, go.h, 7*u, 0.15f, 0.56f, 0.92f, 0.96f);
    uiText("MULAI", go.x + go.w*0.5f, go.y + go.h*0.5f, 12.5f*u, 1, true, 1, 1, 1, 1);

    Rect bk = backBtnRect(m);
    uiRRect(bk.x, bk.y, bk.w, bk.h, 7*u, 0.18f, 0.22f, 0.28f, 0.94f);
    uiRRect(bk.x, bk.y, bk.w, bk.h, 7*u, 0.75f, 0.82f, 0.90f, 0.30f, 1.0f*u);
    uiText("KEMBALI", bk.x + bk.w*0.5f, bk.y + bk.h*0.5f, 11.5f*u, 1, true, 0.95f, 0.97f, 1.0f, 1.0f);
}

void drawRailyard(const Metrics& m) {
    static bool tsInit = false; if (!tsInit) { trainzScanAll(); tsInit = true; }
    float u = m.u; const auto& mods = trainzGetMods();
    int pages = std::max(1, ((int)mods.size() + 2) / 3);
    g_app.modPage = std::clamp(g_app.modPage, 0, pages - 1);
    auto clip = [](const std::string& s, size_t n){ return s.size() > n ? s.substr(0, n - 2) + ".." : s; };
    uiRRect(14*u, 14*u, 206*u, m.h - 28*u, 12*u, 0.08f, 0.10f, 0.14f, 0.92f);
    uiText("RAILYARD", 24*u, 30*u, 15.5f*u, 0, true, 0.97f, 0.98f, 1, 1);
    uiText("Geser latar putih untuk putar 360", 24*u, 44*u, 7.6f*u, 0, false, 0.68f, 0.76f, 0.86f, 0.85f, false);
    uiRRect(22*u, 52*u, 190*u, 1.5f*u, 0.8f*u, 0.95f, 0.65f, 0.18f, 0.90f);
    for (int i = 0; i < kTrainCount; ++i) {
        Rect r = {22*u, (58.0f + i * 38.0f)*u, 190*u, 33*u};
        bool sel = (g_app.selectedMod < 0 && i == g_app.selectedTrain);
        uiRRect(r.x, r.y, r.w, r.h, 7*u, sel?0.16f:0.12f, sel?0.44f:0.15f, sel?0.76f:0.20f, sel?0.96f:0.86f);
        uiRRect(r.x, r.y, r.w, r.h, 7*u, sel?0.42f:0.75f, sel?0.80f:0.82f, sel?1.0f:0.90f, sel?0.95f:0.16f, 1.0f*u);
        uiText(kTrains[i].name, r.x + 10*u, r.y + 12*u, 9.8f*u, 0, true, 1, 1, 1, 1);
        uiText(kTrains[i].sub, r.x + 10*u, r.y + 24*u, 7.4f*u, 0, false, 0.78f, 0.85f, 0.94f, 0.88f, false);
    }
    int nLoco=0, nCar=0; for(const auto& _m:mods) (_m.isLoco?nLoco:nCar)++; char hdr[48]; std::snprintf(hdr, sizeof(hdr), "LOKO %d | GERBONG %d", nLoco, nCar);
    uiText(hdr, 24*u, 179*u, 8.6f*u, 0, true, 0.98f, 0.74f, 0.28f, 0.96f, false);
    if (pages > 1) {
        uiRRect(162*u, 170*u, 22*u, 17*u, 4*u, 0.16f, 0.20f, 0.28f, 0.95f);
        uiRRect(188*u, 170*u, 22*u, 17*u, 4*u, 0.16f, 0.20f, 0.28f, 0.95f);
        uiText("<", 173*u, 178.5f*u, 9*u, 1, true, 1, 1, 1, 1, false);
        uiText(">", 199*u, 178.5f*u, 9*u, 1, true, 1, 1, 1, 1, false);
    }
    if (mods.empty()) {
        uiRRect(22*u, 190*u, 190*u, 40*u, 7*u, 0.11f, 0.14f, 0.19f, 0.85f);
        uiText("Belum ada kind traincar", 32*u, 205*u, 8.4f*u, 0, false, 0.75f, 0.82f, 0.90f, 0.9f, false);
        uiText("/TrainSim64/trains/<mod>", 32*u, 219*u, 7.6f*u, 0, false, 0.56f, 0.68f, 0.82f, 0.85f, false);
    } else for (int j = 0; j < 3; ++j) {
        int mi = g_app.modPage * 3 + j; if (mi >= (int)mods.size()) break;
        Rect r = {22*u, (190.0f + j * 33.0f)*u, 190*u, 30*u};
        bool sel = (g_app.selectedMod == mi);
        uiRRect(r.x, r.y, r.w, r.h, 6*u, sel?0.16f:0.12f, sel?0.44f:0.15f, sel?0.76f:0.20f, sel?0.96f:0.86f);
        bool isL=mods[mi].isLoco; uiRRect(r.x, r.y, r.w, r.h, 6*u, sel?0.42f:(isL?0.95f:0.24f), sel?0.80f:(isL?0.66f:0.78f), sel?1.0f:(isL?0.24f:0.95f), sel?0.95f:0.42f, 1.0f*u);
        uiText(clip(mods[mi].name, 25).c_str(), r.x + 10*u, r.y + 11*u, 9.0f*u, 0, true, 1, 1, 1, 1);
        char sub[48]; const auto& md=mods[mi]; if(md.massKg>0) std::snprintf(sub,sizeof(sub),"%s | %s | %.0ft",md.isLoco?"LOKO":"GERBONG",md.catClass.empty()?"TC":md.catClass.c_str(),md.massKg/1000.0f); else std::snprintf(sub,sizeof(sub),"%s | %s",md.isLoco?"LOKO":"GERBONG",md.catClass.empty()?"Trainz":md.catClass.c_str()); uiText(sub, r.x+10*u, r.y+22*u, 7.0f*u, 0, true, md.isLoco?1.0f:0.45f, md.isLoco?0.78f:0.88f, md.isLoco?0.30f:1.0f, 0.95f, false);
    }
    uiRRect(22*u, m.h - 44*u, 190*u, 24*u, 6*u, 0.13f, 0.24f, 0.36f, 0.95f);
    uiRRect(22*u, m.h - 44*u, 190*u, 24*u, 6*u, 0.32f, 0.72f, 1.0f, 0.55f, 1.0f*u);
    uiText("SCAN ULANG MOD", 117*u, m.h - 32*u, 8.6f*u, 1, true, 0.90f, 0.96f, 1, 1, false);
    float bx = 232*u, bw = m.w - bx - 14*u;
    uiRRect(bx, m.h - 54*u, bw, 40*u, 9*u, 0.08f, 0.10f, 0.14f, 0.90f);
    if (g_app.selectedMod >= 0 && g_app.selectedMod < (int)mods.size()) {
        uiText(clip(mods[g_app.selectedMod].name, 38).c_str(), bx + 14*u, m.h - 40*u, 11.4f*u, 0, true, 1, 1, 1, 1);
        uiText(trainzGetActiveStatus(), bx + 14*u, m.h - 24*u, 8.6f*u, 0, false, 0.72f, 0.88f, 1, 0.92f, false);
    } else {
        uiText((g_app.selectedMod >= 0 ? trainzGetActiveName() : kTrains[g_app.selectedTrain].name), bx + 14*u, m.h - 40*u, 12*u, 0, true, 1, 1, 1, 1);
        uiText(kTrains[g_app.selectedTrain].spec, bx + 14*u, m.h - 24*u, 9.0f*u, 0, false, 0.76f, 0.84f, 0.94f, 0.90f, false);
    }
    uiRRect(bx, 14*u, bw, 26*u, 7*u, 0.08f, 0.10f, 0.14f, 0.90f);
    uiText(clip(trainzGetConsistSummary(), 52).c_str(), bx + 12*u, 27*u, 8.6f*u, 0, true, 0.96f, 0.98f, 1.0f, 1.0f, false);
    uiRRect(bx, 44*u, 82*u, 22*u, 6*u, 0.12f, 0.42f, 0.28f, 0.95f);
    uiText("+ RANGKAI", bx + 41*u, 55*u, 8.0f*u, 1, true, 1, 1, 1, 1, false);
    uiRRect(bx + 88*u, 44*u, 82*u, 22*u, 6*u, 0.42f, 0.18f, 0.18f, 0.95f);
    uiText("- HAPUS", bx + 129*u, 55*u, 8.0f*u, 1, true, 1, 1, 1, 1, false);
    bool cv = trainzIsConsistView();
    uiRRect(bx + 176*u, 44*u, 82*u, 22*u, 6*u, cv?0.16f:0.20f, cv?0.44f:0.24f, cv?0.76f:0.30f, 0.95f);
    uiText(cv?"MODE: FULL":"MODE: SOLO", bx + 217*u, 55*u, 7.6f*u, 1, true, 1, 1, 1, 1, false);
    uiRRect(bx + 264*u, 44*u, 82*u, 22*u, 6*u, 0.22f, 0.25f, 0.30f, 0.95f);
    uiText("RESET", bx + 305*u, 55*u, 8.0f*u, 1, true, 1, 1, 1, 1, false);
    uiRRect(m.w - 224*u, m.h - 48*u, 94*u, 28*u, 6*u, g_app.headlightOn?0.78f:0.22f, g_app.headlightOn?0.58f:0.26f, g_app.headlightOn?0.12f:0.32f, 0.96f);
    uiText(g_app.headlightOn ? "LAMPU: ON" : "LAMPU: OFF", m.w - 177*u, m.h - 34*u, 9.2f*u, 1, true, 1, 1, 1, 1, false);
    uiRRect(m.w - 120*u, m.h - 48*u, 96*u, 28*u, 6*u, 0.18f, 0.22f, 0.28f, 0.95f);
    uiText("KEMBALI", m.w - 72*u, m.h - 34*u, 10*u, 1, true, 1, 1, 1, 1, false);
}

void drawOptions(const Metrics& m) {
    float u = m.u;
    uiGradV(0, 0, m.w, m.h, 0.02f, 0.04f, 0.07f, 0.56f, 0.66f);
    float px = 26*u, py = 20*u, pw = m.w - 52*u, ph = m.h - 40*u;
    uiRRect(px, py, pw, ph, 12*u, 0.07f, 0.09f, 0.13f, 0.92f);
    uiRRect(px, py, pw, ph, 12*u, 0.72f, 0.80f, 0.90f, 0.28f, 1.2f*u);
    uiText(g_app.prevScreen == SCR_DRIVE ? "OPTIONS  -  PAUSE" : "OPTIONS  -  GRAFIS & SIMULASI", px + 20*u, py + 26*u, 16.5f*u, 0, true, 0.96f, 0.98f, 1.0f, 1.0f);
    uiRRect(px + 20*u, py + 43*u, pw - 40*u, 1.5f*u, 0.8f*u, 0.24f, 0.64f, 0.98f, 0.80f);

    const char* labels[8] = {"ANTI-ALIASING", "KUALITAS SHADOW", "SKALA RENDER", "JARAK KABUT",
                             "DETAIL DUNIA", "TARGET FPS", "UNIT KECEPATAN", "SUARA KLAKSON"};
    const char* vals[8] = {
        g_app.cfg.aaMode == 0 ? "OFF" : (g_app.cfg.aaMode == 1 ? "FXAA" : "MSAA 4X"),
        g_app.cfg.shadowQ == 0 ? "OFF" : (g_app.cfg.shadowQ == 1 ? "LOW 512" : (g_app.cfg.shadowQ == 2 ? "MED 1024" : "HIGH 2048")),
        g_app.cfg.renderScale == 0 ? "75%" : "100%",
        g_app.cfg.fogDist == 0 ? "DEKAT" : (g_app.cfg.fogDist == 1 ? "NORMAL" : "JAUH"),
        g_app.cfg.detail == 0 ? "LOW" : "HIGH",
        g_app.cfg.fpsCap == 0 ? "30 FPS" : "60 FPS",
        g_app.cfg.unitMph == 0 ? "KM/H" : "MPH",
        g_app.cfg.soundOn == 0 ? "OFF" : "ON"
    };
    float colGap = 18*u, cw = (pw - 40*u - colGap) * 0.5f, rh = 44*u, gapY = 10*u;
    for (int i = 0; i < 8; ++i) {
        int col = i / 4, row = i % 4;
        float rx = px + 20*u + col * (cw + colGap), ry = py + 56*u + row * (rh + gapY);
        uiRRect(rx, ry, cw, rh, 8*u, 0.11f, 0.14f, 0.19f, 0.90f);
        uiRRect(rx, ry, cw, rh, 8*u, 0.72f, 0.80f, 0.90f, 0.18f, 1.0f*u);
        uiText(labels[i], rx + 12*u, ry + rh*0.5f, 10.5f*u, 0, true, 0.86f, 0.90f, 0.96f, 0.95f, false);
        float vw = 104*u, vx = rx + cw - vw - 10*u;
        uiRRect(vx, ry + 7*u, vw, rh - 14*u, 6*u, 0.16f, 0.42f, 0.72f, 0.95f);
        uiText("<", vx + 10*u, ry + rh*0.5f, 12*u, 1, true, 1, 1, 1, 0.85f, false);
        uiText(vals[i], vx + vw*0.5f, ry + rh*0.5f, 10.2f*u, 1, true, 1, 1, 1, 1.0f, false);
        uiText(">", vx + vw - 10*u, ry + rh*0.5f, 12*u, 1, true, 1, 1, 1, 0.85f, false);
    }

    Rect df = {px + 20*u, m.h - 50*u, 132*u, 32*u};
    uiRRect(df.x, df.y, df.w, df.h, 7*u, 0.24f, 0.19f, 0.15f, 0.92f);
    uiRRect(df.x, df.y, df.w, df.h, 7*u, 0.95f, 0.65f, 0.25f, 0.45f, 1.0f*u);
    uiText("RESET DEFAULT", df.x + df.w*0.5f, df.y + df.h*0.5f, 9.8f*u, 1, true, 1, 0.92f, 0.80f, 1, false);

    static const char* kTpL[5] = {"WAKTU: AUTO","WAKTU: PAGI","WAKTU: SIANG","WAKTU: SORE","WAKTU: MALAM"};
    Rect wt = {px + 162*u, m.h - 50*u, 148*u, 32*u};
    uiRRect(wt.x, wt.y, wt.w, wt.h, 7*u, 0.14f, 0.24f, 0.36f, 0.94f);
    uiRRect(wt.x, wt.y, wt.w, wt.h, 7*u, 0.32f, 0.72f, 0.98f, 0.55f, 1.0f*u);
    uiText(kTpL[std::clamp(g_app.cfg.timePreset,0,4)], wt.x+wt.w*0.5f, wt.y+wt.h*0.5f, 9.6f*u, 1, true, 0.92f,0.97f,1.0f,1, false);
    Rect bk = backBtnRect(m);
    uiRRect(bk.x, bk.y, bk.w, bk.h, 7*u, 0.16f, 0.54f, 0.90f, 0.96f);
    uiText("KEMBALI", bk.x + bk.w*0.5f, bk.y + bk.h*0.5f, 11.2f*u, 1, true, 1, 1, 1, 1);
}

void drawDriveHud(const Metrics& m) {
    float u = m.u;
    uiGradV(0, 0, m.w, 38*u, 0.02f, 0.03f, 0.06f, 0.52f, 0.0f);
    uiGradV(0, m.h - 158*u, m.w, 158*u, 0.02f, 0.03f, 0.06f, 0.0f, 0.72f);

    // Top-left Menu pill + info
    Rect mb = {12*u, 8*u, 64*u, 24*u};
    uiRRect(mb.x, mb.y, mb.w, mb.h, 6*u, 0.09f, 0.12f, 0.16f, 0.80f);
    uiRRect(mb.x, mb.y, mb.w, mb.h, 6*u, 0.8f, 0.86f, 0.94f, 0.35f, 1.0f*u);
    uiText("MENU", mb.x + mb.w*0.5f, mb.y + mb.h*0.5f, 9.8f*u, 1, true, 0.96f, 0.98f, 1.0f, 1.0f, false);

    const char* camNames[4] = {"ORBIT", "KAB", "CHASE", "FREE"};
    char camCabBuf[24]; std::snprintf(camCabBuf, sizeof(camCabBuf), "KAB %d/%d", trainzGetCabCamIdx()+1, std::max(1, trainzGetCabCamCount()));
    char topBuf[72], clkBuf[16];
    std::snprintf(topBuf, sizeof(topBuf), "%s  ·  %s  ·  %.2f km", (g_app.selectedMod >= 0 ? trainzGetActiveName() : kTrains[g_app.selectedTrain].name), (g_app.camMode==1 && trainzGetCabCamCount()>0 ? camCabBuf : camNames[std::clamp(g_app.camMode,0,3)]), std::max(0.0f, g_app.distMeters) / 1000.0f);
    Rect ob = {82*u, 8*u, 52*u, 24*u};
    uiRRect(ob.x, ob.y, ob.w, ob.h, 6*u, 0.09f, 0.12f, 0.16f, 0.80f);
    uiRRect(ob.x, ob.y, ob.w, ob.h, 6*u, 0.8f, 0.86f, 0.94f, 0.35f, 1.0f*u);
    uiText("OPT", ob.x + ob.w*0.5f, ob.y + ob.h*0.5f, 9.8f*u, 1, true, 0.96f, 0.98f, 1.0f, 1.0f, false);
    uiText(topBuf, 144*u, 20*u, 10.5f*u, 0, true, 0.95f, 0.97f, 1.0f, 0.95f);
    { float swD=0; int swId=drvAheadSwitch(&swD); if (swId>=0) {
        char wbBuf[32]; std::snprintf(wbBuf, sizeof(wbBuf), "WESEL #%d · %.0fm", swId, swD);
        Rect wb={m.w-196*u,8*u,110*u,24*u};
        uiRRect(wb.x,wb.y,wb.w,wb.h,6*u,0.10f,0.34f,0.22f,0.92f);
        uiRRect(wb.x,wb.y,wb.w,wb.h,6*u,0.28f,0.96f,0.58f,0.85f,1.0f*u);
        uiText(wbBuf,wb.x+wb.w*0.5f,wb.y+wb.h*0.5f,9.2f*u,1,true,0.94f,1.0f,0.96f,1,false); } }
    static const char* kTpN[5] = {"AUTO","PAGI","SIANG","SORE","MALAM"};
    int tp = std::clamp(g_app.cfg.timePreset, 0, 4);
    if (tp == 0) std::snprintf(clkBuf, sizeof(clkBuf), "%02d:%02d", g_app.clockH.load(), g_app.clockM.load());
    else std::snprintf(clkBuf, sizeof(clkBuf), "%s", kTpN[tp]);
    Rect cb = {m.w - 78*u, 8*u, 66*u, 24*u};
    uiRRect(cb.x, cb.y, cb.w, cb.h, 6*u, 0.09f, 0.12f, 0.16f, 0.78f);
    uiRRect(cb.x, cb.y, cb.w, cb.h, 6*u, 0.35f, 0.72f, 0.98f, tp==0?0.35f:0.80f, 1.0f*u);
    uiText(clkBuf, cb.x + cb.w*0.5f, cb.y + cb.h*0.5f, 9.6f*u, 1, true, 0.96f, 0.98f, 1.0f, 1.0f, false);

    // Driver portrait & smooth scrolling track strip
    float ax = 14*u, ay = m.h - 54*u, aw = 42*u;
    uiRRect(ax, ay, aw, aw, 7*u, 0.08f, 0.11f, 0.15f, 0.78f);
    uiRRect(ax, ay, aw, aw, 7*u, 0.85f, 0.90f, 0.96f, 0.35f, 1.0f*u);
    uiCircle(ax + aw*0.5f, ay + 17*u, 7.2f*u, 0.87f, 0.75f, 0.64f, 1.0f);
    uiRRect(ax + 12*u, ay + 8*u, 18*u, 6*u, 2.5f*u, 0.16f, 0.30f, 0.50f, 1.0f);
    uiRRect(ax + 8*u, ay + 26*u, 26*u, 12*u, 5*u, 0.14f, 0.25f, 0.42f, 1.0f);

    float sx = ax + aw + 12*u, ex = m.panelLeft - 14*u;
    if (ex - sx > 80*u) {
        float lineY = m.h - 23*u, spanM = 1200.0f, pxM = (ex - sx) / spanM, baseD = std::max(0.0f, g_app.distMeters);
        uiRRect(sx, lineY - 1.0f*u, ex - sx, 2.0f*u, 1.0f*u, 1, 1, 1, 0.85f);
        for (float d = std::ceil(baseD / 200.0f) * 200.0f; d <= baseD + spanM; d += 200.0f) {
            float tx = sx + (d - baseD) * pxM;
            uiRRect(tx - 0.6f*u, lineY - 15*u, 1.2f*u, 19*u, 0.5f*u, 1, 1, 1, 0.30f);
            char db[16]; std::snprintf(db, sizeof(db), "%.1f", d / 1000.0f);
            uiText(db, tx, lineY + 12*u, 8.8f*u, 1, false, 0.90f, 0.93f, 0.96f, 0.82f, false);
        }
        int cs = static_cast<int>(std::floor(baseD / 1600.0f));
        const float offs[3] = {0, 600, 1000}; const RouteDef& rtL = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)]; char l0[8], l1[8], l2[8]; std::snprintf(l0,8,"%.0f",rtL.lim0); std::snprintf(l1,8,"%.0f",rtL.lim1); std::snprintf(l2,8,"%.0f",rtL.lim2); const char* lm[3] = {l0, l1, l2};
        for (int cy = cs; cy <= cs + 2; ++cy) for (int k = 0; k < 3; ++k) {
            float d = cy * 1600.0f + offs[k]; if (d < baseD || d > baseD + spanM) continue;
            float tx = sx + (d - baseD) * pxM;
            uiRRect(tx - 0.9f*u, lineY - 24*u, 1.8f*u, 24*u, 0.8f*u, 1.0f, 0.84f, 0.28f, 0.90f);
            uiText(lm[k], tx, lineY - 31*u, 9.2f*u, 1, true, 1.0f, 0.86f, 0.32f, 0.96f);
        }
        for (float d = std::ceil(baseD / 400.0f) * 400.0f; d <= baseD + spanM; d += 400.0f) {
            float tx = sx + (d - baseD) * pxM;
            uiCircle(tx, lineY, 5.5f*u, 0.16f, 0.92f, 0.38f, 0.36f);
            uiCircle(tx, lineY, 2.8f*u, 0.24f, 1.0f, 0.46f, 1.0f);
        }
        uiSolidTri(sx - 2*u, lineY - 5*u, sx + 6.5f*u, lineY, sx - 2*u, lineY + 5*u, 1, 1, 1, 1);
    }

    // Crisp proportional speedometer & rounded 2x3 gauge boxes
    float mul = g_app.cfg.unitMph ? 0.621371f : 1.0f;
    int spdI = static_cast<int>(std::round(std::abs(g_app.speedMps) * 3.6f * mul));
    int limI = static_cast<int>(std::round(routeSpeedLimit(g_app.distMeters) * mul));
    char sb[16], lb[16]; std::snprintf(sb, sizeof(sb), "%d", spdI); std::snprintf(lb, sizeof(lb), "/ %d", limI);
    uiText(sb, m.panelLeft + 74*u, m.h - 79*u, 40*u, 2, true, 1, 1, 1, 1);
    uiText(lb, m.panelLeft + 80*u, m.h - 78*u, 17*u, 0, false, 0.86f, 0.90f, 0.95f, 0.88f);
    uiText(g_app.cfg.unitMph ? "MPH" : "KM/H", m.panelLeft + 82*u, m.h - 62*u, 9.2f*u, 0, true, 0.78f, 0.85f, 0.94f, 0.82f, false);

    char vCs[12], vMr[12], vTl[12], vBc[12], vEq[12], vTp[12];
    char rC = g_app.leverVal[0] == 2 ? 'F' : (g_app.leverVal[0] == 1 ? 'N' : 'R');
    std::snprintf(vCs, sizeof(vCs), "%c-%d", rC, g_app.leverVal[1]);
    std::snprintf(vMr, sizeof(vMr), "%d", (int)std::round(g_app.mrPsi));
    std::snprintf(vTl, sizeof(vTl), "%d", (int)std::round(g_app.loadVal));
    std::snprintf(vBc, sizeof(vBc), "%d", (int)std::round(g_app.bcPsi));
    std::snprintf(vEq, sizeof(vEq), "%d", (int)std::round(g_app.eqPsi));
    std::snprintf(vTp, sizeof(vTp), "%d", (int)std::round(g_app.tpPsi));
    const char* gl[3][2] = {{"CS","MR"},{"TL","BC"},{"EQ","TP"}};
    const char* gv[3][2] = {{vCs,vMr},{vTl,vBc},{vEq,vTp}};
    float bw = 72*u, bh = 15.5f*u, gap = 4*u;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 2; ++c) {
        float bx = m.panelLeft + c * (bw + gap), by = m.h - 54*u + r * (bh + 3*u);
        uiRRect(bx, by, bw, bh, 4*u, 0.06f, 0.08f, 0.12f, 0.74f);
        uiRRect(bx, by, bw, bh, 4*u, 0.82f, 0.88f, 0.96f, 0.24f, 0.9f*u);
        uiText(gl[r][c], bx + 6*u, by + bh*0.5f, 8.8f*u, 0, true, 0.70f, 0.80f, 0.92f, 0.86f, false);
        uiText(gv[r][c], bx + bw - 6*u, by + bh*0.5f, 9.6f*u, 2, true, 1, 1, 1, 0.98f, false);
    }

    // Spaced circular action buttons above levers (zero overlap)
    const char* bTags[5] = {"LMP","KLK","RST","EMG","CAM"};
    for (int i = 0; i < 5; ++i) {
        float cx = slotCx(m, i);
        float br = 0.08f, bg = 0.10f, bb = 0.14f, ba = 0.72f;
        if (i == 0 && g_app.headlightOn) { br = 0.82f; bg = 0.62f; bb = 0.14f; ba = 0.92f; }
        else if (i == 1 && g_app.hornFlash > 0) { br = 0.18f; bg = 0.56f; bb = 0.92f; ba = 0.94f; }
        else if (i == 3 && g_app.leverVal[3] == 4) { br = 0.88f; bg = 0.20f; bb = 0.18f; ba = 0.96f; }
        uiCircle(cx, m.iconY, 12*u, br, bg, bb, ba);
        uiCircle(cx, m.iconY, 12*u, 0.9f, 0.94f, 1.0f, 0.30f, 1.0f*u);
        uiText(bTags[i], cx, m.iconY, 7.6f*u, 1, true, 1, 1, 1, 0.98f, false);
    }

    const int maxV[5] = {2,8,8,4,20}; const bool inv[5] = {false,false,false,true,false};
    const char* trnN[5] = {"REL","LAP","INI","APP","EMG"};
    float span = m.trackBot - m.trackTop;
    for (int i = 0; i < 5; ++i) {
        float cx = slotCx(m, i); char vs[12];
        if (i == 0) std::snprintf(vs, sizeof(vs), "%s", g_app.leverVal[0]==2?"FWD":(g_app.leverVal[0]==1?"N":"REV"));
        else if (i == 1) std::snprintf(vs, sizeof(vs), "%d", g_app.leverVal[1]);
        else if (i == 2) { if (g_app.leverVal[2]==0) std::snprintf(vs,sizeof(vs),"OFF"); else std::snprintf(vs,sizeof(vs),"D%d",g_app.leverVal[2]); }
        else if (i == 3) std::snprintf(vs, sizeof(vs), "%s", trnN[g_app.leverVal[3]]);
        else std::snprintf(vs, sizeof(vs), "%d%%", g_app.leverVal[4] * 5);
        bool emR = (i == 3 && g_app.leverVal[3] == 4);
        uiText(vs, cx, m.trackTop - 13*u, 9.6f*u, 1, true, 1.0f, emR?0.36f:1.0f, emR?0.36f:1.0f, 0.98f);
        uiRRect(cx - 2.6f*u, m.trackTop, 5.2f*u, span, 2.6f*u, 0.08f, 0.10f, 0.14f, 0.72f);

        float ratio = g_app.leverVal[i] / (float)maxV[i];
        float hy = inv[i] ? (m.trackTop + ratio * span) : (m.trackBot - ratio * span);
        float fr = i==1?0.26f:(i==2?1.0f:(i==3?0.92f:0.84f)), fg = i==1?0.74f:(i==2?0.72f:(i==3?0.22f:0.88f)), fb = i==1?0.98f:(i==2?0.26f:(i==3?0.20f:0.92f));
        if (inv[i]) uiRRect(cx - 2.2f*u, m.trackTop, 4.4f*u, std::max(1.0f, hy - m.trackTop), 2.2f*u, fr, fg, fb, 0.88f);
        else uiRRect(cx - 2.2f*u, hy, 4.4f*u, std::max(1.0f, m.trackBot - hy), 2.2f*u, fr, fg, fb, 0.88f);
        int ticks = (i == 4) ? 4 : maxV[i];
        for (int t = 0; t <= ticks; ++t) uiRRect(cx - 7*u, m.trackTop + (t/(float)ticks)*span - 0.6f*u, 14*u, 1.2f*u, 0.5f*u, 1,1,1,0.44f);
        if (i == 3) {
            uiSolidTri(cx - 10*u, hy - 5*u, cx + 10*u, hy - 5*u, cx + 6.5f*u, hy + 6*u, 0.92f, 0.20f, 0.18f, 1);
            uiSolidTri(cx - 10*u, hy - 5*u, cx + 6.5f*u, hy + 6*u, cx - 6.5f*u, hy + 6*u, 0.92f, 0.20f, 0.18f, 1);
        } else {
            uiRRect(cx - 10.5f*u, hy - 4.4f*u, 21*u, 8.8f*u, 3.0f*u, 0.94f, 0.96f, 0.98f, 1);
            uiRRect(cx - 7*u, hy - 0.7f*u, 14*u, 1.4f*u, 0.7f*u, 0.18f, 0.22f, 0.28f, 1);
        }
    }
    float tabL = m.rightEnd - 5*m.slotW, tabW = (5*m.slotW)/4.0f;
    for (int i = 0; i < 4; ++i) {
        bool act = (i == g_app.camMode);
        if (act) uiRRect(tabL + tabW*i + 5*u, m.camY - 9*u, tabW - 10*u, 17*u, 5*u, 0.16f, 0.48f, 0.80f, 0.65f);
        uiText(camNames[i], tabL + tabW*(i+0.5f), m.camY, 8.8f*u, 1, true, act?1.0f:0.86f, act?1.0f:0.90f, act?1.0f:0.94f, act?1.0f:0.62f, false);
    }
    {
        const SwMarker* mks = nullptr; int nm = drvGetSwMarkers(&mks);
        for (int i = 0; i < nm; ++i) {
            float sx = mks[i].u * m.w, sy = mks[i].v * m.h;
            if (sy < 44*u || sy > m.h - 46*u || sx < 44*u || sx > m.w - 44*u) continue;
            if (sx > m.panelLeft - 24*u && sy > m.trackTop - 52*u) continue;
            bool alt = (mks[i].idx & 1) != 0;
            float bw = 86*u, bh = 24*u;
            uiRRect(sx-bw*0.5f, sy-bh*0.5f, bw, bh, 6*u, alt?0.36f:0.06f, alt?0.20f:0.30f, alt?0.04f:0.16f, 0.90f);
            uiRRect(sx-bw*0.5f, sy-bh*0.5f, bw, bh, 6*u, alt?1.0f:0.24f, alt?0.78f:0.98f, alt?0.18f:0.56f, 0.96f, 1.2f*u);
            char sb[24]; if (mks[i].cnt == 2) std::snprintf(sb, sizeof(sb), "#%d %s", mks[i].id, mks[i].idx==0?"LURUS":"BELOK"); else std::snprintf(sb, sizeof(sb), "#%d %d/%d", mks[i].id, mks[i].idx+1, mks[i].cnt);
            uiText(sb, sx, sy, 8.2f*u, 1, true, 1,1,1,1, false);
        }
    }
    {
        char tMsg[80]; float tA = 0.0f; drvGetToast(tMsg, sizeof(tMsg), &tA);
        if (tA > 0.01f && tMsg[0]) {
            float tw = 240*u, th = 24*u, tx = (m.w - tw)*0.5f, ty = 38*u;
            uiRRect(tx, ty, tw, th, 6*u, 0.06f, 0.24f, 0.14f, 0.92f*tA);
            uiRRect(tx, ty, tw, th, 6*u, 0.28f, 0.96f, 0.56f, 0.90f*tA, 1.0f*u);
            uiText(tMsg, m.w*0.5f, ty+th*0.5f, 8.8f*u, 1, true, 0.95f,1.0f,0.96f, tA, false);
        }
    }
    if (g_app.camMode == 3) {
        static const char* kFc[12] = {"L<","^","L>","Y+","<","v",">","Y-","P+","P-","RST","FOC"};
        float x0 = 14*u, y0 = m.h - 150*u, bw = 36*u, bh = 25*u, gp = 4*u;
        uiRRect(x0-4*u, y0-4*u, bw*4+gp*3+8*u, bh*3+gp*2+8*u, 7*u, 0.05f, 0.08f, 0.12f, 0.72f);
        for (int i = 0; i < 12; ++i) {
            int cx = i % 4, cy = i / 4;
            float rx = x0 + cx*(bw+gp), ry = y0 + cy*(bh+gp);
            bool hi = (i==10 || i==11);
            uiRRect(rx, ry, bw, bh, 5*u, hi?0.16f:0.12f, hi?0.36f:0.20f, hi?0.58f:0.30f, 0.90f);
            uiText(kFc[i], rx+bw*0.5f, ry+bh*0.5f, 8.2f*u, 1, true, 1,1,1,1, false);
        }
    }
    if (g_app.loadFade > 0.001f) uiGradV(0, 0, m.w, m.h, 0.04f, 0.06f, 0.09f, g_app.loadFade, g_app.loadFade);
}

Rect svTopRect(const Metrics& m, int i) {
    float u = m.u;
    if (i == 0) return {6*u, 4*u, 46*u, 24*u};
    if (i == 1) return {56*u, 4*u, 44*u, 24*u};
    if (i == 2) return {104*u, 4*u, 42*u, 24*u};
    if (i == 3) return {m.w - 228*u, 4*u, 42*u, 24*u};
    if (i == 4) return {m.w - 182*u, 4*u, 42*u, 24*u};
    if (i == 5) return {m.w - 136*u, 4*u, 48*u, 24*u};
    if (i == 6) return {m.w - 84*u, 4*u, 42*u, 24*u};
    return {m.w - 38*u, 4*u, 32*u, 24*u};
}
Rect svToolRect(const Metrics& m, int i) { float u = m.u; return {10*u, (35.0f + i * 24.0f)*u, 62*u, 22*u}; }
Rect svActRect(const Metrics& m, int i) { float u = m.u; return {m.w - 72*u, (44.0f + i * 38.0f)*u, 60*u, 32*u}; }
Rect svDrawerRect(const Metrics& m) { float u = m.u; float h = std::min(212.0f*u, std::max(176.0f*u, m.h - 148.0f*u)); return {m.w - 210*u, 38*u, 170*u, h}; }
Rect svDrawerTabRect(const Metrics& m, int t) { Rect d = svDrawerRect(m); float u = m.u; return {d.x + 6*u + t * 53*u, d.y + 4*u, 50*u, 18*u}; }
Rect svSideTabRect(const Metrics& m, int t) { float u = m.u; return {m.w - 34*u, (38.0f + t * 32.0f)*u, 28*u, 29*u}; }
Rect svWeselBtnRect(const Metrics& m) { float u = m.u; return {10*u, 181*u, 62*u, 21*u}; }
Rect svPutusBtnRect(const Metrics& m) { float u = m.u; return {10*u, 204*u, 62*u, 20*u}; }
const int kSvToolOrder[6] = {SV_SELECT, SV_TRACK, SV_JUNCTION, SV_SCENERY, SV_OBJ, SV_DELETE};
const char* svToolName(int t) { static const char* kN[6] = {"SELECT","TRACK","SWITCH","SPLINE","DELETE","OBJECT"}; return kN[std::clamp(t,0,5)]; }
const char* svSplineName(int st){static const char* kP[4]={"Jalan Aspal","Pagar Kawat","Tiang Listrik","Peron Beton"};return kP[std::clamp(st,0,3)];}
const char* svStyleName(int st) { static const char* kS[3] = {"Kayu 1067 mm","Beton 1067 mm","LAA 1500V 1067"}; return kS[std::clamp(st,0,2)]; }
bool surveyorRayGround(const Metrics& m, float sx, float sy, float& wx, float& wz) {
    const auto& sv = g_app.sv;
    Vec3 target = {sv.camX, 0.2f, sv.camZ};
    Vec3 camPos = {target.x + sv.dist*std::cos(sv.pitch)*std::sin(sv.yaw), target.y + sv.dist*std::sin(sv.pitch), target.z + sv.dist*std::cos(sv.pitch)*std::cos(sv.yaw)};
    Vec3 fwd = vNorm(vSub(target, camPos)), right = vNorm(vCross(fwd, {0,1,0})), up = vCross(right, fwd);
    float fovRad = 48.0f * (3.14159265f / 180.0f), aspect = m.w / std::max(1.0f, m.h), t = std::tan(fovRad * 0.5f);
    float ndcX = (sx / std::max(1.0f, m.w)) * 2.0f - 1.0f, ndcY = 1.0f - (sy / std::max(1.0f, m.h)) * 2.0f;
    Vec3 dir = vNorm({fwd.x + right.x*(ndcX*aspect*t) + up.x*(ndcY*t), fwd.y + right.y*(ndcX*aspect*t) + up.y*(ndcY*t), fwd.z + right.z*(ndcX*aspect*t) + up.z*(ndcY*t)});
    if (dir.y >= -0.02f) return false;
    float s = -camPos.y / dir.y; if (s <= 0.0f || s > 600.0f) return false;
    wx = camPos.x + dir.x * s; wz = camPos.z + dir.z * s; return true;
}
void surveyorSnapPt(const Metrics& m, float sx, float sy, bool isSp, float& rx, float& rz, float& gx, float& gz, int& hitN, float& pickR) {
    const auto& sv = g_app.sv; if (!surveyorRayGround(m, sx, sy, rx, rz)) { hitN = -2; return; }
    gx = std::clamp(sv.snapGrid ? std::round(rx/5.f)*5.f : rx, -450.f, 450.f);
    gz = std::clamp(sv.snapGrid ? std::round(rz/5.f)*5.f : rz, -450.f, 450.f);
    pickR = std::clamp(sv.dist * 0.065f, 3.f, 10.5f); hitN = svNNear(isSp ? sv.spNodes : sv.nodes, rx, rz, pickR);
}
void surveyorDragBegin(const Metrics& m, float sx, float sy) {
    auto& sv = g_app.sv; svEnsureStarter(sv); bool isSp = (sv.tool == SV_SCENERY);
    float rx=0,rz=0,gx=0,gz=0,pr=0; int hit=-1; surveyorSnapPt(m, sx, sy, isSp, rx, rz, gx, gz, hit, pr);
    if (hit == -2) { std::snprintf(sv.status, sizeof(sv.status), "Arahkan ke tanah / zoom dekat"); return; }
    const auto& ns = isSp ? sv.spNodes : sv.nodes;
    sv.dragging=true; sv.dragIsSpline=isSp; sv.dragStartNode=hit; sv.dragEndNode=-1;
    if (hit >= 0) { int i=svNFind(ns,hit); sv.dragX0=ns[i].x; sv.dragZ0=ns[i].z; } else { sv.dragX0=gx; sv.dragZ0=gz; }
    sv.dragX1=sv.dragX0; sv.dragZ1=sv.dragZ0; sv.hasCursor=true; sv.cursorX=sv.dragX0; sv.cursorZ=sv.dragZ0;
    std::snprintf(sv.status,sizeof(sv.status),isSp?"Seret tarik %s":"Seret tarik rel (%s)",isSp?svSplineName(sv.splineStyle):svStyleName(sv.trackStyle));
}
void surveyorDragMove(const Metrics& m, float sx, float sy) {
    auto& sv = g_app.sv; if (!sv.dragging) return; bool isSp = sv.dragIsSpline;
    float rx=0,rz=0,gx=0,gz=0,pr=0; int hit=-1; surveyorSnapPt(m, sx, sy, isSp, rx, rz, gx, gz, hit, pr); if (hit == -2) return;
    const auto& ns = isSp ? sv.spNodes : sv.nodes; sv.dragEndNode = hit;
    if (hit >= 0) { int i=svNFind(ns,hit); sv.dragX1=ns[i].x; sv.dragZ1=ns[i].z; } else { sv.dragX1=gx; sv.dragZ1=gz; }
    sv.cursorX=sv.dragX1; sv.cursorZ=sv.dragZ1; float L=std::hypot(sv.dragX1-sv.dragX0,sv.dragZ1-sv.dragZ0);
    std::snprintf(sv.status,sizeof(sv.status),"%s %.0fm%s",isSp?svSplineName(sv.splineStyle):"Tarik Rel",L,hit>=0?" [SNAP]":"");
}
void surveyorDragEnd_orig() {
    auto& sv = g_app.sv; if (!sv.dragging) return; sv.dragging = false;
    bool isSp=sv.dragIsSpline; auto& ns=isSp?sv.spNodes:sv.nodes; auto& ss=isSp?sv.spSegs:sv.segs;
    int& nxt=isSp?sv.spNextId:sv.nextId; int& sn=isSp?sv.spSelNode:sv.selNode; int& sg=isSp?sv.spSelSeg:sv.selSeg;
    float L = std::hypot(sv.dragX1 - sv.dragX0, sv.dragZ1 - sv.dragZ0);
    if (L < 2.5f) { if(sv.dragStartNode>=0){sn=sv.dragStartNode;sg=-1;std::snprintf(sv.status,sizeof(sv.status),"%s #%d aktif",isSp?"Spline":"Node",sn);} else std::snprintf(sv.status,sizeof(sv.status),"Batal (<2.5m) - tahan & geser lebih jauh"); return; }
    svPushUndo(sv);
    int aId=sv.dragStartNode; if(aId<0){aId=nxt++;ns.push_back({aId,sv.dragX0,0,sv.dragZ0});}
    int bId=sv.dragEndNode; if(bId<0){bId=nxt++;ns.push_back({bId,sv.dragX1,0,sv.dragZ1});}
    if (aId!=bId && !svNSegEx(ss,aId,bId)) ss.push_back({aId,bId,isSp?sv.splineStyle:sv.trackStyle});
    sn=bId; sg=-1; sv.dirty=true; int dA=svNDeg(ss,aId), dB=svNDeg(ss,bId);
    std::snprintf(sv.status,sizeof(sv.status),"%s #%d->#%d (%.0fm)%s",isSp?"Spline":"Rel",aId,bId,L,(!isSp&&(dA>=3||dB>=3))?" [WESEL]":"");
}
void surveyorDragEnd() {
    auto& sv = g_app.sv; int pt = sv.tool; size_t oldS = sv.segs.size();
    surveyorDragEnd_orig();
    if (pt == SV_TRACK && sv.segs.size() > oldS) {
        int na = sv.segs.back().a, nb = sv.segs.back().b;
        bool j1 = svAutoJunctionize(sv, nb, 2.0f);
        bool j2 = svAutoJunctionize(sv, na, 2.0f);
        int w = -1;
        if (svNDeg(sv.segs, nb) >= 3) w = nb;
        else if (svNDeg(sv.segs, na) >= 3) w = na;
        if (w >= 0 && (j1 || j2 || svNDeg(sv.segs, w) >= 3))
            std::snprintf(sv.status, sizeof(sv.status), "WESEL otomatis di Node #%d (%d jalur)", w, svNDeg(sv.segs, w));
    }
}
void surveyorHandleTap(const Metrics& m, float sx, float sy) {
    auto& sv = g_app.sv; svEnsureStarter(sv); float rx=0,rz=0,gx=0,gz=0,pr=0; int hit=-1;
    surveyorSnapPt(m, sx, sy, false, rx, rz, gx, gz, hit, pr); if (hit == -2) return;
    int hSp=svNNear(sv.spNodes,rx,rz,pr), hObj=svONear(sv.objs,rx,rz,std::max(pr,4.5f)), sTr=svSNear(sv.nodes,sv.segs,rx,rz,pr*0.9f), sSp=svSNear(sv.spNodes,sv.spSegs,rx,rz,pr*0.9f);
    if (sv.tool == SV_SELECT) {
        if(hit>=0){int i=svNFind(sv.nodes,hit),d=svNDeg(sv.segs,hit);sv.selNode=hit;sv.selSeg=sv.spSelNode=sv.spSelSeg=sv.selObj=-1;sv.cursorX=sv.nodes[i].x;sv.cursorZ=sv.nodes[i].z;sv.hasCursor=true;std::snprintf(sv.status,sizeof(sv.status),"Node #%d | %d jalur%s",hit,d,d>=3?" [WESEL]":"");return;}
        if(hSp>=0){int i=svNFind(sv.spNodes,hSp);sv.spSelNode=hSp;sv.selNode=sv.selSeg=sv.spSelSeg=sv.selObj=-1;sv.cursorX=sv.spNodes[i].x;sv.cursorZ=sv.spNodes[i].z;sv.hasCursor=true;std::snprintf(sv.status,sizeof(sv.status),"Node spline #%d",hSp);return;}
        if(hObj>=0){int oi=svOFind(sv.objs,hObj);sv.selObj=hObj;sv.selNode=sv.selSeg=sv.spSelNode=sv.spSelSeg=-1;sv.cursorX=sv.objs[oi].x;sv.cursorZ=sv.objs[oi].z;sv.hasCursor=true;int dg=((int)std::round(sv.objs[oi].yaw*180.0f/3.14159265f)%360+360)%360;std::snprintf(sv.status,sizeof(sv.status),"Obj #%d %s (%d deg)",hObj,sv.objs[oi].name.c_str(),dg);return;}
        if(sTr>=0){sv.selSeg=sTr;sv.selNode=sv.spSelNode=sv.spSelSeg=sv.selObj=-1;sv.cursorX=gx;sv.cursorZ=gz;sv.hasCursor=true;std::snprintf(sv.status,sizeof(sv.status),"Rel #%d->#%d | %s",sv.segs[sTr].a,sv.segs[sTr].b,svStyleName(sv.segs[sTr].style));return;}
        if(sSp>=0){sv.spSelSeg=sSp;sv.selNode=sv.selSeg=sv.spSelNode=sv.selObj=-1;sv.cursorX=gx;sv.cursorZ=gz;sv.hasCursor=true;std::snprintf(sv.status,sizeof(sv.status),"Spline %s",svSplineName(sv.spSegs[sSp].style));return;}
        sv.selNode=sv.selSeg=sv.spSelNode=sv.spSelSeg=sv.selObj=-1;sv.cursorX=gx;sv.cursorZ=gz;sv.hasCursor=true;std::snprintf(sv.status,sizeof(sv.status),"Cursor (%.0f, %.0f) m",gx,gz);return;
    }
    if (sv.tool == SV_JUNCTION) {
        if(hit>=0){int i=svNFind(sv.nodes,hit),d=svNDeg(sv.segs,hit);sv.selNode=hit;sv.selSeg=-1;sv.cursorX=sv.nodes[i].x;sv.cursorZ=sv.nodes[i].z;sv.hasCursor=true;
            if(d>=3){svPushUndo(sv);int eff=0,cnt=0,nb=-1;svFlipSwitchSmart(hit,&eff,&cnt,&nb);sv.dirty=true;
                if(cnt==2)std::snprintf(sv.status,sizeof(sv.status),"WESEL #%d -> %s (#%d)",hit,eff==0?"LURUS":"BELOK",nb);
                else std::snprintf(sv.status,sizeof(sv.status),"WESEL #%d -> %d/%d (#%d)",hit,eff+1,cnt,nb);}
            else std::snprintf(sv.status,sizeof(sv.status),"Node #%d (%d jalur)",hit,d);}
        else std::snprintf(sv.status,sizeof(sv.status),"Tap lingkaran hijau / badge wesel"); return;
    }
    if (sv.tool == SV_DELETE) {
        if(hit>=0){svPushUndo(sv);svDeleteNode(sv,hit);std::snprintf(sv.status,sizeof(sv.status),"Node rel #%d dihapus",hit);return;}
        if(hSp>=0){svPushUndo(sv);svDelN(sv.spNodes,sv.spSegs,hSp);sv.spSelNode=sv.spSelSeg=-1;sv.dirty=true;std::snprintf(sv.status,sizeof(sv.status),"Node spline #%d dihapus",hSp);return;}
        if(hObj>=0){svPushUndo(sv);svDeleteObj(sv,hObj);std::snprintf(sv.status,sizeof(sv.status),"Objek #%d dihapus",hObj);return;}
        if(sTr>=0){svPushUndo(sv);svDeleteSegIdx(sv,sTr);std::snprintf(sv.status,sizeof(sv.status),"Segmen rel dihapus");return;}
        if(sSp>=0){svPushUndo(sv);sv.spSegs.erase(sv.spSegs.begin()+sSp);sv.spSelSeg=-1;sv.dirty=true;std::snprintf(sv.status,sizeof(sv.status),"Segmen spline dihapus");return;}
        std::snprintf(sv.status,sizeof(sv.status),"Tap lingkaran node / badan rel atau spline"); return;
    }
    if (sv.tool == SV_OBJ) {
        int hitO = svONear(sv.objs, rx, rz, std::clamp(sv.dist*0.04f,2.8f,5.5f));
        if (hitO >= 0) {
            int oi = svOFind(sv.objs, hitO);
            sv.selObj = hitO; sv.selNode = sv.selSeg = sv.spSelNode = sv.spSelSeg = -1;
            sv.cursorX = sv.objs[oi].x; sv.cursorZ = sv.objs[oi].z; sv.hasCursor = true;
            std::snprintf(sv.status, sizeof(sv.status), "Pilih #%d %s (PUTAR/HPS di tab OBJ)", hitO, sv.objs[oi].name.c_str());
            return;
        }
        const auto& assets = sceneryGetAssets();
        if (assets.empty()) { std::snprintf(sv.status, sizeof(sv.status), "Folder /sdcard/TrainSim64/scenery kosong"); return; }
        int ai = std::clamp(sv.objIdx, 0, (int)assets.size() - 1);
        svPushUndo(sv);
        SvObj ob{sv.objNextId++, assets[ai].name, gx, 0.0f, gz, sv.objYaw, 1.0f};
        sv.objs.push_back(ob);
        sv.selObj = ob.id; sv.selNode = sv.selSeg = sv.spSelNode = sv.spSelSeg = -1;
        sv.cursorX = gx; sv.cursorZ = gz; sv.hasCursor = true; sv.dirty = true;
        std::snprintf(sv.status, sizeof(sv.status), "Taruh: %s #%d", ob.name.c_str(), ob.id);
        return;
    }
}
Rect svJoyRect(const Metrics& m){ float u=m.u; return {12*u, m.h-104*u, 70*u, 70*u}; }
Rect svCamBtnRect(const Metrics& m, int i) { float u = m.u; return {m.w - 70*u + (i&1)*32*u, m.h - 102*u + (i>>1)*24*u, 28*u, 21*u}; }
void svCamTick() {
    auto& sv = g_app.sv;
    double now=(double)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()*1e-6;
    float dt=(g_svLastT>0.0)?(float)std::clamp(now-g_svLastT,0.0,0.05):0.016f; g_svLastT=now;
    if (g_camPadPid!=-1 && (std::abs(g_camPadDx)>0.05f || std::abs(g_camPadDy)>0.05f)) {
        float sp=sv.dist*1.20f*dt, cy=std::cos(sv.yaw), sy=std::sin(sv.yaw);
        sv.camX=std::clamp(sv.camX+(g_camPadDx*cy+g_camPadDy*sy)*sp,-450.f,450.f);
        sv.camZ=std::clamp(sv.camZ+(-g_camPadDx*sy+g_camPadDy*cy)*sp,-450.f,450.f);
    }
    if (g_camBtnPid!=-1 && g_camBtnIdx>=0) {
        if (g_camBtnIdx==0) sv.yaw+=1.50f*dt;
        else if (g_camBtnIdx==1) sv.yaw-=1.50f*dt;
        else if (g_camBtnIdx==2) sv.pitch=std::clamp(sv.pitch+0.95f*dt,0.14f,1.48f);
        else if (g_camBtnIdx==3) sv.pitch=std::clamp(sv.pitch-0.95f*dt,0.14f,1.48f);
        else if (g_camBtnIdx==4) sv.dist=std::clamp(sv.dist*(1.f-1.15f*dt),12.f,220.f);
        else if (g_camBtnIdx==5) sv.dist=std::clamp(sv.dist*(1.f+1.15f*dt),12.f,220.f);
    }
}
void svJoyUpdate(const Metrics& m, float x, float y) {
    Rect r = svJoyRect(m); float cx = r.x+r.w*0.5f, cy = r.y+r.h*0.5f, rad = r.w*0.38f;
    float dx = (x-cx)/rad, dy = (y-cy)/rad, L = std::hypot(dx, dy);
    if (L > 1.f) { dx /= L; dy /= L; }
    g_camPadDx = dx; g_camPadDy = dy;
}
void drawSvCamControls(const Metrics& m) {
    float u = m.u; Rect j = svJoyRect(m); bool jOn = (g_camPadPid != -1);
    uiRRect(j.x, j.y, j.w, j.h, j.w*0.5f, 0.08f, 0.12f, 0.16f, jOn?0.88f:0.68f);
    uiRRect(j.x+j.w*0.5f-0.8f*u, j.y+10*u, 1.6f*u, j.h-20*u, 1*u, 0.5f, 0.7f, 0.85f, 0.25f);
    uiRRect(j.x+10*u, j.y+j.h*0.5f-0.8f*u, j.w-20*u, 1.6f*u, 1*u, 0.5f, 0.7f, 0.85f, 0.25f);
    float kx = j.x+j.w*0.5f+g_camPadDx*j.w*0.30f, ky = j.y+j.h*0.5f+g_camPadDy*j.h*0.30f;
    uiRRect(kx-13*u, ky-13*u, 26*u, 26*u, 13*u, jOn?0.24f:0.18f, jOn?0.80f:0.56f, jOn?1.f:0.78f, 0.94f);
    uiText("GESER", j.x+j.w*0.5f, j.y-7*u, 6.8f*u, 1, true, 0.84f, 0.94f, 1.f, 0.88f, false);
    static const char* kLB[6] = {"<", ">", "^", "v", "+", "-"};
    for (int i = 0; i < 6; ++i) {
        Rect b = svCamBtnRect(m, i); bool on = (g_camBtnPid != -1 && g_camBtnIdx == i);
        uiRRect(b.x, b.y, b.w, b.h, 5*u, on?0.18f:0.09f, on?0.62f:0.14f, on?0.86f:0.19f, on?0.96f:0.78f);
        uiText(kLB[i], b.x+b.w*0.5f, b.y+b.h*0.5f, 10.5f*u, 1, true, 1, 1, 1, 0.96f, false);
    }
}
void drawSurveyor(const Metrics& m) {
    svCamTick(); drawSvCamControls(m);
    svEnsureRouteLoaded(g_app.sv, std::clamp(g_app.selectedRoute, 0, kRouteCount - 1));
    float u = m.u; const auto& sv = g_app.sv;
    {
        const SwMarker* mks = nullptr; int nm = drvGetSwMarkers(&mks);
        for (int i = 0; i < nm; ++i) {
            float bsx = mks[i].u * m.w, bsy = mks[i].v * m.h;
            if (bsy < 46*u || bsy > m.h - 46*u || bsx < 84*u || bsx > m.w - 46*u) continue;
            if (sv.drawerOpen) { Rect dr = svDrawerRect(m); if (bsx > dr.x - 42*u && bsx < dr.x + dr.w + 8*u && bsy > dr.y - 12*u && bsy < dr.y + dr.h + 12*u) continue; }
            if (inRect(svJoyRect(m), bsx, bsy)) continue;
            bool alt = (mks[i].idx & 1) != 0;
            float bw_ = 84*u, bh_ = 22*u;
            uiRRect(bsx-bw_*0.5f, bsy-bh_*0.5f, bw_, bh_, 6*u, alt?0.38f:0.06f, alt?0.20f:0.30f, alt?0.04f:0.16f, 0.90f);
            uiRRect(bsx-bw_*0.5f, bsy-bh_*0.5f, bw_, bh_, 6*u, alt?1.0f:0.24f, alt?0.78f:0.98f, alt?0.18f:0.56f, 0.96f, 1.1f*u);
            char sb[24];
            if (mks[i].cnt == 2) std::snprintf(sb, sizeof(sb), "#%d %s", mks[i].id, mks[i].idx==0?"LURUS":"BELOK");
            else std::snprintf(sb, sizeof(sb), "#%d %d/%d", mks[i].id, mks[i].idx+1, mks[i].cnt);
            uiText(sb, bsx, bsy, 7.6f*u, 1, true, 1,1,1,1, false);
        }
    }
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    int nW = svCountJunctions(sv);

    // Top bar metallic ala Trainz
    uiGradV(0, 0, m.w, 32*u, 0.05f, 0.08f, 0.12f, 0.92f, 0.84f);
    uiRRect(0, 31*u, m.w, 1.2f*u, 0, 0.24f, 0.60f, 0.92f, 0.65f);
    auto topBtn = [&](const Rect& r, const char* lbl, bool act, float ar, float ag, float ab, bool dim = false) {
        uiRRect(r.x, r.y, r.w, r.h, 5*u, act?ar:0.10f, act?ag:0.14f, act?ab:0.20f, act?0.96f:(dim?0.56f:0.86f));
        uiRRect(r.x, r.y, r.w, r.h, 5*u, act?0.90f:0.68f, act?0.96f:0.78f, act?1.0f:0.90f, act?0.65f:0.24f, 1.0f*u);
        uiText(lbl, r.x+r.w*0.5f, r.y+r.h*0.5f, 8.0f*u, 1, true, dim?0.62f:0.97f, dim?0.68f:0.98f, dim?0.74f:1.0f, 1.0f, false);
    };
    topBtn(svTopRect(m,0), "MENU", false, 0,0,0);
    topBtn(svTopRect(m,1), "UNDO", !sv.undoStack.empty(), 0.14f,0.40f,0.68f, sv.undoStack.empty());
    topBtn(svTopRect(m,2), "SAVE", sv.dirty, 0.16f,0.56f,0.34f);
    float bL = 152*u, bR = m.w - 234*u, bW = bR - bL;
    if (bW > 64*u) {
        uiRRect(bL, 4*u, bW, 24*u, 5*u, 0.04f, 0.06f, 0.09f, 0.78f);
        uiRRect(bL, 4*u, bW, 24*u, 5*u, 0.24f, 0.76f, 0.96f, 0.30f, 0.9f*u);
        std::string rn = std::string(rt.name) + (sv.dirty ? " *" : "");
        if (rn.size() > 26) rn = rn.substr(0, 24) + "..";
        if (bW > 140*u) {
            static const char* kSvHint[6] = {
                "SELECT: Tap node/objek u/ pilih & atur",
                "TRACK: Tarik di tanah/node u/ pasang rel",
                "SWITCH: Tap wesel (3+ rel) u/ balik arah",
                "SPLINE: Tarik di tanah u/ jalan/pagar/peron",
                "DELETE: Tap node/rel/objek u/ hapus",
                "OBJECT: Tap tanah u/ taruh aset N3V"
            };
            uiText(rn.c_str(), bL + bW*0.5f, 11.2f*u, 7.6f*u, 1, true, 0.92f, 0.96f, 1.0f, 0.98f, false);
            uiText(kSvHint[std::clamp(sv.tool,0,5)], bL + bW*0.5f, 21.4f*u, 5.4f*u, 1, false, 0.62f, 0.86f, 0.98f, 0.92f, false);
        } else {
            uiText(rn.c_str(), bL + bW*0.5f, 16*u, 8.2f*u, 1, true, 0.88f, 0.94f, 1.0f, 0.96f, false);
        }
    }
    topBtn(svTopRect(m,3), sv.showGrid?"GRID*":"GRID", sv.showGrid, 0.14f,0.50f,0.36f);
    topBtn(svTopRect(m,4), sv.snapGrid?"SNAP*":"SNAP", sv.snapGrid, 0.14f,0.44f,0.62f);
    topBtn(svTopRect(m,5), sv.camOrbit?"1J:ORB":"1J:PAN", sv.camOrbit, 0.66f,0.42f,0.14f);
    topBtn(svTopRect(m,6), "RESET", false, 0,0,0);
    topBtn(svTopRect(m,7), "OPT", false, 0,0,0);

    // Left quick tools + WESEL + PUTUS
    static const float kTC[6][3] = {{0.18f,0.50f,0.88f},{0.78f,0.56f,0.14f},{0.15f,0.62f,0.38f},{0.14f,0.56f,0.72f},{0.62f,0.32f,0.84f},{0.78f,0.22f,0.22f}};
    static const char* kTSub[6] = {"Pilih/Ubah","Tarik Rel","Flip Wesel","Jln/Peron","Aset N3V","Hapus Item"};
    for (int i = 0; i < 6; ++i) { int ti = kSvToolOrder[i]; Rect r = svToolRect(m, i); bool sel = (sv.tool == ti);
        uiRRect(r.x, r.y, r.w, r.h, 6*u, sel?kTC[i][0]:0.07f, sel?kTC[i][1]:0.10f, sel?kTC[i][2]:0.14f, sel?0.95f:0.86f);
        uiRRect(r.x, r.y + 3.0f*u, 3.0f*u, r.h - 6*u, 1.5f*u, kTC[i][0], kTC[i][1], kTC[i][2], sel?1.0f:0.80f);
        uiRRect(r.x, r.y, r.w, r.h, 6*u, sel?0.92f:0.68f, sel?0.96f:0.78f, sel?1.0f:0.90f, sel?0.70f:0.20f, 0.9f*u);
        uiText(svToolName(ti), r.x+r.w*0.5f+2*u, r.y+8.2f*u, 6.8f*u, 1, true, 1,1,1,1, false);
        uiText(kTSub[i], r.x+r.w*0.5f+2*u, r.y+17.2f*u, 5.7f*u, 1, false, 0.84f,0.90f,0.96f, sel?0.95f:0.70f, false);
    }
    Rect wb = svWeselBtnRect(m);
    uiRRect(wb.x + 4*u, wb.y - 2.6f*u, wb.w - 8*u, 1.0f*u, 0.5f*u, 0.52f, 0.66f, 0.82f, 0.35f);
    bool swSel = (sv.selNode >= 0 && svNDeg(sv.segs, sv.selNode) >= 3);
    uiRRect(wb.x, wb.y, wb.w, wb.h, 6*u, swSel?0.16f:(nW>0?0.11f:0.07f), swSel?0.68f:(nW>0?0.40f:0.10f), swSel?0.40f:(nW>0?0.26f:0.14f), 0.94f);
    uiRRect(wb.x, wb.y, wb.w, wb.h, 6*u, nW>0?0.34f:0.62f, nW>0?0.92f:0.70f, nW>0?0.58f:0.80f, nW>0?0.78f:0.25f, 1.0f*u);
    char wLbl[24]; if (nW > 0) std::snprintf(wLbl, sizeof(wLbl), "FLIP (%d)", nW); else std::snprintf(wLbl, sizeof(wLbl), "FLIP SW");
    uiText(wLbl, wb.x+wb.w*0.5f, wb.y+wb.h*0.5f, 7.6f*u, 1, true, nW>0?0.98f:0.68f, 1.0f, nW>0?0.96f:0.74f, 1.0f, false);

    Rect pb = svPutusBtnRect(m);
    bool hasAny = (sv.selNode>=0 || sv.selSeg>=0 || sv.spSelNode>=0 || sv.spSelSeg>=0 || sv.selObj>=0);
    uiRRect(pb.x, pb.y, pb.w, pb.h, 6*u, hasAny?0.58f:0.07f, hasAny?0.36f:0.10f, hasAny?0.12f:0.14f, hasAny?0.92f:0.68f);
    uiRRect(pb.x, pb.y, pb.w, pb.h, 6*u, hasAny?0.96f:0.62f, hasAny?0.74f:0.70f, hasAny?0.34f:0.80f, hasAny?0.65f:0.22f, 0.9f*u);
    uiText("UNLINK", pb.x+pb.w*0.5f, pb.y+pb.h*0.5f, 7.2f*u, 1, true, hasAny?1.0f:0.64f, hasAny?0.98f:0.70f, hasAny?0.92f:0.76f, 1.0f, false);

    // Right vertical collapsible tab rail (Trainz-style)
    const char* sLbl[5] = {"TRK", "SPL", "OBJ", "TRN", sv.drawerOpen ? ">>" : "<<"};
    const float sCol[5][3] = {{0.82f,0.58f,0.14f},{0.14f,0.60f,0.78f},{0.62f,0.32f,0.84f},{0.24f,0.56f,0.92f},{0.22f,0.30f,0.40f}};
    for (int t = 0; t < 5; ++t) {
        Rect tr = svSideTabRect(m, t);
        bool act = (t < 4 && sv.drawerOpen && sv.drawerTab == t);
        uiRRect(tr.x, tr.y, tr.w, tr.h, 6*u, act?sCol[t][0]:0.07f, act?sCol[t][1]:0.10f, act?sCol[t][2]:0.14f, act?0.96f:0.86f);
        uiRRect(tr.x, tr.y, tr.w, tr.h, 6*u, act?0.95f:0.62f, act?0.98f:0.74f, act?1.0f:0.88f, act?0.78f:0.28f, 1.0f*u);
        if (t < 4) uiRRect(tr.x + 1.5f*u, tr.y + 4*u, 2.4f*u, tr.h - 8*u, 1.2f*u, sCol[t][0], sCol[t][1], sCol[t][2], act?1.0f:0.80f);
        uiText(sLbl[t], tr.x+tr.w*0.5f+1*u, tr.y+tr.h*0.5f, t==4?9.5f*u:7.2f*u, 1, true, 1,1,1,1, false);
    }

    // Floating Trainz Inspector Panel
    if (sv.drawerOpen) {
        Rect d = svDrawerRect(m);
        int tab = std::clamp(sv.drawerTab, 0, 3);
        uiRRect(d.x, d.y, d.w, d.h, 8*u, 0.06f, 0.09f, 0.14f, 0.93f);
        uiRRect(d.x, d.y, d.w, d.h, 8*u, sCol[tab][0], sCol[tab][1], sCol[tab][2], 0.56f, 1.1f*u);
        // Header strip
        uiRRect(d.x+1*u, d.y+1*u, d.w-2*u, 20*u, 7*u, 0.09f, 0.14f, 0.21f, 0.96f);
        uiRRect(d.x+6*u, d.y+21*u, d.w-12*u, 1.2f*u, 0, sCol[tab][0], sCol[tab][1], sCol[tab][2], 0.85f);
        const char* hdrT[4] = {"TRACK  -  LAY & SWITCH", "SPLINES  -  SCENERY", "OBJECTS  -  N3V ASSETS", "TRAINS  -  CONSIST/MOD"};
        uiText(hdrT[tab], d.x+9*u, d.y+11*u, 7.2f*u, 0, true, 0.95f,0.97f,1.0f,1.0f, false);
        uiText("x", d.x+d.w-12*u, d.y+11*u, 9.5f*u, 1, true, 0.82f,0.88f,0.96f,0.88f, false);

        // Inset asset list box
        uiRRect(d.x+6*u, d.y+25*u, d.w-12*u, 99*u, 5*u, 0.03f, 0.05f, 0.08f, 0.90f);
        uiRRect(d.x+6*u, d.y+25*u, d.w-12*u, 99*u, 5*u, 0.45f, 0.62f, 0.82f, 0.22f, 0.8f*u);

        float ay = d.y + d.h - 30*u;
        float py = d.y + 128*u, ph = std::max(28.0f*u, ay - py - 4*u);
        uiRRect(d.x+6*u, py, d.w-12*u, ph, 5*u, 0.05f, 0.09f, 0.14f, 0.88f);
        uiRRect(d.x+6*u, py, d.w-12*u, ph, 5*u, 0.26f, 0.56f, 0.88f, 0.30f, 0.8f*u);

        if (tab == 0) {
            for (int i = 0; i < 3; ++i) {
                Rect r = {d.x+10*u, d.y+29*u+i*31*u, d.w-20*u, 27*u}; bool sel = (sv.trackStyle == i);
                uiRRect(r.x, r.y, r.w, r.h, 4*u, sel?0.74f:0.10f, sel?0.52f:0.14f, sel?0.12f:0.19f, sel?0.95f:0.86f);
                uiText(svStyleName(i), r.x+8*u, r.y+r.h*0.5f, 8.0f*u, 0, true, 1,1,1,1, false);
            }
            char s1[28], s2[28], s3[28];
            std::snprintf(s1, sizeof(s1), "Node   : %zu", sv.nodes.size());
            std::snprintf(s2, sizeof(s2), "Segmen : %zu", sv.segs.size());
            std::snprintf(s3, sizeof(s3), "Wesel  : %d", nW);
            uiText(s1, d.x+12*u, py+ph*0.24f, 7.2f*u, 0, false, 0.88f,0.93f,0.98f,0.95f, false);
            uiText(s2, d.x+12*u, py+ph*0.51f, 7.2f*u, 0, false, 0.88f,0.93f,0.98f,0.95f, false);
            uiText(s3, d.x+12*u, py+ph*0.78f, 7.4f*u, 0, true, 0.34f,0.94f,0.60f,0.98f, false);
            // Mini junction preview diagram
            float ix = d.x + d.w - 46*u, iy = py + 5*u, iw = 36*u, ih = ph - 10*u, my = iy + ih*0.60f;
            uiRRect(ix, iy, iw, ih, 4*u, 0.03f, 0.05f, 0.09f, 0.92f);
            uiRRect(ix+4*u, my-1.4f*u, iw-8*u, 2.8f*u, 1*u, 0.72f,0.78f,0.88f,0.90f);
            uiSolidTri(ix+12*u, my-0.8f*u, ix+30*u, iy+5*u, ix+31*u, iy+8*u, 0.30f,0.92f,0.58f,0.92f);
            uiSolidTri(ix+12*u, my-0.8f*u, ix+31*u, iy+8*u, ix+13*u, my+1.4f*u, 0.30f,0.92f,0.58f,0.92f);
            uiCircle(ix+12*u, my, 3.2f*u, nW>0?0.24f:0.46f, nW>0?0.90f:0.54f, nW>0?0.54f:0.62f, 0.96f);
            // Bottom action row: PUTUS | WESEL | HAPUS
            float bw = (d.w - 20*u) / 3.0f;
            uiRRect(d.x+6*u, ay, bw, 24*u, 4*u, 0.16f,0.28f,0.42f,0.94f);
            uiText("PUTUS", d.x+6*u+bw*0.5f, ay+12*u, 7.2f*u, 1, true, 1,1,1,1, false);
            uiRRect(d.x+10*u+bw, ay, bw, 24*u, 4*u, nW>0?0.14f:0.14f, nW>0?0.54f:0.20f, nW>0?0.34f:0.22f, nW>0?0.96f:0.70f);
            uiText("WESEL", d.x+10*u+bw*1.5f, ay+12*u, 7.2f*u, 1, true, 1,1,1,1, false);
            bool hasSel = (sv.selNode>=0 || sv.selSeg>=0);
            uiRRect(d.x+14*u+bw*2, ay, bw, 24*u, 4*u, hasSel?0.68f:0.18f, hasSel?0.20f:0.18f, hasSel?0.20f:0.22f, hasSel?0.95f:0.68f);
            uiText("HAPUS", d.x+14*u+bw*2.5f, ay+12*u, 7.2f*u, 1, true, 1,1,1,1, false);
        } else if (tab == 1) {
            for (int i = 0; i < 4; ++i) {
                Rect r = {d.x+10*u, d.y+28*u+i*23*u, d.w-20*u, 20*u}; bool sel = (sv.splineStyle == i);
                uiRRect(r.x, r.y, r.w, r.h, 4*u, sel?0.12f:0.10f, sel?0.54f:0.14f, sel?0.74f:0.19f, sel?0.95f:0.86f);
                uiText(svSplineName(i), r.x+8*u, r.y+r.h*0.5f, 7.4f*u, 0, true, 1,1,1,1, false);
            }
            char p1[28], p2[28];
            std::snprintf(p1, sizeof(p1), "Node   : %zu", sv.spNodes.size());
            std::snprintf(p2, sizeof(p2), "Segmen : %zu", sv.spSegs.size());
            uiText(p1, d.x+12*u, py+ph*0.33f, 7.4f*u, 0, false, 0.88f,0.93f,0.98f,0.95f, false);
            uiText(p2, d.x+12*u, py+ph*0.68f, 7.4f*u, 0, false, 0.88f,0.93f,0.98f,0.95f, false);
            float bw2 = (d.w - 16*u) * 0.5f;
            uiRRect(d.x+6*u, ay, bw2, 24*u, 4*u, 0.16f,0.28f,0.42f,0.94f);
            uiText("PUTUS", d.x+6*u+bw2*0.5f, ay+12*u, 7.4f*u, 1, true, 1,1,1,1, false);
            bool hasSp = (sv.spSelNode>=0 || sv.spSelSeg>=0);
            uiRRect(d.x+10*u+bw2, ay, bw2, 24*u, 4*u, hasSp?0.68f:0.18f, hasSp?0.20f:0.18f, hasSp?0.20f:0.22f, hasSp?0.95f:0.68f);
            uiText("HAPUS", d.x+10*u+bw2*1.5f, ay+12*u, 7.4f*u, 1, true, 1,1,1,1, false);
                } else if (tab == 2) {
            const auto& assets = sceneryGetAssets();
            int pages = std::max(1, ((int)assets.size()+3)/4), pg = std::clamp(sv.objPage, 0, pages-1);
            for (int j = 0; j < 4; ++j) {
                int ai = pg*4+j; if (ai >= (int)assets.size()) break;
                Rect r = {d.x+10*u, d.y+28*u+j*23*u, d.w-20*u, 20*u};
                bool sel = (sv.objIdx == ai);
                std::string nm = assets[ai].name; if (nm.size() > 21) nm = nm.substr(0,19)+"..";
                uiRRect(r.x, r.y, r.w, r.h, 4*u, sel?0.58f:0.10f, sel?0.28f:0.14f, sel?0.80f:0.19f, 0.92f);
                uiText(nm.c_str(), r.x+7*u, r.y+r.h*0.5f, 7.1f*u, 0, true, 1,1,1,1, false);
            }
            if (assets.empty()) uiText("Folder scenery kosong", d.x+d.w*0.5f, d.y+74*u, 7.2f*u, 1, false, 0.85f,0.72f,0.72f,0.92f, false);
            float showYaw = sv.objYaw;
            if (sv.selObj >= 0) { int oi = svOFind(sv.objs, sv.selObj); if (oi >= 0) showYaw = sv.objs[oi].yaw; }
            int dg = ((int)std::round(showYaw*180.0f/3.14159265f)%360+360)%360;
            char o1[36], o2[36];
            std::snprintf(o1, sizeof(o1), "Aset: %zu | Taruh: %zu", assets.size(), sv.objs.size());
            std::snprintf(o2, sizeof(o2), "Hal %d/%d | Rot %d deg", pg+1, pages, dg);
            uiText(o1, d.x+12*u, py+ph*0.33f, 7.1f*u, 0, true, 0.86f,0.68f,1.0f,0.96f, false);
            uiText(o2, d.x+12*u, py+ph*0.68f, 7.0f*u, 0, false, 0.86f,0.92f,0.98f,0.92f, false);
            uiRRect(d.x+6*u, ay, 20*u, 24*u, 4*u, 0.16f,0.22f,0.30f,0.94f);
            uiRRect(d.x+28*u, ay, 20*u, 24*u, 4*u, 0.16f,0.22f,0.30f,0.94f);
            uiRRect(d.x+50*u, ay, 38*u, 24*u, 4*u, 0.14f,0.38f,0.62f,0.95f);
            uiRRect(d.x+90*u, ay, 42*u, 24*u, 4*u, 0.44f,0.24f,0.66f,0.95f);
            bool hasO = (sv.selObj>=0);
            uiRRect(d.x+134*u, ay, 30*u, 24*u, 4*u, hasO?0.68f:0.18f, hasO?0.20f:0.18f, hasO?0.20f:0.22f, hasO?0.95f:0.68f);
            uiText("<", d.x+16*u, ay+12*u, 8.4f*u, 1, true, 1,1,1,1, false);
            uiText(">", d.x+38*u, ay+12*u, 8.4f*u, 1, true, 1,1,1,1, false);
            uiText("SCAN", d.x+69*u, ay+12*u, 6.2f*u, 1, true, 1,1,1,1, false);
            uiText("PUTAR", d.x+111*u, ay+12*u, 6.2f*u, 1, true, 1,1,1,1, false);
            uiText("HPS", d.x+149*u, ay+12*u, 6.4f*u, 1, true, 1,1,1,1, false);
        } else {
            const auto& mods = trainzGetMods();
            int pages = std::max(1, ((int)mods.size()+3)/4), pg = std::clamp(sv.modPage, 0, pages-1);
            for (int j = 0; j < 4; ++j) {
                int mi = pg*4+j; if (mi >= (int)mods.size()) break;
                Rect r = {d.x+10*u, d.y+28*u+j*23*u, d.w-20*u, 20*u};
                bool sel = (g_app.selectedMod == mi);
                std::string nm = (mods[mi].isLoco ? "[L] " : "[G] ") + mods[mi].name; if (nm.size() > 21) nm = nm.substr(0,19)+"..";
                uiRRect(r.x, r.y, r.w, r.h, 4*u, sel?0.18f:0.10f, sel?0.48f:0.14f, sel?0.80f:0.19f, 0.92f);
                uiText(nm.c_str(), r.x+7*u, r.y+r.h*0.5f, 7.2f*u, 0, true, 1,1,1,1, false);
            }
            int cc = trainzGetConsistCount();
            bool cv = trainzIsConsistView(), hasM = (g_app.selectedMod >= 0 && g_app.selectedMod < (int)mods.size());
            const char* sm = trainzGetConsistSummary();
            std::string sum = (cc > 0 && sm && sm[0]) ? sm : "Tap mod -> +RKG";
            if (sum.size() > 21) sum = sum.substr(0, 19) + "..";
            char m1[48], m2[48];
            std::snprintf(m1, sizeof(m1), "Mod:%zu | Rkg:%d [%s]", mods.size(), cc, cv ? "RKG" : "1");
            std::snprintf(m2, sizeof(m2), "Hal %d/%d | %s", pg+1, pages, sum.c_str());
            uiText(m1, d.x+12*u, py+ph*0.33f, 7.0f*u, 0, true, 0.98f,0.78f,0.32f,0.96f, false);
            uiText(m2, d.x+12*u, py+ph*0.68f, 6.6f*u, 0, false, 0.86f,0.92f,0.98f,0.92f, false);
            uiRRect(d.x+6*u, ay, 18*u, 24*u, 4*u, 0.16f,0.22f,0.30f,0.94f);
            uiRRect(d.x+26*u, ay, 18*u, 24*u, 4*u, 0.16f,0.22f,0.30f,0.94f);
            uiRRect(d.x+46*u, ay, 30*u, 24*u, 4*u, 0.14f,0.38f,0.62f,0.95f);
            uiRRect(d.x+78*u, ay, 30*u, 24*u, 4*u, hasM?0.16f:0.18f, hasM?0.56f:0.18f, hasM?0.34f:0.22f, hasM?0.95f:0.68f);
            uiRRect(d.x+110*u, ay, 25*u, 24*u, 4*u, cc>0?0.66f:0.18f, cc>0?0.40f:0.18f, cc>0?0.14f:0.22f, cc>0?0.95f:0.68f);
            uiRRect(d.x+137*u, ay, 27*u, 24*u, 4*u, cc>0?0.68f:0.18f, cc>0?0.20f:0.18f, cc>0?0.20f:0.22f, cc>0?0.95f:0.68f);
            uiText("<", d.x+15*u, ay+12*u, 8.2f*u, 1, true, 1,1,1,1, false);
            uiText(">", d.x+35*u, ay+12*u, 8.2f*u, 1, true, 1,1,1,1, false);
            uiText("SCAN", d.x+61*u, ay+12*u, 5.8f*u, 1, true, 1,1,1,1, false);
            uiText("+RKG", d.x+93*u, ay+12*u, 5.8f*u, 1, true, 1,1,1,1, false);
            uiText("POP", d.x+122.5f*u, ay+12*u, 5.8f*u, 1, true, 1,1,1,1, false);
            uiText("RST", d.x+150.5f*u, ay+12*u, 5.8f*u, 1, true, 1,1,1,1, false);
        }
    }

    if (sv.selObj >= 0) {
        int oi = svOFind(sv.objs, sv.selObj);
        if (oi >= 0) {
            const auto& ob = sv.objs[oi];
            float bw = 260*u, bh = 24*u, bx = (m.w - bw)*0.5f, by = m.h - 56*u;
            int dg = ((int)std::round(ob.yaw*180.0f/3.14159265f)%360+360)%360;
            char obBuf[64]; std::snprintf(obBuf, sizeof(obBuf), "#%d  Y:%.1fm  S:%.2fx  R:%d deg", ob.id, ob.y, ob.scale, dg);
            uiRRect(bx, by-13*u, bw, 12*u, 4*u, 0.05f, 0.08f, 0.12f, 0.80f);
            uiText(obBuf, m.w*0.5f, by-7*u, 6.8f*u, 1, true, 0.90f,0.78f,1.0f,0.96f, false);
            uiRRect(bx, by, bw, bh, 5*u, 0.06f, 0.09f, 0.14f, 0.92f);
            uiRRect(bx, by, bw, bh, 5*u, 0.62f, 0.32f, 0.84f, 0.60f, 1.0f*u);
            static const char* kL[6] = {"Y-","Y+","S-","S+","R+45","HPS"};
            for (int i = 0; i < 6; ++i) {
                float rx = bx + 6*u + i*42*u;
                uiRRect(rx, by+3*u, 38*u, 18*u, 4*u, i==5?0.68f:(i==4?0.44f:0.18f), i==5?0.20f:(i==4?0.24f:0.28f), i==5?0.20f:(i==4?0.66f:0.42f), 0.95f);
                uiText(kL[i], rx+19*u, by+12*u, 6.8f*u, 1, true, 1,1,1,1, false);
            }
        }
    }
    if (sv.selObj < 0 && sv.selNode >= 0) {
        int ni = svNFind(sv.nodes, sv.selNode);
        if (ni >= 0) {
            const auto& nd = sv.nodes[ni];
            float bw = 188*u, bh = 24*u, bx = (m.w - bw)*0.5f, by = m.h - 56*u;
            char nbBuf[48]; std::snprintf(nbBuf, sizeof(nbBuf), "Node #%d  Y: %.1fm", nd.id, nd.y);
            uiRRect(bx, by-13*u, bw, 12*u, 4*u, 0.05f, 0.08f, 0.12f, 0.80f);
            uiText(nbBuf, m.w*0.5f, by-7*u, 6.8f*u, 1, true, 0.98f,0.88f,0.44f,0.96f, false);
            uiRRect(bx, by, bw, bh, 5*u, 0.06f, 0.09f, 0.14f, 0.92f);
            uiRRect(bx, by, bw, bh, 5*u, 0.92f, 0.72f, 0.22f, 0.65f, 1.0f*u);
            static const char* kNL[4] = {"Y-","Y+","0.0m","HPS"};
            for (int i = 0; i < 4; ++i) {
                float rx = bx + 6*u + i*45*u;
                uiRRect(rx, by+3*u, 41*u, 18*u, 4*u, i==3?0.68f:(i==2?0.26f:0.18f), i==3?0.20f:(i==2?0.34f:0.30f), i==3?0.20f:(i==2?0.24f:0.46f), 0.95f);
                uiText(kNL[i], rx+20.5f*u, by+12*u, 6.8f*u, 1, true, 1,1,1,1, false);
            }
            if (svNDeg(sv.segs, nd.id) >= 3) {
                float fx = bx + bw + 6*u, fw = 48*u;
                uiRRect(fx, by, fw, bh, 5*u, 0.10f, 0.42f, 0.24f, 0.94f);
                uiRRect(fx, by, fw, bh, 5*u, 0.28f, 0.96f, 0.56f, 0.90f, 1.0f*u);
                uiText("FLIP", fx+fw*0.5f, by+bh*0.5f, 7.2f*u, 1, true, 1,1,1,1, false);
            }
        }
    }
    // Status bar
    uiRRect(8*u, m.h-26*u, m.w-16*u, 20*u, 5*u, 0.05f, 0.08f, 0.12f, 0.88f);
    uiRRect(8*u, m.h-26*u, m.w-16*u, 20*u, 5*u, 0.30f, 0.62f, 0.90f, 0.22f, 0.8f*u);
    uiText(sv.status, 16*u, m.h-16*u, 7.8f*u, 0, false, 0.92f,0.95f,0.99f,0.96f, false);
    char cBuf[64]; std::snprintf(cBuf, sizeof(cBuf), "N%zu S%zu W%d P%zu | Z %.0fm", sv.nodes.size(), sv.segs.size(), nW, sv.spSegs.size(), sv.dist);
    uiText(cBuf, m.w-16*u, m.h-16*u, 7.8f*u, 2, true, 0.56f,0.84f,1.0f,0.96f, false);
}

void drawLoading(const Metrics& m) {
    float u = m.u;
    uiGradV(0, 0, m.w, m.h, 0.04f, 0.06f, 0.09f, 1.0f, 1.0f);
    float cw = 360*u, ch = 150*u, cx = (m.w - cw)*0.5f, cy = (m.h - ch)*0.5f;
    uiRRect(cx, cy, cw, ch, 12*u, 0.08f, 0.11f, 0.16f, 0.96f);
    uiRRect(cx, cy, cw, ch, 12*u, 0.30f, 0.72f, 1.0f, 0.45f, 1.2f*u);
    const RouteDef& rt = kRoutes[std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)];
    uiText("MEMUAT SIMULASI", cx + cw*0.5f, cy + 28*u, 11*u, 1, true, 0.35f, 0.76f, 1.0f, 1.0f, false);
    uiText(rt.name, cx + cw*0.5f, cy + 54*u, 16*u, 1, true, 0.97f, 0.98f, 1.0f, 1.0f);
    uiText((g_app.selectedMod >= 0 ? trainzGetActiveName() : kTrains[g_app.selectedTrain].name), cx + cw*0.5f, cy + 74*u, 10*u, 1, false, 0.76f, 0.84f, 0.94f, 0.9f, false);
    float bx = cx + 26*u, by = cy + 98*u, bw = cw - 52*u, bh = 10*u;
    uiRRect(bx, by, bw, bh, 5*u, 0.14f, 0.18f, 0.25f, 1.0f);
    uiRRect(bx, by, std::max(10*u, bw * std::clamp(g_app.loadProg, 0.0f, 1.0f)), bh, 5*u, 0.22f, 0.66f, 0.98f, 1.0f);
    const char* st = g_app.loadStep <= 1 ? "Menyiapkan rute & fisika..." : (g_app.loadStep <= 3 ? "Warm-up shadow & anti-aliasing..." : "Menyiapkan frame pertama...");
    char pb[16]; std::snprintf(pb, sizeof(pb), "%d%%", (int)std::round(std::clamp(g_app.loadProg, 0.0f, 1.0f) * 100.0f));
    uiText(st, bx, by + 26*u, 9.0f*u, 0, false, 0.74f, 0.82f, 0.92f, 0.88f, false);
    uiText(pb, bx + bw, by + 26*u, 9.5f*u, 2, true, 0.96f, 0.98f, 1.0f, 0.96f, false);
}

} // namespace

void uiInit() {
    g_uiProg = linkProgram(kUiVS, kUiFS);
    uUiScreen = glGetUniformLocation(g_uiProg, "uScreen"); uUiFont = glGetUniformLocation(g_uiProg, "uFontTex");
    glGenVertexArrays(1, &g_uiVao); glGenBuffers(1, &g_uiVbo);
    glBindVertexArray(g_uiVao); glBindBuffer(GL_ARRAY_BUFFER, g_uiVbo);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(UiVert), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(UiVert), reinterpret_cast<void*>(8));
    glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(UiVert), reinterpret_cast<void*>(16));
    glEnableVertexAttribArray(3); glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(UiVert), reinterpret_cast<void*>(32));
    glEnableVertexAttribArray(4); glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, sizeof(UiVert), reinterpret_cast<void*>(48));
    glBindVertexArray(0);
    for (int i = 0; i < 192; ++i) g_adv[i] = 22.0f;
}
void uiUploadFont(const unsigned char* alpha, int w, int h, const float* advances, int advCount) {
    g_fontW = w; g_fontH = h;
    if (!g_fontTex) glGenTextures(1, &g_fontTex);
    glBindTexture(GL_TEXTURE_2D, g_fontTex); glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, w, h, 0, GL_RED, GL_UNSIGNED_BYTE, alpha);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    for (int i = 0; i < std::min(192, advCount); ++i) g_adv[i] = advances[i];
    g_fontReady = true;
}
void uiDraw() {
    Metrics m = getM(); g_verts.clear();
    if (g_app.screen == SCR_MENU) drawMainMenu(m);
    else if (g_app.screen == SCR_ROUTES) drawRoutes(m);
    else if (g_app.screen == SCR_RAILYARD) drawRailyard(m);
    else if (g_app.screen == SCR_SURVEYOR) drawSurveyor(m);
    else if (g_app.screen == SCR_OPTIONS) drawOptions(m);
    else if (g_app.screen == SCR_LOADING) drawLoading(m);
    else drawDriveHud(m);

    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(g_uiProg); glUniform2f(uUiScreen, m.w, m.h);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g_fontTex); glUniform1i(uUiFont, 0);
    glBindVertexArray(g_uiVao); glBindBuffer(GL_ARRAY_BUFFER, g_uiVbo);
    glBufferData(GL_ARRAY_BUFFER, g_verts.size() * sizeof(UiVert), g_verts.data(), GL_DYNAMIC_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(g_verts.size()));
    glBindVertexArray(0); glDisable(GL_BLEND); glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
}

void updateLever(const Metrics& m, int lv, float y) {
    const int maxV[5] = {2,8,8,4,20}; const bool inv[5] = {false,false,false,true,false};
    float sp = m.trackBot - m.trackTop, f = inv[lv] ? std::clamp((y - m.trackTop)/sp,0.0f,1.0f) : std::clamp((m.trackBot - y)/sp,0.0f,1.0f);
    g_app.leverVal[lv] = static_cast<int>(std::lround(f * maxV[lv]));
}
bool uiHandleBack() { if (g_app.screen == SCR_MENU) return false; if (g_app.screen == SCR_LOADING) return true; g_app.screen = (g_app.screen == SCR_OPTIONS) ? g_app.prevScreen : SCR_MENU; g_app.pressBtn = -1; return true; }

void uiProcessTouch(int action, int aIdx, int count, const int* ids, const float* xs, const float* ys) {
    Metrics m = getM(); float u = m.u;
    if (g_app.screen == SCR_LOADING) return;
    if (action == 0 || action == 5) {
        if (aIdx < 0 || aIdx >= count) return;
        int pid = ids[aIdx]; float x = xs[aIdx], y = ys[aIdx];
        if (g_app.screen == SCR_MENU) {
            for (int i = 0; i < 4; ++i) if (inRect(menuBtnRect(m, i), x, y)) { g_app.pressBtn = 10 + i; return; }
            return;
        }
        if (g_app.screen == SCR_ROUTES) {
            float px = 24*u, py = 22*u;
            for (int i = 0; i < kRouteCount; ++i) if (inRect({px + 18*u, py + 58*u + i * 58*u, 210*u, 50*u}, x, y)) { g_app.selectedRoute = i; return; }
            if (inRect({m.w - 240*u, m.h - 48*u, 108*u, 34*u}, x, y)) { g_app.loadStep = 0; g_app.loadProg = 0.0f; g_app.loadFade = 1.0f; g_app.screen = SCR_LOADING; }
            else if (inRect(backBtnRect(m), x, y)) g_app.screen = g_app.prevScreen;
            return;
        }
        if (g_app.screen == SCR_OPTIONS) {
            float px = 26*u, py = 20*u, pw = m.w - 52*u, colGap = 18*u, cw = (pw - 40*u - colGap)*0.5f, rh = 44*u, gapY = 10*u;
            for (int i = 0; i < 8; ++i) {
                int col = i / 4, row = i % 4;
                Rect r = {px + 20*u + col*(cw + colGap), py + 56*u + row*(rh + gapY), cw, rh};
                if (inRect(r, x, y)) {
                    Settings& c = g_app.cfg;
                    if (i == 0) c.aaMode = (c.aaMode + 1) % 3;
                    else if (i == 1) c.shadowQ = (c.shadowQ + 1) % 4;
                    else if (i == 2) c.renderScale = 1 - c.renderScale;
                    else if (i == 3) c.fogDist = (c.fogDist + 1) % 3;
                    else if (i == 4) c.detail = 1 - c.detail;
                    else if (i == 5) c.fpsCap = 1 - c.fpsCap;
                    else if (i == 6) c.unitMph = 1 - c.unitMph;
                    else c.soundOn = 1 - c.soundOn;
                    g_app.cfgDirty = true; return;
                }
            }
            if (inRect({px + 20*u, m.h - 50*u, 132*u, 32*u}, x, y)) { g_app.cfg = Settings{}; g_app.cfgDirty = true; }
            else if (inRect({px + 162*u, m.h - 50*u, 148*u, 32*u}, x, y)) { g_app.cfg.timePreset = (g_app.cfg.timePreset + 1) % 5; g_app.cfgDirty = true; }
            else if (inRect(backBtnRect(m), x, y)) g_app.screen = g_app.prevScreen;
            return;
        }
        if (g_app.screen == SCR_SURVEYOR) {
            if (g_camPid0 == -1) {
                auto& sv = g_app.sv;
                if (inRect(svTopRect(m,0), x, y)) { g_svUiTouch = true; g_app.screen = SCR_MENU; return; }
                if (inRect(svTopRect(m,1), x, y)) { g_svUiTouch = true; std::snprintf(sv.status, sizeof(sv.status), svPopUndo(sv)?"UNDO berhasil":"Tidak ada riwayat UNDO"); return; }
                if (inRect(svTopRect(m,2), x, y)) { g_svUiTouch = true; svSaveRoute(sv, std::clamp(g_app.selectedRoute, 0, kRouteCount - 1)); return; }
                if (inRect(svTopRect(m,3), x, y)) { g_svUiTouch = true; sv.showGrid = !sv.showGrid; std::snprintf(sv.status, sizeof(sv.status), sv.showGrid?"Grid aktif":"Grid mati"); return; }
                if (inRect(svTopRect(m,4), x, y)) { g_svUiTouch = true; sv.snapGrid = !sv.snapGrid; std::snprintf(sv.status, sizeof(sv.status), sv.snapGrid?"Snap 5m aktif":"Snap bebas"); return; }
                if (inRect(svTopRect(m,5), x, y)) { g_svUiTouch = true; sv.camOrbit = !sv.camOrbit; std::snprintf(sv.status, sizeof(sv.status), sv.camOrbit?"Kamera: ORBIT":"Kamera: PAN"); return; }
                if (inRect(svTopRect(m,6), x, y)) { g_svUiTouch = true; sv.camX=0; sv.camZ=0; sv.yaw=0.65f; sv.pitch=0.72f; sv.dist=68.0f; std::snprintf(sv.status, sizeof(sv.status), "Kamera reset ke (0,0)"); return; }
                if (inRect(svTopRect(m,7), x, y)) { g_svUiTouch = true; g_app.prevScreen = SCR_SURVEYOR; g_app.screen = SCR_OPTIONS; return; }
                if (y <= 34*u) { g_svUiTouch = true; return; }
                for (int i = 0; i < 6; ++i) if (inRect(svToolRect(m,i), x, y)) {
                    int ti = kSvToolOrder[i];
                    g_svUiTouch = true; sv.tool = ti;
                    if (ti == SV_TRACK && sv.drawerOpen) sv.drawerTab = 0;
                    if (ti == SV_SCENERY) { sv.drawerOpen = true; sv.drawerTab = 1; }
                    if (ti == SV_OBJ) { sv.drawerOpen = true; sv.drawerTab = 2; }
                    std::snprintf(sv.status, sizeof(sv.status), "Tool %s aktif", svToolName(ti)); return;
                }
                if (inRect(svWeselBtnRect(m), x, y)) {
                    g_svUiTouch = true; int eff = 0, cnt = 0, nb = -1; int wid = svFlipNearestSwitchSmart(&eff, &cnt, &nb);
                    if (wid >= 0) {
                        if (cnt == 2) std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %s (#%d)", wid, eff==0?"LURUS":"BELOK", nb);
                        else std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %d/%d (#%d)", wid, eff+1, cnt, nb);
                    }
                    else std::snprintf(sv.status, sizeof(sv.status), "Belum ada wesel (sambungkan rel dulu)");
                    return;
                }
                if (inRect(svPutusBtnRect(m), x, y)) {
                    g_svUiTouch = true; sv.selNode=sv.selSeg=sv.spSelNode=sv.spSelSeg=sv.selObj=-1;
                    std::snprintf(sv.status, sizeof(sv.status), "Rantai dilepas"); return;
                }
                for (int t = 0; t < 5; ++t) if (inRect(svSideTabRect(m,t), x, y)) {
                    g_svUiTouch = true;
                    if (t == 4) sv.drawerOpen = !sv.drawerOpen;
                    else if (sv.drawerOpen && sv.drawerTab == t) sv.drawerOpen = false;
                    else { sv.drawerOpen = true; sv.drawerTab = t; }
                    return;
                }
                if (sv.drawerOpen) {
                    Rect d = svDrawerRect(m);
                    if (inRect(d, x, y)) {
                        g_svUiTouch = true;
                        if (inRect({d.x+d.w-24*u, d.y+2*u, 22*u, 18*u}, x, y)) { sv.drawerOpen = false; return; }
                        float ay = d.y + d.h - 30*u;
                        if (sv.drawerTab == 0) {
                            for (int i = 0; i < 3; ++i) if (inRect({d.x+10*u, d.y+29*u+i*31*u, d.w-20*u, 27*u}, x, y)) {
                                sv.trackStyle = i; std::snprintf(sv.status, sizeof(sv.status), "Gaya rel: %s", svStyleName(i)); return;
                            }
                            float bw = (d.w - 20*u) / 3.0f;
                            if (inRect({d.x+6*u, ay, bw, 24*u}, x, y)) { sv.selNode=sv.selSeg=-1; std::snprintf(sv.status, sizeof(sv.status), "Rantai dilepas"); return; }
                            if (inRect({d.x+10*u+bw, ay, bw, 24*u}, x, y)) {
                                int eff=0, cnt=0, nb=-1, wid=svFlipNearestSwitchSmart(&eff, &cnt, &nb);
                                if (wid>=0) {
                                    if (cnt == 2) std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %s (#%d)", wid, eff==0?"LURUS":"BELOK", nb);
                                    else std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %d/%d (#%d)", wid, eff+1, cnt, nb);
                                } else std::snprintf(sv.status, sizeof(sv.status), "Belum ada wesel");
                                return;
                            }
                            if (inRect({d.x+14*u+bw*2, ay, bw, 24*u}, x, y)) {
                                if (sv.selNode>=0) { int id=sv.selNode; svPushUndo(sv); svDeleteNode(sv,id); std::snprintf(sv.status, sizeof(sv.status), "Node #%d dihapus", id); }
                                else if (sv.selSeg>=0) { int si=sv.selSeg; svPushUndo(sv); svDeleteSegIdx(sv,si); std::snprintf(sv.status, sizeof(sv.status), "Segmen dihapus"); }
                                return;
                            }
                        } else if (sv.drawerTab == 1) {
                            for (int i = 0; i < 4; ++i) if (inRect({d.x+10*u, d.y+28*u+i*23*u, d.w-20*u, 20*u}, x, y)) {
                                sv.splineStyle=i; sv.tool=SV_SCENERY; std::snprintf(sv.status, sizeof(sv.status), "Spline: %s", svSplineName(i)); return;
                            }
                            float bw2 = (d.w - 16*u) * 0.5f;
                            if (inRect({d.x+6*u, ay, bw2, 24*u}, x, y)) { sv.spSelNode=sv.spSelSeg=-1; std::snprintf(sv.status, sizeof(sv.status), "Rantai spline dilepas"); return; }
                            if (inRect({d.x+10*u+bw2, ay, bw2, 24*u}, x, y)) {
                                if (sv.spSelNode>=0){svPushUndo(sv);svDelN(sv.spNodes,sv.spSegs,sv.spSelNode);sv.spSelNode=-1;sv.dirty=true;std::snprintf(sv.status,sizeof(sv.status),"Node spline dihapus");}
                                else if (sv.spSelSeg>=0){svPushUndo(sv);sv.spSegs.erase(sv.spSegs.begin()+sv.spSelSeg);sv.spSelSeg=-1;sv.dirty=true;std::snprintf(sv.status,sizeof(sv.status),"Segmen spline dihapus");}
                                return;
                            }
                                                } else if (sv.drawerTab == 2) {
                            const auto& assets = sceneryGetAssets();
                            int pages = std::max(1, ((int)assets.size()+3)/4), pg = std::clamp(sv.objPage, 0, pages-1);
                            for (int j = 0; j < 4; ++j) {
                                int ai = pg*4+j; if (ai >= (int)assets.size()) break;
                                if (inRect({d.x+10*u, d.y+28*u+j*23*u, d.w-20*u, 20*u}, x, y)) {
                                    sv.objIdx = ai; sv.tool = SV_OBJ;
                                    std::snprintf(sv.status, sizeof(sv.status), "Objek: %s (tap tanah)", assets[ai].name.c_str()); return;
                                }
                            }
                            if (inRect({d.x+6*u, ay, 20*u, 24*u}, x, y)) { sv.objPage=(sv.objPage+pages-1)%pages; return; }
                            if (inRect({d.x+28*u, ay, 20*u, 24*u}, x, y)) { sv.objPage=(sv.objPage+1)%pages; return; }
                            if (inRect({d.x+50*u, ay, 38*u, 24*u}, x, y)) { sceneryScanAll(); sv.objPage=0; sv.objIdx=0; std::snprintf(sv.status, sizeof(sv.status), "Scan objek: %zu aset", sceneryGetAssets().size()); return; }
                            if (inRect({d.x+90*u, ay, 42*u, 24*u}, x, y)) {
                                float step = 3.14159265f * 0.25f;
                                if (sv.selObj >= 0) {
                                    int oi = svOFind(sv.objs, sv.selObj);
                                    if (oi >= 0) {
                                        svPushUndo(sv); sv.objs[oi].yaw += step; sv.dirty = true;
                                        int dg = ((int)std::round(sv.objs[oi].yaw*180.0f/3.14159265f)%360+360)%360;
                                        std::snprintf(sv.status, sizeof(sv.status), "Putar #%d -> %d deg", sv.selObj, dg);
                                    }
                                } else {
                                    sv.objYaw += step;
                                    int dg = ((int)std::round(sv.objYaw*180.0f/3.14159265f)%360+360)%360;
                                    std::snprintf(sv.status, sizeof(sv.status), "Sudut taruh: %d deg", dg);
                                }
                                return;
                            }
                            if (inRect({d.x+134*u, ay, 30*u, 24*u}, x, y)) {
                                if (sv.selObj >= 0) { int id = sv.selObj; svPushUndo(sv); svDeleteObj(sv, id); std::snprintf(sv.status, sizeof(sv.status), "Objek #%d dihapus", id); }
                                return;
                            }
                        } else {
                            const auto& mods = trainzGetMods();
                            int pages = std::max(1, ((int)mods.size()+3)/4), pg = std::clamp(sv.modPage, 0, pages-1);
                            for (int j = 0; j < 4; ++j) {
                                int mi = pg*4+j; if (mi >= (int)mods.size()) break;
                                if (inRect({d.x+10*u, d.y+28*u+j*23*u, d.w-20*u, 20*u}, x, y)) {
                                    g_app.selectedMod = mi; trainzRequestLoad(mi);
                                    std::snprintf(sv.status, sizeof(sv.status), "Mod: %s (+RKG gabung)", mods[mi].name.c_str()); return;
                                }
                            }
                            if (inRect({d.x+6*u, ay, 18*u, 24*u}, x, y)) { sv.modPage=(sv.modPage+pages-1)%pages; return; }
                            if (inRect({d.x+26*u, ay, 18*u, 24*u}, x, y)) { sv.modPage=(sv.modPage+1)%pages; return; }
                            if (inRect({d.x+46*u, ay, 30*u, 24*u}, x, y)) { trainzScanAll(); sv.modPage=0; if (g_app.selectedMod >= (int)trainzGetMods().size()) g_app.selectedMod=-1; std::snprintf(sv.status, sizeof(sv.status), "Scan: %zu mod", trainzGetMods().size()); return; }
                            if (inRect({d.x+78*u, ay, 30*u, 24*u}, x, y)) {
                                if (g_app.selectedMod >= 0 && g_app.selectedMod < (int)mods.size()) {
                                    trainzConsistAdd(g_app.selectedMod); if (!trainzIsConsistView()) trainzToggleConsistView();
                                    std::snprintf(sv.status, sizeof(sv.status), "+Rkg (%d): %.72s", trainzGetConsistCount(), trainzGetConsistSummary());
                                } else std::snprintf(sv.status, sizeof(sv.status), "Pilih mod dulu di daftar KRT");
                                return;
                            }
                            if (inRect({d.x+110*u, ay, 25*u, 24*u}, x, y)) { trainzConsistPop(); std::snprintf(sv.status, sizeof(sv.status), "Rangkaian: %d unit", trainzGetConsistCount()); return; }
                            if (inRect({d.x+137*u, ay, 27*u, 24*u}, x, y)) { trainzConsistReset(); if (trainzIsConsistView()) trainzToggleConsistView(); std::snprintf(sv.status, sizeof(sv.status), "Rangkaian direset"); return; }
                        }
                        return;
                    }
                }
                if (sv.selObj >= 0) {
                    float bw = 260*u, bh = 24*u, bx = (m.w - bw)*0.5f, by = m.h - 56*u;
                    if (inRect({bx, by, bw, bh}, x, y)) {
                        g_svUiTouch = true; int oi = svOFind(sv.objs, sv.selObj);
                        if (oi >= 0) for (int i = 0; i < 6; ++i) if (inRect({bx+6*u+i*42*u, by+3*u, 38*u, 18*u}, x, y)) {
                            svPushUndo(sv);
                            if (i == 5) { int id = sv.selObj; svDeleteObj(sv, id); std::snprintf(sv.status, sizeof(sv.status), "Objek #%d dihapus", id); return; }
                            auto& ob = sv.objs[oi];
                            if (i == 0) ob.y = std::max(-10.0f, ob.y - 0.5f);
                            else if (i == 1) ob.y = std::min(40.0f, ob.y + 0.5f);
                            else if (i == 2) ob.scale = std::max(0.25f, ob.scale - 0.1f);
                            else if (i == 3) ob.scale = std::min(5.0f, ob.scale + 0.1f);
                            else ob.yaw += 3.14159265f * 0.25f;
                            sv.dirty = true;
                            std::snprintf(sv.status, sizeof(sv.status), "Obj #%d Y:%.1fm S:%.2fx", ob.id, ob.y, ob.scale);
                            return;
                        }
                        return;
                    }
                }
                if (sv.selObj < 0 && sv.selNode >= 0) {
                    float bw = 188*u, bh = 24*u, bx = (m.w - bw)*0.5f, by = m.h - 56*u;
                    if (svNDeg(sv.segs, sv.selNode) >= 3 && inRect({bx+bw+6*u, by, 48*u, bh}, x, y)) {
                        g_svUiTouch = true; svPushUndo(sv);
                        int eff=0, cnt=0, nb=-1; svFlipSwitchSmart(sv.selNode, &eff, &cnt, &nb); sv.dirty = true;
                        if (cnt == 2) std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %s (#%d)", sv.selNode, eff==0?"LURUS":"BELOK", nb);
                        else std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %d/%d (#%d)", sv.selNode, eff+1, cnt, nb);
                        return;
                    }
                    if (inRect({bx, by, bw, bh}, x, y)) {
                        g_svUiTouch = true; int ni = svNFind(sv.nodes, sv.selNode);
                        if (ni >= 0) for (int i = 0; i < 4; ++i) if (inRect({bx+6*u+i*45*u, by+3*u, 41*u, 18*u}, x, y)) {
                            svPushUndo(sv);
                            if (i == 3) { int id = sv.selNode; svDeleteNode(sv, id); std::snprintf(sv.status, sizeof(sv.status), "Node #%d dihapus", id); return; }
                            auto& nd = sv.nodes[ni];
                            if (i == 0) nd.y = std::max(-10.0f, nd.y - 0.5f);
                            else if (i == 1) nd.y = std::min(30.0f, nd.y + 0.5f);
                            else nd.y = 0.0f;
                            sv.dirty = true; std::snprintf(sv.status, sizeof(sv.status), "Node #%d Y: %.1fm", nd.id, nd.y);
                            return;
                        }
                        return;
                    }
                }
                if (inRect(svJoyRect(m), x, y)) { g_camPadPid = pid; g_svUiTouch = true; svJoyUpdate(m, x, y); return; }
                for (int bi = 0; bi < 6; ++bi) if (inRect(svCamBtnRect(m, bi), x, y)) { g_camBtnPid = pid; g_camBtnIdx = bi; g_svUiTouch = true; return; }
                if (y >= m.h - 32*u) { g_svUiTouch = true; return; }
                if (sv.tool != SV_DELETE && !sv.dragging) {
                    const SwMarker* mks = nullptr; int nm = drvGetSwMarkers(&mks);
                    for (int i = 0; i < nm; ++i) {
                        float bsx = mks[i].u * m.w, bsy = mks[i].v * m.h;
                        if (bsy < 46*u || bsy > m.h - 46*u || bsx < 84*u || bsx > m.w - 46*u) continue;
                        if (sv.drawerOpen) { Rect dr = svDrawerRect(m); if (bsx > dr.x - 42*u && bsx < dr.x + dr.w + 8*u && bsy > dr.y - 12*u && bsy < dr.y + dr.h + 12*u) continue; }
                        if (inRect(svJoyRect(m), bsx, bsy)) continue;
                        if (inRect({bsx-44*u, bsy-14*u, 88*u, 28*u}, x, y)) {
                            g_svUiTouch = true; svPushUndo(sv);
                            sv.selNode = mks[i].id; sv.selSeg = -1; sv.dirty = true;
                            int eff=0, cnt=0, nb=-1; svFlipSwitchSmart(mks[i].id, &eff, &cnt, &nb);
                            if (cnt == 2) std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %s (#%d)", mks[i].id, eff==0?"LURUS":"BELOK", nb);
                            else std::snprintf(sv.status, sizeof(sv.status), "WESEL #%d -> %d/%d (#%d)", mks[i].id, eff+1, cnt, nb);
                            return;
                        }
                    }
                }
                g_svUiTouch = false; g_svDragged = false; g_svStartX = x; g_svStartY = y;
                g_camPid0 = pid; g_camX0 = x; g_camY0 = y; g_pinchDist = -1;
                if (sv.tool == SV_TRACK || sv.tool == SV_SCENERY) surveyorDragBegin(m, x, y);
            } else if (!g_svUiTouch && g_camPid1 == -1) {
                g_svDragged = true; g_app.sv.dragging = false; g_camPid1 = pid;
                for (int i = 0; i < count; ++i) if (ids[i] == g_camPid0) { g_pinchDist = std::hypot(xs[i]-x, ys[i]-y); g_pinchMidX = (xs[i]+x)*0.5f; g_pinchMidY = (ys[i]+y)*0.5f; g_pinchAng = std::atan2(y-ys[i], x-xs[i]); break; }
            }
            return;
        }
        if (g_app.screen == SCR_RAILYARD) {
            if (inRect({22*u, m.h - 44*u, 190*u, 24*u}, x, y)) {
                trainzScanAll(); g_app.modPage = 0;
                if (g_app.selectedMod >= (int)trainzGetMods().size()) g_app.selectedMod = -1;
                return;
            }
            const auto& mods = trainzGetMods(); int pages = std::max(1, ((int)mods.size() + 2) / 3);
            if (pages > 1) {
                if (inRect({162*u, 170*u, 22*u, 17*u}, x, y)) { g_app.modPage = (g_app.modPage + pages - 1) % pages; return; }
                if (inRect({188*u, 170*u, 22*u, 17*u}, x, y)) { g_app.modPage = (g_app.modPage + 1) % pages; return; }
            }
            for (int i = 0; i < kTrainCount; ++i)
                if (inRect({22*u, (58.0f + i * 38.0f)*u, 190*u, 33*u}, x, y)) { g_app.selectedTrain = i; g_app.selectedMod = -1; return; }
            for (int j = 0; j < 3; ++j) {
                int mi = g_app.modPage * 3 + j; if (mi >= (int)mods.size()) break;
                if (inRect({22*u, (190.0f + j * 33.0f)*u, 190*u, 30*u}, x, y)) { g_app.selectedMod = mi; trainzRequestLoad(mi); return; }
            }
            float bx = 232*u;
            if (inRect({bx, 44*u, 82*u, 22*u}, x, y)) { if (g_app.selectedMod >= 0) trainzConsistAdd(g_app.selectedMod); return; }
            if (inRect({bx + 88*u, 44*u, 82*u, 22*u}, x, y)) { trainzConsistPop(); return; }
            if (inRect({bx + 176*u, 44*u, 82*u, 22*u}, x, y)) { trainzToggleConsistView(); return; }
            if (inRect({bx + 264*u, 44*u, 82*u, 22*u}, x, y)) { trainzConsistReset(); return; }
            if (inRect({m.w - 224*u, m.h - 48*u, 94*u, 28*u}, x, y)) { g_app.headlightOn = !g_app.headlightOn; return; }
            if (inRect({m.w - 120*u, m.h - 48*u, 96*u, 28*u}, x, y)) { g_app.screen = SCR_MENU; return; }
            return;
        } else {
            if (inRect({12*u, 8*u, 64*u, 24*u}, x, y)) { g_app.screen = SCR_MENU; return; }
            if (inRect({82*u, 8*u, 52*u, 24*u}, x, y)) { g_app.prevScreen = SCR_DRIVE; g_app.screen = SCR_OPTIONS; return; }
            { float swD=0; if ((drvAheadSwitch(&swD)>=0) && inRect({m.w-196*u,8*u,110*u,24*u},x,y)) { int nb=-1; drvToggleAheadSwitch(&nb); return; } }
            if (inRect({m.w - 78*u, 8*u, 66*u, 24*u}, x, y)) { g_app.cfg.timePreset = (g_app.cfg.timePreset + 1) % 5; g_app.cfgDirty = true; return; }
            if (g_app.camMode == 3) {
                float x0 = 14*u, y0 = m.h - 150*u, bw = 36*u, bh = 25*u, gp = 4*u;
                for (int i = 0; i < 12; ++i) {
                    int cx = i % 4, cy = i / 4;
                    if (inRect({x0+cx*(bw+gp), y0+cy*(bh+gp), bw, bh}, x, y)) {
                        if (i==0) drvFreeCamLook(0.20f, 0.0f);
                        else if (i==1) drvFreeCamMove(5.0f, 0.0f, 0.0f);
                        else if (i==2) drvFreeCamLook(-0.20f, 0.0f);
                        else if (i==3) drvFreeCamMove(0.0f, 0.0f, 1.8f);
                        else if (i==4) drvFreeCamMove(0.0f, -5.0f, 0.0f);
                        else if (i==5) drvFreeCamMove(-5.0f, 0.0f, 0.0f);
                        else if (i==6) drvFreeCamMove(0.0f, 5.0f, 0.0f);
                        else if (i==7) drvFreeCamMove(0.0f, 0.0f, -1.8f);
                        else if (i==8) drvFreeCamLook(0.0f, 0.12f);
                        else if (i==9) drvFreeCamLook(0.0f, -0.12f);
                        else drvFreeCamReset();
                        return;
                    }
                }
            }
            {
                const SwMarker* mks = nullptr; int nm = drvGetSwMarkers(&mks);
                for (int i = 0; i < nm; ++i) {
                    float sx = mks[i].u * m.w, sy = mks[i].v * m.h;
                    if (sy < 44*u || sy > m.h - 46*u || sx < 44*u || sx > m.w - 44*u) continue;
                    if (sx > m.panelLeft - 24*u && sy > m.trackTop - 52*u) continue;
                    if (inRect({sx-44*u, sy-18*u, 88*u, 36*u}, x, y)) {
                        drvToggleSwitchById(mks[i].id, nullptr, nullptr, nullptr);
                        return;
                    }
                }
            }
            if (std::abs(y - m.iconY) <= 15*u) for (int i = 0; i < 5; ++i) if (std::abs(x - slotCx(m, i)) <= m.slotW*0.46f) {
                if (i == 0) g_app.headlightOn = !g_app.headlightOn;
                else if (i == 1) { g_app.hornFlash = (g_app.selectedMod >= 0 ? 1.0f : 0.55f); if (g_app.cfg.soundOn) g_app.hornTrig = true; }
                else if (i == 2) resetTrainState();
                else if (i == 3) { g_app.leverVal[1] = 0; g_app.leverVal[3] = 4; }
                else { if (g_app.camMode == 1 && g_app.selectedMod >= 0 && trainzCycleCabCam()) { g_app.cabYaw = 0; g_app.cabPitch = 0; } else { g_app.camMode = (g_app.camMode + 1) % 4; g_app.cabYaw = 0; g_app.cabPitch = 0; } }
                return;
            }
            float tabL = m.rightEnd - 5*m.slotW;
            if (y >= m.h - 22*u && x >= tabL && x <= m.rightEnd) { { int nc = std::clamp((int)(((x - tabL)/(5*m.slotW))*4), 0, 3); if (nc == 1 && g_app.camMode == 1 && g_app.selectedMod >= 0) { trainzCycleCabCam(); g_app.cabYaw = 0; g_app.cabPitch = 0; } else if (nc == 1) { g_app.cabYaw = 0; g_app.cabPitch = 0; } g_app.camMode = nc; } return; }
            if (y >= m.trackTop - 12*u && y <= m.trackBot + 12*u) for (int i = 0; i < 5; ++i)
                if (std::abs(x - slotCx(m, i)) <= m.slotW*0.48f && g_leverPid[i] == -1) { g_leverPid[i] = pid; updateLever(m, i, y); return; }
        }
        if (g_camPid0 == -1) { g_camPid0 = pid; g_camX0 = x; g_camY0 = y; g_pinchDist = -1; }
        else if (g_camPid1 == -1) { g_camPid1 = pid; for (int i = 0; i < count; ++i) if (ids[i] == g_camPid0) { g_pinchDist = std::hypot(xs[i]-x, ys[i]-y); break; } }
        return;
    }
    if (action == 2) {
        if (g_app.screen == SCR_SURVEYOR) { for (int i = 0; i < count; ++i) if (ids[i] == g_camPadPid) svJoyUpdate(m, xs[i], ys[i]); if (g_svUiTouch) return; }
        int i0 = -1, i1 = -1;
        for (int i = 0; i < count; ++i) {
            if (g_app.screen == SCR_DRIVE) for (int lv = 0; lv < 5; ++lv) if (g_leverPid[lv] == ids[i]) updateLever(m, lv, ys[i]);
            if (ids[i] == g_camPid0) i0 = i; if (ids[i] == g_camPid1) i1 = i;
        }
        if (i0 >= 0 && i1 >= 0) {
            float d = std::hypot(xs[i0]-xs[i1], ys[i0]-ys[i1]);
            if (g_pinchDist > 0) {
                if (g_app.screen == SCR_RAILYARD) g_app.ryDist = std::clamp(g_app.ryDist + (g_pinchDist - d)*0.04f, 9.0f, 140.0f);
                else if (g_app.screen == SCR_SURVEYOR) { float mx=(xs[i0]+xs[i1])*0.5f, my=(ys[i0]+ys[i1])*0.5f, ang=std::atan2(ys[i1]-ys[i0], xs[i1]-xs[i0]), mdx=mx-g_pinchMidX, mdy=my-g_pinchMidY, da=ang-g_pinchAng; while(da>3.14159f)da-=6.28318f; while(da<-3.14159f)da+=6.28318f; float ps=g_app.sv.dist*0.00155f, cy=std::cos(g_app.sv.yaw), sy=std::sin(g_app.sv.yaw); g_app.sv.camX=std::clamp(g_app.sv.camX-(mdx*cy+mdy*sy)*ps,-450.f,450.f); g_app.sv.camZ=std::clamp(g_app.sv.camZ+(mdx*sy-mdy*cy)*ps,-450.f,450.f); if(d>40.f&&std::abs(da)<0.35f)g_app.sv.yaw-=da; g_app.sv.dist=std::clamp(g_app.sv.dist+(g_pinchDist-d)*0.14f,12.f,220.f); g_pinchMidX=mx; g_pinchMidY=my; g_pinchAng=ang; }
                else g_app.dist = std::clamp(g_app.dist + (g_pinchDist - d)*0.04f, 6.0f, 52.0f);
            }
            g_pinchDist = d;
        } else if (i0 >= 0 && g_camPid1 == -1) {
            float dx = xs[i0] - g_camX0, dy = ys[i0] - g_camY0; g_camX0 = xs[i0]; g_camY0 = ys[i0];
            if (g_app.screen == SCR_RAILYARD) { g_app.ryYaw -= dx*0.006f; g_app.ryPitch = std::clamp(g_app.ryPitch + dy*0.004f, 0.04f, 1.15f); }
            else if (g_app.screen == SCR_SURVEYOR) {
                if (!g_svDragged && std::hypot(xs[i0] - g_svStartX, ys[i0] - g_svStartY) > 6.0f * u) g_svDragged = true;
                if (g_app.sv.dragging) surveyorDragMove(m, xs[i0], ys[i0]);
                else if (g_svDragged) {
                    if (g_app.sv.camOrbit) {
                        g_app.sv.yaw -= dx * 0.006f;
                        g_app.sv.pitch = std::clamp(g_app.sv.pitch + dy * 0.005f, 0.15f, 1.48f);
                    } else {
                        float panS = g_app.sv.dist * 0.00145f;
                        float cy = std::cos(g_app.sv.yaw), sy = std::sin(g_app.sv.yaw);
                        g_app.sv.camX = std::clamp(g_app.sv.camX - (dx * cy + dy * sy) * panS, -450.0f, 450.0f);
                        g_app.sv.camZ = std::clamp(g_app.sv.camZ + (dx * sy - dy * cy) * panS, -450.0f, 450.0f);
                    }
                }
            }
            else if (g_app.camMode == 1) { g_app.cabYaw = g_app.cabYaw - dx*0.0035f; g_app.cabPitch = std::clamp(g_app.cabPitch - dy*0.003f, -1.48f, 1.48f); }
            else if (g_app.camMode == 3) { drvFreeCamLook(-dx*0.0045f, -dy*0.0038f); }
            else { g_app.yaw -= dx*0.006f; g_app.pitch = std::clamp(g_app.pitch + dy*0.005f, 0.06f, 1.35f); }
        }
        return;
    }
    if (action == 1 || action == 3 || action == 6) {
        if (action == 1 && g_app.screen == SCR_MENU && g_app.pressBtn >= 10 && aIdx >= 0 && aIdx < count) {
            int bi = g_app.pressBtn - 10;
            if (inRect(menuBtnRect(m, bi), xs[aIdx], ys[aIdx])) {
                if (bi == 2 || bi == 3) g_app.prevScreen = SCR_MENU;
                g_app.screen = (bi == 0) ? SCR_ROUTES : (bi == 1 ? SCR_RAILYARD : (bi == 2 ? SCR_SURVEYOR : SCR_OPTIONS));
            }
        }
        if (action == 1 && g_app.screen == SCR_SURVEYOR && !g_svUiTouch && g_camPid1 == -1 && aIdx >= 0 && aIdx < count) {
            if (g_app.sv.dragging) surveyorDragEnd();
            else if (!g_svDragged) surveyorHandleTap(m, xs[aIdx], ys[aIdx]);
        }
        if (action == 3 || action == 6) g_app.sv.dragging = false;
        if (action == 6 && aIdx >= 0 && aIdx < count) {
            int pid = ids[aIdx]; for (int lv = 0; lv < 5; ++lv) if (g_leverPid[lv] == pid) g_leverPid[lv] = -1;
            if (g_camPadPid == pid) { g_camPadPid = -1; g_camPadDx = g_camPadDy = 0; if (g_camBtnPid == -1) g_svUiTouch = false; }
            if (g_camBtnPid == pid) { g_camBtnPid = -1; g_camBtnIdx = -1; if (g_camPadPid == -1) g_svUiTouch = false; }
            if (g_camPid1 == pid) { g_camPid1 = -1; g_pinchDist = -1; for (int i=0;i<count;++i) if (ids[i]==g_camPid0){g_camX0=xs[i];g_camY0=ys[i];} }
            else if (g_camPid0 == pid) { g_camPid0 = g_camPid1; g_camPid1 = -1; g_pinchDist = -1; for (int i=0;i<count;++i) if (ids[i]==g_camPid0){g_camX0=xs[i];g_camY0=ys[i];} }
        } else {
            for (int lv = 0; lv < 5; ++lv) g_leverPid[lv] = -1;
            g_camPid0 = -1; g_camPid1 = -1; g_pinchDist = -1; g_app.pressBtn = -1; g_svUiTouch = false; g_svDragged = false; g_camPadPid = -1; g_camBtnPid = -1; g_camBtnIdx = -1; g_camPadDx = g_camPadDy = 0;
        }
    }
}
