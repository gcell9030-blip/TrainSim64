#pragma once
#include <GLES3/gl3.h>
#include <android/log.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>
#define LOG_TAG "TrainSim64"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
struct Vec3 { float x, y, z; };
struct Mat4 { float m[16]; };
inline Vec3 vSub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 vCross(Vec3 a, Vec3 b) {
return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float vDot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 vNorm(Vec3 a) {
float l = std::sqrt(vDot(a, a));
return (l > 1e-6f) ? Vec3{a.x / l, a.y / l, a.z / l} : Vec3{0.0f, 1.0f, 0.0f};
}
inline Mat4 matIdentity() { Mat4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f; return r; }
inline Mat4 matMul(const Mat4& a, const Mat4& b) {
Mat4 r{};
for (int c = 0; c < 4; ++c)
for (int row = 0; row < 4; ++row)
for (int k = 0; k < 4; ++k)
r.m[c * 4 + row] += a.m[k * 4 + row] * b.m[c * 4 + k];
return r;
}
inline Mat4 matBox(float tx, float ty, float tz, float sx, float sy, float sz) {
Mat4 r{};
r.m[0] = sx; r.m[5] = sy; r.m[10] = sz;
r.m[12] = tx; r.m[13] = ty; r.m[14] = tz; r.m[15] = 1.0f;
return r;
}
inline Mat4 matSegBox(float tx, float ty, float tz, float fx, float fz, float sx, float sy, float sz) {
    Mat4 r{};
    r.m[0] = fz * sx; r.m[2] = -fx * sx; r.m[5] = sy;
    r.m[8] = fx * sz; r.m[10] = fz * sz;
    r.m[12] = tx; r.m[13] = ty; r.m[14] = tz; r.m[15] = 1.0f;
    return r;
}
inline Mat4 matWheelX(float tx, float ty, float tz, float widthX, float diam) {
Mat4 r{};
r.m[1] = -diam; r.m[4] = widthX; r.m[10] = diam;
r.m[12] = tx;   r.m[13] = ty;    r.m[14] = tz; r.m[15] = 1.0f;
return r;
}
inline Mat4 matPerspective(float fovyRad, float aspect, float zNear, float zFar) {
float f = 1.0f / std::tan(fovyRad * 0.5f);
Mat4 r{};
r.m[0] = f / aspect; r.m[5] = f;
r.m[10] = (zFar + zNear) / (zNear - zFar); r.m[11] = -1.0f;
r.m[14] = (2.0f * zFar * zNear) / (zNear - zFar);
return r;
}
inline Mat4 matOrtho(float l, float r, float b, float t, float n, float f) {
Mat4 m = matIdentity();
m.m[0] = 2.0f / (r - l); m.m[5] = 2.0f / (t - b); m.m[10] = -2.0f / (f - n);
m.m[12] = -(r + l) / (r - l); m.m[13] = -(t + b) / (t - b); m.m[14] = -(f + n) / (f - n);
return m;
}
inline Mat4 matLookAt(Vec3 eye, Vec3 center, Vec3 up) {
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
enum ScreenMode {
    SCR_MENU = 0,
    SCR_ROUTES = 1,
    SCR_RAILYARD = 2,
    SCR_OPTIONS = 3,
    SCR_DRIVE = 4,
    SCR_LOADING = 5,
    SCR_SURVEYOR = 6
};
enum SurveyorTool {
    SV_SELECT = 0,
    SV_TRACK = 1,
    SV_JUNCTION = 2,
    SV_SCENERY = 3,
    SV_DELETE = 4
};
struct SvNode { int id = 0; float x = 0.0f, y = 0.0f, z = 0.0f; };
struct SvSeg { int a = 0, b = 0; int style = 1; };
struct SvUndoSnap { std::vector<SvNode> nodes; std::vector<SvSeg> segs; int nextId = 1, selNode = -1, selSeg = -1; };
struct SurveyorState {
    int tool = SV_SELECT, trackStyle = 1, drawerTab = 0, modPage = 0;
    bool drawerOpen = false, hasCursor = false, camOrbit = false, showGrid = true, snapGrid = true, dirty = false, initialized = false;
    float camX = 0.0f, camZ = 0.0f, yaw = 0.65f, pitch = 0.72f, dist = 68.0f, cursorX = 0.0f, cursorZ = 0.0f;
    int nextId = 1, selNode = -1, selSeg = -1;
    std::vector<SvNode> nodes; std::vector<SvSeg> segs; std::vector<SvUndoSnap> undoStack;
    char status[96] = "Mode Surveyor siap - Tap REL untuk menyambung jalur";
};
inline void svEnsureStarter(SurveyorState& sv) {
    if (sv.initialized) return;
    sv.initialized = true;
    sv.nodes = {{1, 0, 0, -60}, {2, 0, 0, 0}, {3, 0, 0, 60}};
    sv.segs = {{1, 2, 1}, {2, 3, 1}}; sv.nextId = 4; sv.selNode = -1; sv.selSeg = -1; sv.dirty = false;
}
inline int svFindNodeIdx(const SurveyorState& sv, int id) {
    for (size_t i = 0; i < sv.nodes.size(); ++i) if (sv.nodes[i].id == id) return (int)i;
    return -1;
}
inline int svNodeDegree(const SurveyorState& sv, int id) {
    int d = 0; for (const auto& s : sv.segs) if (s.a == id || s.b == id) ++d; return d;
}
inline int svCountJunctions(const SurveyorState& sv) {
    int j = 0; for (const auto& n : sv.nodes) if (svNodeDegree(sv, n.id) >= 3) ++j; return j;
}
inline bool svSegExists(const SurveyorState& sv, int a, int b) {
    for (const auto& s : sv.segs) if ((s.a == a && s.b == b) || (s.a == b && s.b == a)) return true; return false;
}
inline bool svNodeTangent(const SurveyorState& sv, int id, float& tx, float& tz) {
    int nIds[2] = {-1, -1}, cnt = 0;
    for (const auto& s : sv.segs) {
        if (s.a == id) { if (cnt < 2) nIds[cnt] = s.b; ++cnt; }
        else if (s.b == id) { if (cnt < 2) nIds[cnt] = s.a; ++cnt; }
    }
    if (cnt != 2) return false;
    int ic = svFindNodeIdx(sv, id), i0 = svFindNodeIdx(sv, nIds[0]), i1 = svFindNodeIdx(sv, nIds[1]);
    if (ic < 0 || i0 < 0 || i1 < 0) return false;
    float d0x = sv.nodes[ic].x - sv.nodes[i0].x, d0z = sv.nodes[ic].z - sv.nodes[i0].z;
    float d1x = sv.nodes[i1].x - sv.nodes[ic].x, d1z = sv.nodes[i1].z - sv.nodes[ic].z;
    float l0 = std::hypot(d0x, d0z), l1 = std::hypot(d1x, d1z);
    if (l0 < 0.05f || l1 < 0.05f) return false;
    d0x /= l0; d0z /= l0; d1x /= l1; d1z /= l1;
    if (d0x * d1x + d0z * d1z <= 0.25f) return false;
    float bx = d0x + d1x, bz = d0z + d1z, bl = std::hypot(bx, bz);
    if (bl < 1e-4f) return false;
    tx = bx / bl; tz = bz / bl; return true;
}
inline bool svEvalSeg(const SurveyorState& sv, const SvSeg& sg, float t, float& x, float& z, float& fx, float& fz, float& cl) {
    int ia = svFindNodeIdx(sv, sg.a), ib = svFindNodeIdx(sv, sg.b);
    if (ia < 0 || ib < 0) return false;
    const auto& a = sv.nodes[ia]; const auto& b = sv.nodes[ib];
    float dx = b.x - a.x, dz = b.z - a.z; cl = std::hypot(dx, dz);
    if (cl < 0.05f) return false;
    float ux = dx / cl, uz = dz / cl, t0x = ux, t0z = uz, t1x = ux, t1z = uz, rx = 0, rz = 0;
    if (svNodeTangent(sv, sg.a, rx, rz)) { if (rx * ux + rz * uz < 0) { rx = -rx; rz = -rz; } t0x = rx; t0z = rz; }
    if (svNodeTangent(sv, sg.b, rx, rz)) { if (rx * ux + rz * uz < 0) { rx = -rx; rz = -rz; } t1x = rx; t1z = rz; }
    float t2 = t * t, t3 = t2 * t;
    x = (2*t3-3*t2+1)*a.x + (t3-2*t2+t)*(t0x*cl) + (-2*t3+3*t2)*b.x + (t3-t2)*(t1x*cl);
    z = (2*t3-3*t2+1)*a.z + (t3-2*t2+t)*(t0z*cl) + (-2*t3+3*t2)*b.z + (t3-t2)*(t1z*cl);
    float vx = (6*t2-6*t)*a.x + (3*t2-4*t+1)*(t0x*cl) + (-6*t2+6*t)*b.x + (3*t2-2*t)*(t1x*cl);
    float vz = (6*t2-6*t)*a.z + (3*t2-4*t+1)*(t0z*cl) + (-6*t2+6*t)*b.z + (3*t2-2*t)*(t1z*cl);
    float vl = std::hypot(vx, vz); if (vl > 1e-4f) { fx = vx / vl; fz = vz / vl; } else { fx = ux; fz = uz; }
    return true;
}
inline int svNearestNode(const SurveyorState& sv, float px, float pz, float maxR) {
    int best = -1; float bd = maxR;
    for (const auto& n : sv.nodes) { float d = std::hypot(n.x - px, n.z - pz); if (d <= bd) { bd = d; best = n.id; } }
    return best;
}
inline int svNearestSeg(const SurveyorState& sv, float px, float pz, float maxR) {
    int best = -1; float bd = maxR;
    for (size_t i = 0; i < sv.segs.size(); ++i) {
        float x0=0, z0=0, fx=0, fz=1, cl=0;
        if (!svEvalSeg(sv, sv.segs[i], 0, x0, z0, fx, fz, cl)) continue;
        for (int k = 1; k <= 8; ++k) {
            float x1=0, z1=0; svEvalSeg(sv, sv.segs[i], k/8.0f, x1, z1, fx, fz, cl);
            float sx = x1-x0, sz = z1-z0, sl2 = sx*sx + sz*sz;
            float u = sl2 > 1e-5f ? std::clamp(((px-x0)*sx+(pz-z0)*sz)/sl2, 0.f, 1.f) : 0.f;
            float d = std::hypot(px-(x0+sx*u), pz-(z0+sz*u));
            if (d <= bd) { bd = d; best = (int)i; } x0 = x1; z0 = z1;
        }
    }
    return best;
}
inline void svPushUndo(SurveyorState& sv) {
    if (sv.undoStack.size() >= 25) sv.undoStack.erase(sv.undoStack.begin());
    sv.undoStack.push_back({sv.nodes, sv.segs, sv.nextId, sv.selNode, sv.selSeg});
}
inline bool svPopUndo(SurveyorState& sv) {
    if (sv.undoStack.empty()) return false;
    auto snap = std::move(sv.undoStack.back()); sv.undoStack.pop_back();
    sv.nodes = std::move(snap.nodes); sv.segs = std::move(snap.segs);
    sv.nextId = snap.nextId; sv.selNode = snap.selNode; sv.selSeg = snap.selSeg; sv.dirty = true; return true;
}
inline void svDeleteNode(SurveyorState& sv, int id) {
    sv.segs.erase(std::remove_if(sv.segs.begin(), sv.segs.end(), [id](const SvSeg& s){ return s.a==id || s.b==id; }), sv.segs.end());
    sv.nodes.erase(std::remove_if(sv.nodes.begin(), sv.nodes.end(), [id](const SvNode& n){ return n.id==id; }), sv.nodes.end());
    if (sv.selNode == id) sv.selNode = -1; sv.selSeg = -1; sv.dirty = true;
}
inline void svDeleteSegIdx(SurveyorState& sv, int idx) {
    if (idx < 0 || idx >= (int)sv.segs.size()) return;
    sv.segs.erase(sv.segs.begin() + idx); sv.selSeg = -1; sv.dirty = true;
}
struct Settings {
int aaMode = 1;      // 0=OFF, 1=FXAA, 2=MSAA 4X
int shadowQ = 3;     // 0=OFF, 1=512, 2=1024, 3=2048
int renderScale = 1; // 0=75%, 1=100%
int fogDist = 1;     // 0=DEKAT, 1=NORMAL, 2=JAUH
int detail = 1;      // 0=LOW, 1=HIGH
int fpsCap = 1;      // 0=30, 1=60
int unitMph = 0;     // 0=KM/H, 1=MPH
int soundOn = 1;     // 0=OFF, 1=ON
};
struct TrainDef {
const char* name;
const char* sub;
const char* spec;
int kind;
float maxKmh;
};
struct RouteDef {
    const char* name;
    const char* sub;
    const char* spec;
    bool hasLaa;
    float lim0, lim1, lim2;
    float sunDir[3], sunCol[3], skyHor[3], skyZen[3], groundCol[3];
    float fogMul;
    int treeStep;
};
constexpr int kTrainCount = 3;
constexpr int kRouteCount = 3;
extern const TrainDef kTrains[kTrainCount];
extern const RouteDef kRoutes[kRouteCount];
struct AppState {
int width = 1, height = 1;
ScreenMode screen = SCR_MENU;
ScreenMode prevScreen = SCR_MENU;
Settings cfg;
std::atomic<bool> cfgDirty{false};
int selectedTrain = 0, selectedRoute = 0, camMode = 0;
    int selectedMod = -1, modPage = 0;
int loadStep = 0;
float loadProg = 0.0f, loadFade = 0.0f;
float yaw = 2.42f, pitch = 0.24f, dist = 18.0f, menuAngle = 2.25f;
float ryYaw = 2.38f, ryPitch = 0.17f, ryDist = 21.0f;
float cabYaw = 0.0f, cabPitch = -0.04f;
int leverVal[5] = {2, 0, 0, 0, 0};
bool headlightOn = true;
float hornFlash = 0.0f;
std::atomic<bool> hornTrig{false};
std::atomic<int> clockH{0}, clockM{0};
float distMeters = 0.0f, speedMps = 0.0f;
float mrPsi = 136.0f, eqPsi = 90.0f, tpPsi = 90.0f, bcPsi = 0.0f, loadVal = 0.0f;
bool compOn = false;
int pressBtn = -1;
    SurveyorState sv;
};
extern AppState g_app;
GLuint compileShader(GLenum type, const char* src);
GLuint linkProgram(const char* vsSrc, const char* fsSrc);
void sceneInit();
void sceneRenderFrame(float dt);
void stepPhysics(float dt);
void resetTrainState();
float routeSpeedLimit(float distM);
void uiInit();
void uiUploadFont(const unsigned char* alpha, int w, int h, const float* advances, int advCount);
void uiDraw();
void uiProcessTouch(int action, int actionIdx, int count, const int* ids, const float* xs, const float* ys);
bool uiHandleBack();
