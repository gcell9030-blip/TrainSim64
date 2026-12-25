#pragma once
#include <GLES3/gl3.h>
#include <android/log.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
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
struct SurveyorState {
    int tool = SV_SELECT;
    float camX = 0.0f, camZ = 0.0f;
    float yaw = 0.65f, pitch = 0.72f, dist = 68.0f;
    float cursorX = 0.0f, cursorZ = 0.0f;
    bool hasCursor = false;
    bool camOrbit = false;
    bool showGrid = true;
    bool snapGrid = true;
    bool dirty = false;
    int selNode = -1, selSeg = -1;
    char status[96] = "Mode Surveyor siap - Geser tanah / Tap cursor";
};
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
