#include <jni.h>
#include "sim.h"
#include "trainz_mod.h"
#include <chrono>
#include <thread>
#include <vector>

const TrainDef kTrains[kTrainCount] = {
    {"KRL Komuter 01", "EMU Putih-Merah  ·  4 Gandar", "EMU 1500V DC  |  4 Gandar  |  Maks 90 KM/H", 0, 90.0f},
    {"KRL Ekspres 02", "EMU Perak-Biru  ·  4 Gandar", "EMU 1500V DC  |  4 Gandar  |  Maks 110 KM/H", 1, 110.0f},
    {"Lokomotif Diesel 03", "Diesel Merah-Hitam  ·  6 Gandar", "Diesel-Elektrik C-C  |  6 Gandar  |  Maks 100 KM/H", 2, 100.0f},
};

const RouteDef kRoutes[kRouteCount] = {
    {"Test Track 1067 mm", "Jalur Datar LAA - Siang", "1.6 km loop  |  1067 mm  |  LAA 1500V  |  50/70/80 KM/H",
     true, 70.0f, 50.0f, 80.0f, {0.58f,0.72f,0.38f}, {1.68f,1.56f,1.38f}, {0.68f,0.80f,0.94f}, {0.14f,0.37f,0.78f}, {0.30f,0.38f,0.22f}, 1.0f, 5},
    {"Lintas Pegunungan", "Non-LAA Sejuk - Berkabut", "1.6 km loop  |  1067 mm  |  Non-LAA  |  40/50/60 KM/H",
     false, 60.0f, 40.0f, 50.0f, {0.42f,0.68f,0.60f}, {1.45f,1.50f,1.52f}, {0.74f,0.82f,0.86f}, {0.28f,0.44f,0.62f}, {0.22f,0.34f,0.20f}, 1.85f, 7},
    {"Koridor Kota Sore", "Jalur LAA - Golden Hour", "1.6 km loop  |  1067 mm  |  LAA 1500V  |  50/70/90 KM/H",
     true, 70.0f, 50.0f, 90.0f, {0.78f,0.26f,0.56f}, {1.95f,1.18f,0.68f}, {0.92f,0.64f,0.42f}, {0.20f,0.30f,0.58f}, {0.32f,0.33f,0.24f}, 1.20f, 4},
};

AppState g_app;
static std::chrono::steady_clock::time_point g_lastFrame;

GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type); glShaderSource(s, 1, &src, nullptr); glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[1024]; glGetShaderInfoLog(s, sizeof(log), nullptr, log); LOGE("Shader: %s", log); }
    return s;
}
GLuint linkProgram(const char* vsSrc, const char* fsSrc) {
    GLuint vs = compileShader(GL_VERTEX_SHADER, vsSrc), fs = compileShader(GL_FRAGMENT_SHADER, fsSrc);
    GLuint p = glCreateProgram(); glAttachShader(p, vs); glAttachShader(p, fs); glLinkProgram(p);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { char log[1024]; glGetProgramInfoLog(p, sizeof(log), nullptr, log); LOGE("Link: %s", log); }
    glDeleteShader(vs); glDeleteShader(fs); return p;
}

extern "C" {

JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeInit(JNIEnv* env, jclass cls) {
    trainzSetJni(env, cls);
    trainzOnContextLost();
    sceneInit(); uiInit(); g_lastFrame = std::chrono::steady_clock::now();
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeResize(JNIEnv*, jclass, jint w, jint h) {
    g_app.width = (w > 0) ? w : 1; g_app.height = (h > 0) ? h : 1;
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeSetClock(JNIEnv*, jclass, jint h, jint m) {
    g_app.clockH = h; g_app.clockM = m;
}
JNIEXPORT jboolean JNICALL Java_dev_trainsim64_MainActivity_nativeConsumeHorn(JNIEnv*, jclass) {
    if (g_app.selectedMod >= 0 && trainzHasModHorn()) { g_app.hornTrig.store(false); return JNI_FALSE; }
    return g_app.hornTrig.exchange(false) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_dev_trainsim64_MainActivity_nativeConsumeSettingsDirty(JNIEnv*, jclass) {
    return g_app.cfgDirty.exchange(false) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jintArray JNICALL Java_dev_trainsim64_MainActivity_nativeGetSettings(JNIEnv* env, jclass) {
    const Settings& c = g_app.cfg;
    jint arr[8] = {c.aaMode, c.shadowQ, c.renderScale, c.fogDist, c.detail, c.fpsCap, c.unitMph, c.soundOn};
    jintArray out = env->NewIntArray(8); env->SetIntArrayRegion(out, 0, 8, arr); return out;
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeApplySettings(JNIEnv* env, jclass, jintArray jArr) {
    if (!jArr || env->GetArrayLength(jArr) < 8) return;
    jint a[8]; env->GetIntArrayRegion(jArr, 0, 8, a);
    g_app.cfg.aaMode = std::clamp(a[0], 0, 2); g_app.cfg.shadowQ = std::clamp(a[1], 0, 3);
    g_app.cfg.renderScale = std::clamp(a[2], 0, 1); g_app.cfg.fogDist = std::clamp(a[3], 0, 2);
    g_app.cfg.detail = std::clamp(a[4], 0, 1); g_app.cfg.fpsCap = std::clamp(a[5], 0, 1);
    g_app.cfg.unitMph = std::clamp(a[6], 0, 1); g_app.cfg.soundOn = std::clamp(a[7], 0, 1);
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeUploadFont(
        JNIEnv* env, jclass, jbyteArray jPx, jint w, jint h, jfloatArray jAdv) {
    if (!jPx || !jAdv) return;
    jsize pxLen = env->GetArrayLength(jPx), advLen = env->GetArrayLength(jAdv);
    std::vector<unsigned char> px(pxLen); std::vector<float> adv(advLen);
    env->GetByteArrayRegion(jPx, 0, pxLen, reinterpret_cast<jbyte*>(px.data()));
    env->GetFloatArrayRegion(jAdv, 0, advLen, adv.data());
    uiUploadFont(px.data(), w, h, adv.data(), advLen);
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeTouch(
        JNIEnv* env, jclass, jint action, jint aIdx, jint count, jintArray jIds, jfloatArray jXs, jfloatArray jYs) {
    if (count <= 0 || count > 10) return;
    int ids[10]; float xs[10], ys[10];
    env->GetIntArrayRegion(jIds, 0, count, ids); env->GetFloatArrayRegion(jXs, 0, count, xs); env->GetFloatArrayRegion(jYs, 0, count, ys);
    uiProcessTouch(action, aIdx, count, ids, xs, ys);
}
JNIEXPORT jboolean JNICALL Java_dev_trainsim64_MainActivity_nativeBackPressed(JNIEnv*, jclass) {
    return uiHandleBack() ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_dev_trainsim64_MainActivity_nativeRender(JNIEnv* env, jclass) {
    trainzSetEnv(env);
    trainzSyncAudio(g_app.leverVal[1], g_app.screen == SCR_DRIVE && g_app.selectedMod >= 0, g_app.selectedMod >= 0 && g_app.hornFlash > 0.05f, !g_app.cfg.soundOn);
    auto now = std::chrono::steady_clock::now();
    float dt = std::min(0.05f, std::chrono::duration<float>(now - g_lastFrame).count());
    g_lastFrame = now;
    trainzSetCamMode(g_app.camMode);
    trainzSetSimState(dt,g_app.headlightOn,g_app.leverVal[0],g_app.leverVal[1],g_app.leverVal[2],g_app.leverVal[3],g_app.leverVal[4]*5,g_app.speedMps,g_app.mrPsi,g_app.eqPsi,g_app.tpPsi,g_app.bcPsi,g_app.hornFlash>0.05f,g_app.screen==SCR_DRIVE);
    if (g_app.screen == SCR_LOADING) {
        if (g_app.loadStep == 0) {
            resetTrainState();
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glViewport(0, 0, g_app.width, g_app.height);
            glClearColor(0.04f, 0.06f, 0.09f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            g_app.loadProg = 0.20f; g_app.loadStep = 1;
        } else if (g_app.loadStep <= 4) {
            sceneRenderFrame(0.0f);
            g_app.loadProg = 0.38f + g_app.loadStep * 0.14f;
            g_app.loadStep++;
        } else {
            sceneRenderFrame(0.0f);
            glFinish();
            g_app.loadProg = 1.0f; g_app.loadFade = 1.0f;
            g_app.screen = SCR_DRIVE;
        }
    } else {
        stepPhysics(dt);
        sceneRenderFrame(dt);
        if (g_app.screen == SCR_DRIVE && g_app.loadFade > 0.0f) {
            float nf = g_app.loadFade - dt * 2.4f;
            g_app.loadFade = (nf > 0.0f) ? nf : 0.0f;
        }
    }
    uiDraw();
    if (g_app.cfg.fpsCap == 0 || g_app.screen == SCR_SURVEYOR) {
        auto elapsed = std::chrono::steady_clock::now() - now;
        auto target = std::chrono::milliseconds(33);
        if (elapsed < target) std::this_thread::sleep_for(target - elapsed);
    }
}

} // extern "C"
