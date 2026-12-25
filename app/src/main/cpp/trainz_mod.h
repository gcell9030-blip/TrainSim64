#pragma once
#include <GLES3/gl3.h>
#include <jni.h>
#include <string>
#include <vector>

struct TrainzModInfo {
    std::string dir, name, kuid, kind, meshFile, imStatus, hornKuid, engKuid, interiorKuid;
    std::string engSpecKuid, catClass;
    bool isLoco = false;
    int engineTag = -1;
    float massKg = 0.0f;
    int texTxtCount = 0, imgCount = 0;
};

void trainzSetJni(JNIEnv* env, jclass mainActivityCls);
void trainzOnContextLost();
void trainzSetCamMode(int mode);
void trainzSetEnv(JNIEnv* env);
void trainzScanAll();
const std::vector<TrainzModInfo>& trainzGetMods();
const char* trainzGetActiveDir();
const char* trainzGetActiveStatus();
const char* trainzGetActiveName();
bool trainzHasModHorn();
void trainzSyncAudio(int notch0to8, bool driving, bool hornHeld, bool muted);
void trainzRequestLoad(int traincarIdx);
void trainzConsistAdd(int traincarIdx);
void trainzConsistPop();
void trainzConsistReset();
void trainzToggleConsistView();
bool trainzIsConsistView();
int trainzGetConsistCount();
const char* trainzGetConsistSummary();
void trainzSetConsistFile(const char* path);
bool trainzConsistSave(const char* path = nullptr);
int trainzConsistLoad(const char* path = nullptr);
bool trainzGetEngineSpec(float& maxMps, float& accelMps2, float& decelMps2, float& dragK);
void trainzSetSimState(float dt, bool headlightOn, int rev02, int thr08, int dyn08, int trn04, int ind0100, float speedMps, float mrPsi, float eqPsi, float tpPsi, float bcPsi, bool hornOn, bool inDrive);
int trainzGetCabCamCount();
int trainzGetCabCamIdx();
bool trainzCycleCabCam();
bool trainzGetCabCam(float outPos3[3], float& outYaw, float& outPitch);
struct TrainzPose { float x=0, y=0, z=0, fx=0, fz=-1; };
void trainzSetPose(bool on, float x, float y, float z, float fx, float fz);
void trainzSetCarPoseFn(bool (*fn)(float zOff, TrainzPose& out));
void trainzDrawShadow(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz);
void trainzDrawMain(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, int shadowMode, bool studio, float yOff, float tz);

struct SceneryAssetInfo {
    std::string dir, name, imPath;
};
struct SceneryInstDraw {
    int assetIdx;
    float x, y, z, yawRad, scale;
    bool selected;
};
void sceneryScanAll();
const std::vector<SceneryAssetInfo>& sceneryGetAssets();
void sceneryDrawBatch(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, const SceneryInstDraw* insts, int count);
