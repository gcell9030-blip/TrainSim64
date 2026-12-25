#pragma once
#include <GLES3/gl3.h>
#include <jni.h>
#include <string>
#include <vector>

struct TrainzModInfo {
    std::string dir, name, kuid, kind, meshFile, imStatus, hornKuid, engKuid, interiorKuid;
    int texTxtCount = 0, imgCount = 0;
};

void trainzSetJni(JNIEnv* env, jclass mainActivityCls);
void trainzSetEnv(JNIEnv* env);
void trainzScanAll();
const std::vector<TrainzModInfo>& trainzGetMods();
const char* trainzGetActiveDir();
const char* trainzGetActiveStatus();
const char* trainzGetActiveName();
bool trainzHasModHorn();
void trainzSyncAudio(int notch0to8, bool driving, bool hornHeld, bool muted);
void trainzRequestLoad(int traincarIdx);
int trainzGetCabCamCount();
int trainzGetCabCamIdx();
bool trainzCycleCabCam();
bool trainzGetCabCam(float outPos3[3], float& outYaw, float& outPitch);
void trainzDrawShadow(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz);
void trainzDrawMain(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, int shadowMode, bool studio, float yOff, float tz);
