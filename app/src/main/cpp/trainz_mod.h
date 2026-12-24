#pragma once
#include <GLES3/gl3.h>
#include <jni.h>
#include <string>
#include <vector>

struct TrainzModInfo {
    std::string dir, name, kuid, kind, meshFile, imStatus;
    int texTxtCount = 0, imgCount = 0;
};

void trainzSetJni(JNIEnv* env, jclass mainActivityCls);
void trainzSetEnv(JNIEnv* env);
void trainzScanAll();
const std::vector<TrainzModInfo>& trainzGetMods();
const char* trainzGetActiveDir();
const char* trainzGetActiveStatus();
void trainzRequestLoad(int traincarIdx);
void trainzDrawShadow(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz);
void trainzDrawMain(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, int shadowMode, bool studio, float yOff, float tz);
