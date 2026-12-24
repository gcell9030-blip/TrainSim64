#pragma once
#include <string>
#include <vector>

struct TrainzModInfo {
    std::string dir, name, kuid, kind, meshFile, imStatus;
    int texTxtCount = 0, imgCount = 0;
};

void trainzScanAll();
const std::vector<TrainzModInfo>& trainzGetMods();
const char* trainzGetActiveDir();
