#include "trainz_mod.h"
#include <android/log.h>
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <sys/stat.h>

#define TZLOG(...) __android_log_print(ANDROID_LOG_INFO, "TrainSim64", __VA_ARGS__)

namespace {
std::vector<TrainzModInfo> g_mods;
std::string g_activeDir = "/storage/emulated/0/TrainSim64/trains";

std::string lowStr(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}
std::string trimStr(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (unsigned char)s[a] <= ' ') a++;
    while (b > a && (unsigned char)s[b - 1] <= ' ') b--;
    return s.substr(a, b - a);
}
std::string unquote(std::string s) {
    s = trimStr(s);
    if (s.size() >= 2 && s.front() == '"' && s.back() == '"') s = s.substr(1, s.size() - 2);
    return trimStr(s);
}
bool endsWithCI(const std::string& s, const char* suf) {
    size_t n = std::strlen(suf);
    return s.size() >= n && lowStr(s.substr(s.size() - n)) == lowStr(suf);
}

std::string resolveCI(const std::string& baseDir, const std::string& rel) {
    std::string cur = baseDir, clean = rel;
    for (char& c : clean) if (c == '\\') c = '/';
    size_t pos = 0;
    while (pos < clean.size()) {
        size_t sl = clean.find('/', pos);
        std::string part = (sl == std::string::npos) ? clean.substr(pos) : clean.substr(pos, sl - pos);
        pos = (sl == std::string::npos) ? clean.size() : sl + 1;
        if (part.empty() || part == ".") continue;
        std::string direct = cur + "/" + part;
        struct stat st{};
        if (stat(direct.c_str(), &st) == 0) { cur = direct; continue; }
        DIR* d = opendir(cur.c_str());
        if (!d) return "";
        std::string want = lowStr(part), found;
        while (dirent* e = readdir(d)) {
            if (lowStr(e->d_name) == want) { found = cur + "/" + e->d_name; break; }
        }
        closedir(d);
        if (found.empty()) return "";
        cur = found;
    }
    return cur;
}

void parseConfig(const std::string& path, TrainzModInfo& m) {
    std::ifstream f(path);
    if (!f) return;
    std::string line;
    int depth = 0;
    bool first = true;
    while (std::getline(f, line)) {
        if (first && line.size() >= 3 && (unsigned char)line[0] == 0xEF && (unsigned char)line[1] == 0xBB && (unsigned char)line[2] == 0xBF)
            line.erase(0, 3);
        first = false;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        line = trimStr(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line == "{") { depth++; continue; }
        if (line == "}") { depth = std::max(0, depth - 1); continue; }
        bool openEnd = false;
        if (!line.empty() && line.back() == '{') { openEnd = true; line.pop_back(); line = trimStr(line); }
        size_t sp = 0;
        while (sp < line.size() && (unsigned char)line[sp] > ' ') sp++;
        std::string key = lowStr(line.substr(0, sp));
        std::string val = (sp < line.size()) ? trimStr(line.substr(sp)) : "";
        if (depth == 0) {
            if (key == "username" && !val.empty()) m.name = unquote(val);
            else if (key == "kuid" && !val.empty()) m.kuid = unquote(val);
            else if (key == "kind" && !val.empty()) m.kind = unquote(val);
        }
        if (key == "mesh" && m.meshFile.empty() && !val.empty()) {
            std::string mv = unquote(val);
            if (endsWithCI(mv, ".im") || endsWithCI(mv, ".pm") || endsWithCI(mv, ".trainzmesh")) m.meshFile = mv;
        }
        if (openEnd) depth++;
    }
}

std::string inspectIm(const std::string& path) {
    FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) return "im fail";
    std::fseek(fp, 0, SEEK_END);
    long sz = std::ftell(fp);
    std::fseek(fp, 0, SEEK_SET);
    uint8_t h[16] = {};
    size_t got = std::fread(h, 1, sizeof(h), fp);
    std::fclose(fp);
    if (got < 4) return "im short";
    if (std::memcmp(h, "JIMF", 4) == 0) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), "JIMF %ldKB", sz / 1024);
        TZLOG("IM %s -> %s hdr=%02X%02X%02X%02X %02X%02X%02X%02X", path.c_str(), buf, h[4],h[5],h[6],h[7],h[8],h[9],h[10],h[11]);
        return buf;
    }
    if (std::memcmp(h, "JPMF", 4) == 0) return "JPMF(PM)";
    char buf[48];
    std::snprintf(buf, sizeof(buf), "magic %02X%02X%02X%02X", h[0], h[1], h[2], h[3]);
    TZLOG("IM unknown %s -> %s", path.c_str(), buf);
    return buf;
}

void scanRoot(const char* rootDir) {
    DIR* d = opendir(rootDir);
    if (!d) return;
    g_activeDir = rootDir;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::string sub = std::string(rootDir) + "/" + e->d_name;
        struct stat st{};
        if (stat(sub.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) continue;
        std::string cfg = resolveCI(sub, "config.txt");
        TrainzModInfo info;
        info.dir = sub;
        info.name = e->d_name;
        info.imStatus = "no .im";
        if (!cfg.empty()) parseConfig(cfg, info);
        DIR* md = opendir(sub.c_str());
        std::string fallbackIm;
        if (md) {
            while (dirent* me = readdir(md)) {
                std::string fn = me->d_name;
                if (endsWithCI(fn, ".texture.txt")) info.texTxtCount++;
                else if (endsWithCI(fn, ".tga") || endsWithCI(fn, ".bmp") || endsWithCI(fn, ".png") || endsWithCI(fn, ".jpg") || endsWithCI(fn, ".jpeg") || endsWithCI(fn, ".texture")) info.imgCount++;
                else if (fallbackIm.empty() && (endsWithCI(fn, ".im") || endsWithCI(fn, ".pm") || endsWithCI(fn, ".trainzmesh"))) fallbackIm = fn;
            }
            closedir(md);
        }
        if (cfg.empty() && fallbackIm.empty()) continue;
        if (info.meshFile.empty()) info.meshFile = fallbackIm;
        if (!info.meshFile.empty()) {
            std::string imp = resolveCI(sub, info.meshFile);
            info.imStatus = imp.empty() ? "im miss" : inspectIm(imp);
        }
        TZLOG("Mod: %s | kind=%s | mesh=%s (%s) | texTxt=%d img=%d",
              info.name.c_str(), info.kind.c_str(), info.meshFile.c_str(), info.imStatus.c_str(), info.texTxtCount, info.imgCount);
        g_mods.push_back(info);
    }
    closedir(d);
}
} // namespace

void trainzScanAll() {
    g_mods.clear();
    const char* roots[] = {
        "/storage/emulated/0/TrainSim64/trains",
        "/storage/emulated/0/Download/TrainSim64/trains",
        "/storage/emulated/0/Android/data/dev.trainsim64/files/trains",
    };
    for (const char* r : roots) scanRoot(r);
    TZLOG("trainzScanAll done: %zu mod(s)", g_mods.size());
}

const std::vector<TrainzModInfo>& trainzGetMods() { return g_mods; }
const char* trainzGetActiveDir() { return g_activeDir.c_str(); }
