#include "trainz_mod.h"
#include <cstdarg>
#include <android/log.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <sys/stat.h>
#include <unordered_map>
#define TZLOG(...) __android_log_print(ANDROID_LOG_INFO, "TrainSim64", __VA_ARGS__)
#define TZERR(...) __android_log_print(ANDROID_LOG_ERROR, "TrainSim64", __VA_ARGS__)
namespace {
JNIEnv* g_env = nullptr; jclass g_actCls = nullptr; jmethodID g_decodeMid = nullptr, g_audLoadMid = nullptr, g_audStateMid = nullptr;
jclass g_audCls = nullptr;
std::string g_curName, g_curCarDir, g_curHornDir, g_curEngDir;
bool g_curHasHorn = false;
std::vector<TrainzModInfo> g_allAssets, g_traincars;
std::unordered_map<std::string, std::string> g_kuidMap;
std::string g_activeDir = "/storage/emulated/0/TrainSim64/trains", g_status = "Belum ada mod dipilih";
struct Mat4 { float m[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; };
Mat4 m4Id() { return Mat4{}; }
Mat4 m4Mul(const Mat4& a, const Mat4& b) {
    Mat4 r; std::memset(r.m, 0, 64);
    for (int c=0;c<4;++c) for (int rw=0;rw<4;++rw) for (int k=0;k<4;++k) r.m[c*4+rw] += a.m[k*4+rw]*b.m[c*4+k];
    return r;
}
Mat4 m4Trans(float x, float y, float z) { Mat4 r=m4Id(); r.m[12]=x; r.m[13]=y; r.m[14]=z; return r; }
Mat4 m4RotX(float a) { Mat4 r=m4Id(); float c=std::cos(a), sn=std::sin(a); r.m[5]=c; r.m[6]=sn; r.m[9]=-sn; r.m[10]=c; return r; }
Mat4 m4RotY(float a) { Mat4 r=m4Id(); float c=std::cos(a), sn=std::sin(a); r.m[0]=c; r.m[2]=-sn; r.m[8]=sn; r.m[10]=c; return r; }
Mat4 m4RotZ(float a) { Mat4 r=m4Id(); float c=std::cos(a), sn=std::sin(a); r.m[0]=c; r.m[1]=sn; r.m[4]=-sn; r.m[5]=c; return r; }
Mat4 tzToGl(const Mat4& t) {
    Mat4 g=m4Id();
    g.m[0]=t.m[0];  g.m[1]=t.m[2];  g.m[2]=-t.m[1];
    g.m[4]=t.m[8];  g.m[5]=t.m[10]; g.m[6]=-t.m[9];
    g.m[8]=-t.m[4]; g.m[9]=-t.m[6]; g.m[10]=t.m[5];
    g.m[12]=t.m[12]; g.m[13]=t.m[14]; g.m[14]=-t.m[13];
    return g;
}
struct AttPt { Mat4 xf; };
struct CabCam { float pos[3] = {0,0,0}; float yaw = 0.0f, pitch = 0.0f; };
struct MeshPart {
    GLuint vao = 0, vbo = 0, ibo = 0, texId = 0; GLsizei indexCount = 0;
    bool hasTex = false; int alphaMode = 0;
    float opacity = 1.0f, baseCol[3] = {0.75f, 0.75f, 0.78f}, tyExtra = 0.0f, wheelRadius = 0.47f, wheelDir = 1.0f;
    bool isWheel = false;
    Mat4 glXf;
};
struct LoadedMod {
    bool flip180 = true;
    std::vector<CabCam> cabCams;
    int cabCamIdx = 0; int idx = -1, tris = 0; bool ready = false; std::vector<MeshPart> parts; std::vector<GLuint> textures; } g_cur;
int g_wantIdx = -1;
GLuint g_tzProg = 0;
GLint uTzVP=-1, uTzMod=-1, uTzLS=-1, uTzTex=-1, uTzShMap=-1, uTzHasTex=-1, uTzAlphaMode=-1, uTzStudio=-1, uTzShMode=-1;
GLint uTzOpacity=-1, uTzBaseCol=-1, uTzSunDir=-1, uTzSunCol=-1, uTzFogCol=-1, uTzFogD=-1, uTzCamPos=-1;
std::string lowStr(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
std::string trimStr(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (unsigned char)s[a] <= ' ') a++;
    while (b > a && (unsigned char)s[b - 1] <= ' ') b--;
    return s.substr(a, b - a);
}
std::string unquote(std::string s) { s = trimStr(s); if (s.size() >= 2 && s.front() == '"' && s.back() == '"') s = s.substr(1, s.size() - 2); return trimStr(s); }
bool endsWithCI(const std::string& s, const char* suf) { size_t n = std::strlen(suf); return s.size() >= n && lowStr(s.substr(s.size() - n)) == lowStr(suf); }
std::string normKuid(const std::string& raw) { std::string out; for (char c : lowStr(raw)) if (c!='<' && c!='>' && c!=' ' && c!='\t' && c!='"') out.push_back(c); return out; }
std::string baseName(const std::string& p) { size_t a = p.find_last_of("/\\"); return a == std::string::npos ? p : p.substr(a + 1); }
std::string dirName(const std::string& p) { size_t a = p.find_last_of("/\\"); return a == std::string::npos ? "" : p.substr(0, a); }
std::string stripExtCI(const std::string& fn, const char* ext) { return endsWithCI(fn, ext) ? fn.substr(0, fn.size() - std::strlen(ext)) : fn; }
uint32_t rdU32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }
float rdF32(const uint8_t* p) { float v; std::memcpy(&v, p, 4); return v; }
void indexDir(const std::string& root, const std::string& rel, std::unordered_map<std::string, std::string>& byB, std::unordered_map<std::string, std::string>& byR) {
    DIR* d = opendir((rel.empty() ? root : root + "/" + rel).c_str()); if (!d) return;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::string r = rel.empty() ? e->d_name : rel + "/" + e->d_name, fp = root + "/" + r;
        struct stat st{}; if (stat(fp.c_str(), &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) indexDir(root, r, byB, byR);
        else { std::string lb = lowStr(e->d_name); if (!byB.count(lb)) byB[lb] = fp; byR[lowStr(r)] = fp; }
    }
    closedir(d);
}
std::string findFile(const std::string& pDir, const std::string& ref, const std::unordered_map<std::string, std::string>& byB, const std::unordered_map<std::string, std::string>& byR) {
    if (ref.empty()) return "";
    std::string c = ref; for (char& ch : c) if (ch == '\\') ch = '/';
    auto ir = byR.find(lowStr(c)); if (ir != byR.end()) return ir->second;
    std::string bn = lowStr(baseName(c));
    if (!pDir.empty()) { if (DIR* d = opendir(pDir.c_str())) {
        std::string hit; while (dirent* e = readdir(d)) if (lowStr(e->d_name) == bn) { hit = pDir + "/" + e->d_name; break; }
        closedir(d); if (!hit.empty()) return hit;
    }}
    auto ib = byB.find(bn); return ib != byB.end() ? ib->second : "";
}
bool readAllBytes(const std::string& path, std::vector<uint8_t>& out) {
    FILE* fp = std::fopen(path.c_str(), "rb"); if (!fp) return false;
    std::fseek(fp, 0, SEEK_END); long sz = std::ftell(fp);
    if (sz <= 0 || sz > 64L * 1024L * 1024L) { std::fclose(fp); return false; }
    std::fseek(fp, 0, SEEK_SET); out.resize((size_t)sz);
    size_t got = std::fread(out.data(), 1, (size_t)sz, fp); std::fclose(fp); return got == (size_t)sz;
}
bool loadTga(const std::string& path, std::vector<uint8_t>& rgba, int& w, int& h, bool& anyTrans) {
    std::vector<uint8_t> d;
    if (!readAllBytes(path, d) || d.size() < 18) return false;
    uint8_t idLen = d[0], cmap = d[1], type = d[2], desc = d[17];
    w = d[12] | (d[13] << 8); h = d[14] | (d[15] << 8); int bpp = d[16];
    if (cmap || w <= 0 || h <= 0 || w > 4096 || h > 4096 || (bpp != 8 && bpp != 24 && bpp != 32)) return false;
    int pb = bpp / 8, total = w * h; size_t off = 18 + idLen; if (off >= d.size()) return false;
    std::vector<uint8_t> raw((size_t)total * 4, 255);
    auto setPx = [&](int i, const uint8_t* p) {
        if (bpp == 8) { raw[i*4] = raw[i*4+1] = raw[i*4+2] = p[0]; raw[i*4+3] = 255; }
        else { raw[i*4] = p[2]; raw[i*4+1] = p[1]; raw[i*4+2] = p[0]; raw[i*4+3] = (bpp == 32) ? p[3] : 255; }
    };
    if (type == 2 || type == 3) {
        if (off + (size_t)total * pb > d.size()) return false;
        for (int i = 0; i < total; ++i) setPx(i, d.data() + off + (size_t)i * pb);
    } else if (type == 10 || type == 11) {
        for (int i = 0; i < total && off < d.size();) {
            uint8_t pkt = d[off++]; int cnt = (pkt & 0x7F) + 1;
            if (pkt & 0x80) {
                if (off + pb > d.size()) return false;
                const uint8_t* px = d.data() + off; off += pb;
                for (int k = 0; k < cnt && i < total; ++k, ++i) setPx(i, px);
            } else {
                if (off + (size_t)cnt * pb > d.size()) return false;
                for (int k = 0; k < cnt && i < total; ++k, ++i) { setPx(i, d.data() + off); off += pb; }
            }
        }
    } else return false;
    rgba.resize((size_t)total * 4); anyTrans = false; bool top = (desc & 0x20) != 0;
    for (int y = 0; y < h; ++y) std::memcpy(rgba.data() + (size_t)y * w * 4, raw.data() + (size_t)(top ? y : h - 1 - y) * w * 4, (size_t)w * 4);
    if (bpp == 32) for (int i = 0; i < total; ++i) if (rgba[i*4+3] < 245) { anyTrans = true; break; }
    return true;
}
bool decodeImageFile(const std::string& path, int maxDim, std::vector<uint8_t>& rgba, int& w, int& h, bool& anyTrans) {
    if (endsWithCI(path, ".tga")) return loadTga(path, rgba, w, h, anyTrans);
    if (!g_env || !g_actCls || !g_decodeMid) return false;
    jstring jPath = g_env->NewStringUTF(path.c_str());
    jbyteArray arr = (jbyteArray)g_env->CallStaticObjectMethod(g_actCls, g_decodeMid, jPath, (jint)maxDim);
    g_env->DeleteLocalRef(jPath);
    if (!arr) return false;
    jsize len = g_env->GetArrayLength(arr);
    if (len < 8) { g_env->DeleteLocalRef(arr); return false; }
    uint8_t hdr[8]; g_env->GetByteArrayRegion(arr, 0, 8, (jbyte*)hdr);
    w = (int)rdU32(hdr); h = (int)rdU32(hdr + 4); size_t pxLen = (size_t)w * h * 4;
    if (w <= 0 || h <= 0 || (size_t)len < 8 + pxLen) { g_env->DeleteLocalRef(arr); return false; }
    rgba.resize(pxLen); g_env->GetByteArrayRegion(arr, 8, (jsize)pxLen, (jbyte*)rgba.data());
    g_env->DeleteLocalRef(arr); anyTrans = false; return true;
}
struct TexInfo { GLuint id = 0; bool ok = false, hasAlpha = false; int alphaHint = 0; };
TexInfo loadTrainzTex(const std::string& matTexPath, const std::string& imDir,
    const std::unordered_map<std::string, std::string>& byB, const std::unordered_map<std::string, std::string>& byR,
    std::unordered_map<std::string, TexInfo>& cache) {
    std::string stem = stripExtCI(baseName(matTexPath), ".texture"), key = lowStr(imDir + "|" + stem);
    auto it = cache.find(key); if (it != cache.end()) return it->second;
    TexInfo out; std::string primary, alphaFile; bool tileS = true, tileT = true;
    std::string txtPath = findFile(imDir, stem + ".texture.txt", byB, byR);
    if (!txtPath.empty()) {
        std::ifstream f(txtPath); std::string line, td = dirName(txtPath);
        while (std::getline(f, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            line = trimStr(line); size_t eq = line.find('='); if (eq == std::string::npos) continue;
            std::string k = lowStr(trimStr(line.substr(0, eq))), v = trimStr(line.substr(eq + 1));
            if (k == "primary") primary = findFile(td, v, byB, byR);
            else if (k == "alpha") alphaFile = findFile(td, v, byB, byR);
            else if (k == "alphahint") { std::string lv = lowStr(v); out.alphaHint = lv.find("semi") != std::string::npos ? 2 : (lv.find("mask") != std::string::npos ? 1 : 0); }
            else if (k == "tile") { std::string lv = lowStr(v); tileS = lv.find('s') != std::string::npos; tileT = lv.find('t') != std::string::npos; }
        }
    } else for (const char* ex : {".tga", ".png", ".jpg", ".jpeg", ".bmp"}) {
        std::string f = findFile(imDir, stem + ex, byB, byR); if (!f.empty()) { primary = f; break; }
    }
    if (primary.empty()) { cache[key] = out; return out; }
    std::vector<uint8_t> rgba; int w = 0, h = 0; bool anyTrans = false;
    if (!decodeImageFile(primary, 512, rgba, w, h, anyTrans)) { cache[key] = out; return out; }
    if (!alphaFile.empty() && lowStr(alphaFile) != lowStr(primary)) {
        std::vector<uint8_t> argba; int aw = 0, ah = 0; bool aT = false;
        if (decodeImageFile(alphaFile, 512, argba, aw, ah, aT) && aw > 0 && ah > 0)
            for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
                uint8_t a = argba[((size_t)(ah==h?y:y*ah/h)*aw + (aw==w?x:x*aw/w))*4];
                rgba[((size_t)y*w+x)*4+3] = a; if (a < 245) anyTrans = true;
            }
    }
    out.hasAlpha = anyTrans; if (anyTrans && out.alphaHint == 0) out.alphaHint = 1;
    GLuint tid = 0; glGenTextures(1, &tid); glBindTexture(GL_TEXTURE_2D, tid);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, tileS ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, tileT ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4); glBindTexture(GL_TEXTURE_2D, 0);
    out.id = tid; out.ok = true; g_cur.textures.push_back(tid); cache[key] = out; return out;
}
void parseAtch(const uint8_t* p, size_t sz, std::unordered_map<std::string, AttPt>& out) {
    if (sz < 8) return;
    uint32_t ver = rdU32(p), cnt = rdU32(p + 4);
    if (ver < 100 || ver > 105) return;
    size_t off = 8;
    if (cnt > 4096) cnt = 4096;
    for (uint32_t i = 0; i < cnt && off + 4 <= sz; ++i) {
        uint32_t nlen = rdU32(p + off); off += 4;
        size_t adv = ((size_t)nlen + 3u) & ~3u;
        if (nlen > 256 || (uint64_t)off + (uint64_t)adv + 48ULL > (uint64_t)sz) break;
        std::string nm((const char*)(p + off), nlen);
        while (!nm.empty() && nm.back() == '\0') nm.pop_back();
        off += adv;
        AttPt a; a.xf = m4Id();
        float f[12]; bool okF = true;
        for (int k = 0; k < 12; ++k) { f[k] = rdF32(p + off + k * 4); if (!std::isfinite(f[k])) okF = false; }
        off += 48;
        if (!okF) continue;
        a.xf.m[0]=f[0]; a.xf.m[1]=f[1]; a.xf.m[2]=f[2];
        a.xf.m[4]=f[3]; a.xf.m[5]=f[4]; a.xf.m[6]=f[5];
        a.xf.m[8]=f[6]; a.xf.m[9]=f[7]; a.xf.m[10]=f[8];
        a.xf.m[12]=f[9]; a.xf.m[13]=f[10]; a.xf.m[14]=f[11];
        std::string ln = lowStr(nm);
        size_t sl = ln.find_last_of('/');
        if (!ln.empty()) {
            out[sl == std::string::npos ? ln : ln.substr(sl + 1)] = a;
            out[ln] = a;
        }
    }
}
static int g_deferFrames = 0;
static void tzFileLog(const char* fmt, ...) {
    char buf[512];
    va_list ap; va_start(ap, fmt); std::vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
    FILE* f = std::fopen("/storage/emulated/0/TrainSim64/trainz_debug.log", "a");
    if (f) { std::fprintf(f, "%s\n", buf); std::fclose(f); }
}
void parseSkelNode(const uint8_t* p, size_t sz, size_t& off, const Mat4& parentXf,
                   std::unordered_map<std::string, Mat4>& out, int depth, int& budget) {
    if (depth > 32 || budget <= 0 || off + 8 > sz) { off = sz; return; }
    const uint8_t* tag = p + off;
    uint32_t bsz = rdU32(p + off + 4);
    if ((uint64_t)off + 8ULL + (uint64_t)bsz > (uint64_t)sz) { off = sz; return; }
    const uint8_t* bp = p + off + 8;
    off += 8 + (size_t)bsz;
    if (std::memcmp(tag, "BONE", 4) != 0 || bsz < 16) return;
    budget--;
    size_t bo = 0;
    uint32_t ver = rdU32(bp + bo); bo += 4;
    if (ver != 100 || bo + 4 > bsz) return;
    uint32_t nlen = rdU32(bp + bo); bo += 4;
    size_t adv = ((size_t)nlen + 3u) & ~3u;
    if (nlen > 256 || (uint64_t)bo + (uint64_t)adv + 32ULL > (uint64_t)bsz) return;
    std::string nm((const char*)(bp + bo), nlen);
    while (!nm.empty() && nm.back() == '\0') nm.pop_back();
    bo += adv;

    Mat4 loc = m4Id();
    float px = rdF32(bp + bo + 0), py = rdF32(bp + bo + 4), pz = rdF32(bp + bo + 8);
    float qx = rdF32(bp + bo + 12), qy = rdF32(bp + bo + 16), qz = rdF32(bp + bo + 20), qw = rdF32(bp + bo + 24);
    if (std::isfinite(px) && std::isfinite(py) && std::isfinite(pz)) {
        loc.m[12] = px; loc.m[13] = py; loc.m[14] = pz;
    }
    if (std::isfinite(qx) && std::isfinite(qy) && std::isfinite(qz) && std::isfinite(qw)) {
        float ql = qx*qx + qy*qy + qz*qz + qw*qw;
        if (ql > 0.25f && ql < 4.0f) {
            float inv = 1.0f / std::sqrt(ql);
            qx*=inv; qy*=inv; qz*=inv; qw*=inv;
            float xx=qx*qx, yy=qy*qy, zz=qz*qz, xy=qx*qy, xz=qx*qz, yz=qy*qz, wx=qw*qx, wy=qw*qy, wz=qw*qz;
            loc.m[0]=1.0f-2.0f*(yy+zz); loc.m[1]=2.0f*(xy+wz);      loc.m[2]=2.0f*(xz-wy);
            loc.m[4]=2.0f*(xy-wz);      loc.m[5]=1.0f-2.0f*(xx+zz); loc.m[6]=2.0f*(yz+wx);
            loc.m[8]=2.0f*(xz+wy);      loc.m[9]=2.0f*(yz-wx);      loc.m[10]=1.0f-2.0f*(xx+yy);
        }
    }
    bo += 28;
    uint32_t nChild = rdU32(bp + bo); bo += 4;
    Mat4 world = m4Mul(parentXf, loc);
    if (!nm.empty()) out[lowStr(nm)] = world;
    if (nChild > 512) nChild = 512;
    for (uint32_t ci = 0; ci < nChild && bo + 8 <= bsz && budget > 0; ++ci) {
        size_t prev = bo;
        parseSkelNode(bp, bsz, bo, world, out, depth + 1, budget);
        if (bo <= prev) break;
    }
}
void parseSkel(const uint8_t* p, size_t sz, std::unordered_map<std::string, Mat4>& out) {
    if (sz < 12 || rdU32(p) != 100) return;
    size_t off = 4; int budget = 2048;
    while (off + 8 <= sz && budget > 0) {
        size_t prev = off;
        parseSkelNode(p, sz, off, m4Id(), out, 0, budget);
        if (off <= prev) break;
    }
}
void loadImFile(const std::string& path,
    const std::unordered_map<std::string, std::string>& byB, const std::unordered_map<std::string, std::string>& byR,
    std::unordered_map<std::string, TexInfo>& texCache, const Mat4& worldTz, bool isBogey,
    std::unordered_map<std::string, AttPt>* attOut, std::unordered_map<std::string, AttPt>* attGlob,
    bool skipTinyFlat, float animDist = 0.0f, float wheelDir = 1.0f) {
    std::vector<uint8_t> b;
    if (!readAllBytes(path, b) || b.size() < 16 || std::memcmp(b.data(),"JIRF",4) || std::memcmp(b.data()+8,"IDXM",4)) {
        tzFileLog("IM SKIP (bukan JIRF/IDXM valid): %s", baseName(path).c_str());
        return;
    }
    std::string imDir = dirName(path); float minZ = 0, maxZ = 1; bool hasInfo = false;
    std::unordered_map<std::string, Mat4> boneMap;

    for (size_t pos = 12; pos + 8 <= b.size();) {
        const uint8_t* tag = b.data() + pos; uint32_t sz = rdU32(b.data() + pos + 4);
        if ((uint64_t)pos + 8ULL + (uint64_t)sz > (uint64_t)b.size()) break;
        const uint8_t* pay = b.data() + pos + 8; pos += 8 + (size_t)sz;
        if (!std::memcmp(tag, "INFO", 4) && sz >= 68) {
            float z0 = rdF32(pay + 52), z1 = rdF32(pay + 64);
            if (std::isfinite(z0) && std::isfinite(z1)) { minZ = z0; maxZ = z1; hasInfo = true; }
        } else if (!std::memcmp(tag, "SKEL", 4)) {
            parseSkel(pay, sz, boneMap);
        } else if (!std::memcmp(tag, "ATCH", 4)) {
            if (attOut) parseAtch(pay, sz, *attOut);
            if (attGlob) parseAtch(pay, sz, *attGlob);
        }
    }
    if (isBogey) {
        tzFileLog("BOGEY SKEL %s bones=%d minZ=%.2f maxZ=%.2f", baseName(path).c_str(), (int)boneMap.size(), minZ, maxZ);
        for (const auto& kv : boneMap)
            if (kv.first.find("roda") != std::string::npos || kv.first.find("wheel") != std::string::npos || kv.first == "b.r.main")
                tzFileLog("  BONE %s -> (%.3f, %.3f, %.3f)", kv.first.c_str(), kv.second.m[12], kv.second.m[13], kv.second.m[14]);
    }

    size_t startPart = g_cur.parts.size(); int fileTris = 0, skipGeom = 0;
    for (size_t pos = 12; pos + 8 <= b.size();) {
        const uint8_t* tag = b.data() + pos; uint32_t sz = rdU32(b.data() + pos + 4);
        if ((uint64_t)pos + 8ULL + (uint64_t)sz > (uint64_t)b.size()) break;
        const uint8_t* pay = b.data() + pos + 8; pos += 8 + (size_t)sz;
        if (std::memcmp(tag, "CHNK", 4) != 0 || sz <= 16) continue;
        std::string diffTex; float opacity = 1.0f, bc[3] = {0.8f, 0.8f, 0.82f};
        bool hasMat = false, hasGeom = false; size_t gOff = 0, gSz = 0;
        for (size_t sp = 8; sp + 8 <= sz;) {
            const uint8_t* st = pay + sp; uint32_t ss = rdU32(pay + sp + 4);
            if ((uint64_t)sp + 8ULL + (uint64_t)ss > (uint64_t)sz) break;
            const uint8_t* subp = pay + sp + 8;
            if (!std::memcmp(st, "MATL", 4) && ss >= 16) {
                uint32_t mver = rdU32(subp), nlen = rdU32(subp + 4);
                size_t adv = ((size_t)nlen + 3u) & ~3u;
                if (mver == 103 && nlen <= 512 && (uint64_t)8 + (uint64_t)adv + 64ULL <= (uint64_t)ss) {
                    size_t mp = 8 + adv; uint32_t nProps = rdU32(subp + mp); mp += 4;
                    if (nProps == 0 && (uint64_t)mp + 60ULL <= (uint64_t)ss) {
                        mp += 4;
                        float op = rdF32(subp + mp); if (std::isfinite(op)) opacity = std::clamp(op, 0.0f, 1.0f);
                        mp += 16;
                        for (int c = 0; c < 3; ++c) {
                            float cv = rdF32(subp + mp + c * 4);
                            if (std::isfinite(cv)) bc[c] = std::clamp(cv, 0.0f, 1.0f);
                        }
                        mp += 40;
                        if (mp + 4 <= ss) {
                            uint32_t nTex = rdU32(subp + mp); mp += 4; std::string firstTex;
                            if (nTex > 32) nTex = 32;
                            for (uint32_t ti = 0; ti < nTex && mp + 8 <= ss; ++ti) {
                                uint32_t tType = rdU32(subp + mp), tLen = rdU32(subp + mp + 4); mp += 8;
                                size_t tAdv = ((size_t)tLen + 3u) & ~3u;
                                if (tLen > 1024 || (uint64_t)mp + (uint64_t)tAdv + 4ULL > (uint64_t)ss) break;
                                std::string tp((const char*)(subp + mp), tLen);
                                while (!tp.empty() && tp.back() == '\0') tp.pop_back();
                                mp += tAdv + 4;
                                if (tType == 0 && firstTex.empty()) firstTex = tp;
                                if (tType == 1 && diffTex.empty()) diffTex = tp;
                            }
                            if (diffTex.empty()) diffTex = firstTex;
                        }
                        hasMat = true;
                    }
                } else if (mver != 103) {
                    tzFileLog("MATL mver=%u tidak didukung di %s", mver, baseName(path).c_str());
                }
            } else if (!std::memcmp(st, "GEOM", 4) && ss >= 40) {
                hasGeom = true; gOff = sp + 8; gSz = ss;
            }
            sp += 8 + (size_t)ss;
        }
        if (!hasGeom) continue;
        const uint8_t* gp = pay + gOff;
        uint32_t gv=rdU32(gp), pr=rdU32(gp+4), nV=rdU32(gp+16), nT=rdU32(gp+20), nI=rdU32(gp+24), nF=rdU32(gp+28), nB=rdU32(gp+32), bL=rdU32(gp+36);
        uint64_t vO = 40ULL + (((uint64_t)bL + 3ULL) & ~3ULL);
        uint64_t iO = vO + (uint64_t)nV * 20ULL;
        uint64_t vnO = iO + (uint64_t)nI * 2ULL + (uint64_t)nF * 12ULL;
        if (gv != 201 || pr != 4 || nB != 0 || !nV || nV > 65535 || nI < 3 || nI > 600000 || bL > 512 || vnO + (uint64_t)nV * 12ULL > (uint64_t)gSz) {
            skipGeom++;
            if (skipGeom <= 3) tzFileLog("GEOM skip %s gv=%u pr=%u nB=%u nV=%u nI=%u", baseName(path).c_str(), gv, pr, nB, nV, nI);
            continue;
        }
        std::vector<float> verts((size_t)nV * 8);
        float wMinY = 1e9f, wMaxY = -1e9f;
        for (uint32_t vi = 0; vi < nV; ++vi) {
            const uint8_t *vp = gp + vO + (size_t)vi * 20, *np = gp + vnO + (size_t)vi * 12;
            float vx=rdF32(vp), vy=rdF32(vp+4), vz=rdF32(vp+8);
            float nx=rdF32(np), ny=rdF32(np+4), nz=rdF32(np+8);
            float tu=rdF32(vp+12), tv=rdF32(vp+16);
            if (!std::isfinite(vx)||!std::isfinite(vy)||!std::isfinite(vz)) { vx=vy=vz=0; }
            if (!std::isfinite(nx)||!std::isfinite(ny)||!std::isfinite(nz)) { nx=0; ny=0; nz=1; }
            if (!std::isfinite(tu)||!std::isfinite(tv)) { tu=tv=0; }
            verts[vi*8]=vx; verts[vi*8+1]=vz; verts[vi*8+2]=-vy;
            verts[vi*8+3]=nx; verts[vi*8+4]=nz; verts[vi*8+5]=-ny;
            verts[vi*8+6]=tu; verts[vi*8+7]=tv;
            if (vz < wMinY) wMinY = vz;
            if (vz > wMaxY) wMaxY = vz;
        }
        uint32_t useI = (nI / 3u) * 3u;
        std::vector<uint16_t> idx(useI);
        std::memcpy(idx.data(), gp + iO, (size_t)useI * 2);
        bool badIdx = false;
        for (uint32_t ii = 0; ii < useI; ++ii) if (idx[ii] >= nV) { badIdx = true; break; }
        if (badIdx) { skipGeom++; continue; }

        std::string boneName;
        if (bL > 0 && bL <= 256 && 40ULL + bL <= gSz) {
            boneName.assign((const char*)(gp + 40), bL);
            while (!boneName.empty() && boneName.back() == '\0') boneName.pop_back();
            boneName = lowStr(boneName);
        }
        Mat4 partTz = worldTz;
        if (!boneName.empty()) {
            auto ib = boneMap.find(boneName);
            if (ib != boneMap.end()) partTz = m4Mul(worldTz, ib->second);
        }
        MeshPart pt; pt.indexCount = (GLsizei)useI; pt.opacity = opacity; pt.glXf = tzToGl(partTz);
        if (isBogey && !boneName.empty() &&
            (boneName.find("roda") != std::string::npos || boneName.find("wheel") != std::string::npos || boneName.find("axle") != std::string::npos)) {
            pt.isWheel = true;
            float geoR = (wMaxY > wMinY + 0.1f) ? (wMaxY - wMinY) * 0.5f : 0.47f;
            pt.wheelRadius = (animDist > 0.2f) ? (animDist / 6.2831853f) : geoR;
            pt.wheelDir = wheelDir;
        }
        pt.baseCol[0]=bc[0]; pt.baseCol[1]=bc[1]; pt.baseCol[2]=bc[2];
        if (hasMat && !diffTex.empty()) {
            TexInfo ti = loadTrainzTex(diffTex, imDir, byB, byR, texCache);
            if (ti.ok) {
                pt.texId = ti.id; pt.hasTex = true;
                pt.alphaMode = (opacity < 0.96f || ti.alphaHint == 2) ? 2 : (ti.hasAlpha && ti.alphaHint == 1 ? 1 : 0);
            }
        } else if (opacity < 0.96f) pt.alphaMode = 2;
        glGenVertexArrays(1, &pt.vao); glGenBuffers(1, &pt.vbo); glGenBuffers(1, &pt.ibo);
        glBindVertexArray(pt.vao); glBindBuffer(GL_ARRAY_BUFFER, pt.vbo);
        glBufferData(GL_ARRAY_BUFFER, verts.size()*sizeof(float), verts.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, pt.ibo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size()*sizeof(uint16_t), idx.data(), GL_STATIC_DRAW);
        glEnableVertexAttribArray(0); glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,32,(void*)0);
        glEnableVertexAttribArray(1); glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,32,(void*)12);
        glEnableVertexAttribArray(2); glVertexAttribPointer(2,2,GL_FLOAT,GL_FALSE,32,(void*)24);
        glBindVertexArray(0);
        g_cur.parts.push_back(pt); fileTris += (int)nT;
    }
    if (skipTinyFlat && hasInfo && (maxZ - minZ) < 0.05f && fileTris <= 2) {
        for (size_t i = startPart; i < g_cur.parts.size(); ++i) {
            glDeleteVertexArrays(1,&g_cur.parts[i].vao);
            glDeleteBuffers(1,&g_cur.parts[i].vbo);
            glDeleteBuffers(1,&g_cur.parts[i].ibo);
        }
        g_cur.parts.resize(startPart); return;
    }
    if (isBogey && boneMap.empty() && hasInfo && minZ < -0.15f && minZ > -0.75f)
        for (size_t i = startPart; i < g_cur.parts.size(); ++i) g_cur.parts[i].tyExtra += -minZ;
    g_cur.tris += fileTris;
    TZLOG("IM loaded %s tris=%d bones=%d minZ=%.2f maxZ=%.2f", baseName(path).c_str(), fileTris, (int)boneMap.size(), minZ, maxZ);
}
struct CfgMesh { std::string key, mesh, meshAsset, att, attParent; bool autoCreate = false; float pos[3]={0,0,0}, ori[3]={0,0,0}; };
struct CfgBog { int slot = 0; bool rev = false; std::string kuid; };
static std::string stripTzLineComment(const std::string& in) {
    bool inQ = false;
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '"') inQ = !inQ;
        else if (!inQ && in[i] == '/' && i + 1 < in.size() && in[i+1] == '/') return in.substr(0, i);
    }
    return in;
}
void parseConfigMeta(const std::string& path, TrainzModInfo& m) {
    std::ifstream f(path); if (!f) return; std::string line; int depth = 0; bool first = true;
    while (std::getline(f, line)) {
        if (first && line.size()>=3 && (unsigned char)line[0]==0xEF && (unsigned char)line[1]==0xBB && (unsigned char)line[2]==0xBF) line.erase(0,3);
        first = false; if (!line.empty() && line.back()=='\r') line.pop_back();
        line = trimStr(stripTzLineComment(line));
        if (line.empty() || line[0]=='#' || line[0]==';') continue;
        if (line=="{") { depth++; continue; } if (line=="}") { depth = std::max(0, depth-1); continue; }
        if (line.find('{') != std::string::npos && line.find('}') != std::string::npos) continue;
        bool oe = (line.back()=='{'); if (oe) { line.pop_back(); line = trimStr(line); }
        size_t sp = 0; while (sp < line.size() && (unsigned char)line[sp] > ' ') sp++;
        std::string k = lowStr(unquote(line.substr(0, sp))), v = sp < line.size() ? trimStr(line.substr(sp)) : "";
        if (depth == 0) {
            if (k=="username" && !v.empty()) m.name=unquote(v);
            else if (k=="kuid" && !v.empty()) m.kuid=normKuid(v);
            else if (k=="kind" && !v.empty()) m.kind=lowStr(unquote(v));
            else if (k=="hornsound" && !v.empty()) m.hornKuid=normKuid(v);
            else if (k=="enginesound" && !v.empty()) m.engKuid=normKuid(v);
            else if (k=="interior" && !v.empty()) m.interiorKuid=normKuid(v);
        }
        if (k=="mesh" && m.meshFile.empty() && !v.empty() && endsWithCI(unquote(v), ".im")) m.meshFile = unquote(v);
        if (oe) depth++;
    }
}
void parseConfigFull(const std::string& path, std::vector<CfgMesh>& meshes, std::vector<CfgBog>& bogeys) {
    auto parseVec3 = [](const std::string& raw, float out[3]) {
        const char* q = raw.c_str();
        for (int i=0;i<3 && *q;++i) {
            while (*q==' '||*q=='\t'||*q==',') q++;
            char* end=nullptr; float val=std::strtof(q,&end); if (end==q) break;
            if (std::isfinite(val)) out[i]=val;
            q=end;
        }
    };
    std::ifstream f(path); if (!f) return; std::string line, sec, prev; int depth=0, sDep=-1, eDep=-1;
    CfgMesh cm; CfgBog cb; bool first = true;
    auto onOpen = [&](const std::string& tokRaw) {
        std::string tok = lowStr(unquote(trimStr(tokRaw)));
        if (depth==0 && (tok=="mesh-table" || tok=="bogeys")) { sec = tok; sDep = depth; }
        else if (!sec.empty() && depth==sDep+1) {
            eDep = depth; cm = CfgMesh{}; cm.key = tok; cb = CfgBog{};
            if (sec=="bogeys") cb.slot = std::atoi(tok.c_str());
        }
        depth++;
    };
    auto onClose = [&]() {
        depth = std::max(0, depth-1);
        if (!sec.empty() && depth==eDep) {
            if (sec=="mesh-table" && !cm.mesh.empty()) meshes.push_back(cm);
            else if (sec=="bogeys" && !cb.kuid.empty()) bogeys.push_back(cb);
            eDep = -1;
        } else if (!sec.empty() && depth==sDep) { sec.clear(); sDep = -1; }
    };
    while (std::getline(f, line)) {
        if (first && line.size()>=3 && (unsigned char)line[0]==0xEF && (unsigned char)line[1]==0xBB && (unsigned char)line[2]==0xBF) line.erase(0,3);
        first = false; if (!line.empty() && line.back()=='\r') line.pop_back();
        line = trimStr(stripTzLineComment(line));
        if (line.empty() || line[0]=='#' || line[0]==';') continue;
        if (line.find('{') != std::string::npos && line.find('}') != std::string::npos) {
            size_t lb = line.find('{'), rb = line.rfind('}');
            if (rb > lb) {
                std::string hd = trimStr(line.substr(0, lb));
                std::string mid = trimStr(line.substr(lb + 1, rb - lb - 1));
                onOpen(hd.empty() ? prev : hd);
                if (!mid.empty()) {
                    size_t sp = 0; while (sp < mid.size() && (unsigned char)mid[sp] > ' ') sp++;
                    std::string k = lowStr(unquote(mid.substr(0, sp))), v = sp < mid.size() ? unquote(mid.substr(sp)) : "";
                    if (sec=="mesh-table" && depth==eDep+1) {
                        if (k=="mesh") cm.mesh=v; else if (k=="mesh-asset") cm.meshAsset=normKuid(v);
                        else if (k=="att") cm.att=lowStr(v); else if (k=="att-parent") cm.attParent=lowStr(v);
                        else if (k=="auto-create") cm.autoCreate=(v=="1"||lowStr(v)=="true");
                    } else if (sec=="bogeys" && depth==eDep+1) {
                        if (k=="bogey") cb.kuid=normKuid(v); else if (k=="reversed") cb.rev=(v=="1");
                    }
                }
                onClose(); continue;
            }
        }
        if (line=="{") { onOpen(prev); prev.clear(); continue; }
        if (line=="}") { onClose(); continue; }
        if (line.back()=='{') { onOpen(line.substr(0, line.size()-1)); prev.clear(); continue; }
        size_t sp = 0; while (sp < line.size() && (unsigned char)line[sp] > ' ') sp++;
        std::string k = lowStr(unquote(line.substr(0, sp))), v = sp < line.size() ? unquote(line.substr(sp)) : "";
        if (v.empty()) { prev = k; continue; }
        prev.clear();
        if (sec=="mesh-table" && depth==eDep+1) {
            if (k=="mesh") cm.mesh=v; else if (k=="mesh-asset") cm.meshAsset=normKuid(v);
            else if (k=="att") cm.att=lowStr(v); else if (k=="att-parent") cm.attParent=lowStr(v);
            else if (k=="position") parseVec3(v, cm.pos); else if (k=="orientation") parseVec3(v, cm.ori);
            else if (k=="auto-create") cm.autoCreate=(v=="1"||lowStr(v)=="true");
        } else if (sec=="bogeys" && depth==eDep+1) {
            if (k=="bogey") cb.kuid=normKuid(v); else if (k=="reversed") cb.rev=(v=="1");
        }
    }
}
void parseInteriorCams(const std::string& cfgPath, std::vector<CabCam>& outCams, int& outDef) {
    outCams.clear(); outDef = 0;
    std::ifstream f(cfgPath); if (!f) return;
    std::string line, prev; int depth = 0, clDep = -1; bool first = true;
    std::vector<std::pair<int, CabCam>> tmp;
    while (std::getline(f, line)) {
        if (first && line.size()>=3 && (unsigned char)line[0]==0xEF && (unsigned char)line[1]==0xBB && (unsigned char)line[2]==0xBF) line.erase(0,3);
        first = false; if (!line.empty() && line.back()=='\r') line.pop_back();
        line = trimStr(stripTzLineComment(line));
        if (line.empty() || line[0]=='#' || line[0]==';') continue;
        if (line=="{") { if (depth==0 && prev=="cameralist") clDep = 0; depth++; prev.clear(); continue; }
        if (line=="}") { depth = std::max(0, depth-1); if (depth==clDep) clDep = -1; continue; }
        if (line.back()=='{') {
            std::string tok = lowStr(unquote(trimStr(line.substr(0, line.size()-1))));
            if (depth==0 && tok=="cameralist") clDep = 0;
            depth++; prev.clear(); continue;
        }
        size_t sp = 0; while (sp < line.size() && (unsigned char)line[sp] > ' ') sp++;
        std::string k = lowStr(unquote(line.substr(0, sp))), v = sp < line.size() ? unquote(line.substr(sp)) : "";
        if (v.empty()) { prev = k; continue; }
        prev.clear();
        if (depth==0 && k=="cameradefault") outDef = std::atoi(v.c_str());
        else if (clDep==0 && depth==1 && k.rfind("camera", 0)==0) {
            int idx = std::atoi(k.c_str() + 6);
            float vals[5] = {0,0,0,0,0}; int got = 0; const char* q = v.c_str();
            for (int i = 0; i < 5 && *q; ++i) {
                while (*q==' '||*q=='\t'||*q==',') q++;
                char* end = nullptr; float fv = std::strtof(q, &end);
                if (end == q) break;
                if (std::isfinite(fv)) vals[i] = fv;
                q = end; got++;
            }
            if (got >= 3) {
                CabCam cc; cc.pos[0]=vals[0]; cc.pos[1]=vals[1]; cc.pos[2]=vals[2];
                cc.yaw=vals[3]; cc.pitch=vals[4]; tmp.push_back({idx, cc});
            }
        }
    }
    std::sort(tmp.begin(), tmp.end(), [](const auto& a, const auto& b){ return a.first < b.first; });
    for (auto& kv : tmp) outCams.push_back(kv.second);
}
void freeLoaded() {
    for (auto& p : g_cur.parts) { if (p.vao) glDeleteVertexArrays(1,&p.vao); if (p.vbo) glDeleteBuffers(1,&p.vbo); if (p.ibo) glDeleteBuffers(1,&p.ibo); }
    for (GLuint t : g_cur.textures) if (t) glDeleteTextures(1, &t);
    g_cur = LoadedMod{};
}
GLuint compileSh(GLenum type, const char* src) {
    GLuint s = glCreateShader(type); glShaderSource(s, 1, &src, nullptr); glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char lg[512]; glGetShaderInfoLog(s, 512, nullptr, lg); TZERR("tzSh: %s", lg); }
    return s;
}
void ensureShader() {
    if (g_tzProg) return;
    static const char* vs = R"(#version 300 es
precision highp float;
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNorm;
layout(location=2) in vec2 aUv;
uniform mat4 uVP, uModel, uLightSpace;
out vec3 vWP, vWN; out vec2 vUv; out vec4 vLP;
void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWP = wp.xyz; vWN = mat3(uModel) * aNorm; vUv = aUv; vLP = uLightSpace * wp;
    gl_Position = uVP * wp;
})";
    static const char* fs = R"(#version 300 es
precision highp float;
in vec3 vWP, vWN; in vec2 vUv; in vec4 vLP;
uniform sampler2D uTex, uShadowMap;
uniform int uHasTex, uAlphaMode, uStudioMode, uShadowMode;
uniform float uOpacity, uFogD;
uniform vec3 uBaseCol, uSunDir, uSunCol, uFogCol, uCamPos;
out vec4 fragColor;
vec3 toLin(vec3 c) { return pow(max(c, vec3(0.0)), vec3(2.2)); }
float calcSh(vec4 lp, vec3 n, vec3 l) {
    if (uShadowMode == 0) return 0.0;
    vec3 p = lp.xyz / lp.w * 0.5 + 0.5;
    if (p.z > 1.0 || p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) return 0.0;
    float bias = max(0.0025 * (1.0 - dot(n, l)), 0.0008);
    if (uShadowMode == 1) return (p.z - bias > texture(uShadowMap, p.xy).r) ? 0.55 : 0.0;
    vec2 ts = 1.0 / vec2(textureSize(uShadowMap, 0)); float s = 0.0;
    for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y)
        s += (p.z - bias > texture(uShadowMap, p.xy + vec2(x,y)*ts).r) ? 1.0 : 0.0;
    return (s / 9.0) * 0.55;
}
void main() {
    vec4 tc = (uHasTex == 1) ? texture(uTex, vUv) : vec4(uBaseCol, 1.0);
    if (uAlphaMode == 1 && tc.a < 0.45) discard;
    float a = (uAlphaMode == 2) ? (tc.a * uOpacity) : 1.0;
    if (uAlphaMode == 2 && a < 0.02) discard;
    vec3 alb = toLin(tc.rgb), n = normalize(vWN);
    if (!gl_FrontFacing) n = -n;
    vec3 l = normalize(uSunDir), v = normalize(uCamPos - vWP), h = normalize(l + v);
    float nd = max(dot(n, l), 0.0), sh = calcSh(vLP, n, l);
    vec3 amb = (uStudioMode == 1)
        ? alb * mix(vec3(0.46,0.48,0.52), vec3(0.70,0.72,0.76), n.y*0.5+0.5)
        : alb * mix(vec3(0.32,0.34,0.38), vec3(0.50,0.56,0.68), n.y*0.5+0.5);
    vec3 sc = (uStudioMode == 1) ? vec3(1.25,1.24,1.22) : uSunCol;
    vec3 col = amb + alb * sc * nd * (1.0 - sh * (uStudioMode == 1 ? 0.55 : 1.0));
    col += sc * (pow(max(dot(n, h), 0.0), 28.0) * 0.16 * (1.0 - sh));
    if (uStudioMode == 0) {
        float d = length(uCamPos - vWP);
        col = mix(col, toLin(uFogCol), clamp(1.0 - exp(-uFogD*uFogD*d*d), 0.0, 1.0));
    }
    col = pow(clamp(col, vec3(0.0001), vec3(1.0)), vec3(1.0/2.2));
    fragColor = vec4(col, a);
})";
    GLuint v = compileSh(GL_VERTEX_SHADER, vs), f = compileSh(GL_FRAGMENT_SHADER, fs);
    g_tzProg = glCreateProgram(); glAttachShader(g_tzProg, v); glAttachShader(g_tzProg, f); glLinkProgram(g_tzProg);
    GLint ok = 0; glGetProgramiv(g_tzProg, GL_LINK_STATUS, &ok);
    if (!ok) { char lg[512]; glGetProgramInfoLog(g_tzProg, 512, nullptr, lg); TZERR("tzLk: %s", lg); }
    glDeleteShader(v); glDeleteShader(f);
    uTzVP=glGetUniformLocation(g_tzProg,"uVP"); uTzMod=glGetUniformLocation(g_tzProg,"uModel");
    uTzLS=glGetUniformLocation(g_tzProg,"uLightSpace"); uTzTex=glGetUniformLocation(g_tzProg,"uTex");
    uTzShMap=glGetUniformLocation(g_tzProg,"uShadowMap"); uTzHasTex=glGetUniformLocation(g_tzProg,"uHasTex");
    uTzAlphaMode=glGetUniformLocation(g_tzProg,"uAlphaMode"); uTzStudio=glGetUniformLocation(g_tzProg,"uStudioMode");
    uTzShMode=glGetUniformLocation(g_tzProg,"uShadowMode"); uTzOpacity=glGetUniformLocation(g_tzProg,"uOpacity");
    uTzBaseCol=glGetUniformLocation(g_tzProg,"uBaseCol"); uTzSunDir=glGetUniformLocation(g_tzProg,"uSunDir");
    uTzSunCol=glGetUniformLocation(g_tzProg,"uSunCol"); uTzFogCol=glGetUniformLocation(g_tzProg,"uFogCol");
    uTzFogD=glGetUniformLocation(g_tzProg,"uFogD"); uTzCamPos=glGetUniformLocation(g_tzProg,"uCamPos");
}
void ensureLoaded() {
    if (g_wantIdx < 0 || g_wantIdx >= (int)g_traincars.size()) return;
    if (g_cur.ready && g_cur.idx == g_wantIdx) return;
    if (g_deferFrames > 0) { g_deferFrames--; return; }
    std::remove("/storage/emulated/0/TrainSim64/trainz_debug.log");
    tzFileLog("LOAD start idx=%d name=%s", g_wantIdx, g_traincars[g_wantIdx].name.c_str());
    freeLoaded(); g_cur.idx = g_wantIdx;
    const TrainzModInfo& m = g_traincars[g_wantIdx];
    g_curName = m.name; g_curCarDir = m.dir;
    auto ih = g_kuidMap.find(m.hornKuid); g_curHornDir = (ih != g_kuidMap.end()) ? ih->second : "";
    auto ie = g_kuidMap.find(m.engKuid); g_curEngDir = (ie != g_kuidMap.end()) ? ie->second : "";
    g_curHasHorn = false;
    if (!g_curHornDir.empty()) {
        std::unordered_map<std::string, std::string> hb, hr; indexDir(g_curHornDir, "", hb, hr);
        for (const auto& kv : hb) if (endsWithCI(kv.first, ".wav")) { g_curHasHorn = true; break; }
    }
    std::unordered_map<std::string, std::string> byB, byR; indexDir(m.dir, "", byB, byR);
    std::unordered_map<std::string, TexInfo> texC; std::unordered_map<std::string, AttPt> atts;
    std::unordered_map<std::string, std::unordered_map<std::string, AttPt>> attsByKey;
    std::vector<CfgMesh> meshes; std::vector<CfgBog> bogeys;
    std::string cfg = findFile(m.dir, "config.txt", byB, byR);
    if (!cfg.empty()) parseConfigFull(cfg, meshes, bogeys);
    std::unordered_map<std::string, int> keyIdx;
    for (int i = 0; i < (int)meshes.size(); ++i) if (!meshes[i].key.empty()) keyIdx[meshes[i].key] = i;
    std::vector<uint8_t> done(meshes.size(), 0);
    std::vector<Mat4> wMats(meshes.size(), m4Id());
    auto locMat = [](const CfgMesh& cm) {
        return m4Mul(m4Trans(cm.pos[0], cm.pos[1], cm.pos[2]),
                     m4Mul(m4RotZ(cm.ori[2]), m4Mul(m4RotX(cm.ori[0]), m4RotY(cm.ori[1]))));
    };
    std::unordered_map<std::string, std::pair<std::unordered_map<std::string,std::string>, std::unordered_map<std::string,std::string>>> extDirs;
    auto resolveMeshPath = [&](const CfgMesh& cm, const std::unordered_map<std::string,std::string>*& outB, const std::unordered_map<std::string,std::string>*& outR) -> std::string {
        if (!cm.meshAsset.empty()) {
            auto ik = g_kuidMap.find(cm.meshAsset);
            if (ik != g_kuidMap.end()) {
                auto& pair = extDirs[cm.meshAsset];
                if (pair.first.empty()) indexDir(ik->second, "", pair.first, pair.second);
                outB = &pair.first; outR = &pair.second;
                return findFile(ik->second, cm.mesh, pair.first, pair.second);
            }
        }
        outB = &byB; outR = &byR;
        return findFile(m.dir, cm.mesh, byB, byR);
    };
    int meshSkipped = 0; bool strictMode = true;
    for (int pass = 0; pass < 16; ++pass) {
        bool any = false;
        for (int i = 0; i < (int)meshes.size(); ++i) {
            if (done[i]) continue;
            const CfgMesh& cm = meshes[i];
            if (!cm.autoCreate || !endsWithCI(cm.mesh, ".im")) { done[i] = 1; continue; }
            std::string lm = lowStr(cm.mesh);
            if (lm.find("shadow") != std::string::npos) { done[i] = 1; continue; }
            Mat4 parentXf = m4Id(); bool parentReady = true; int pIdx = -1;
            if (!cm.attParent.empty()) {
                auto ip = keyIdx.find(cm.attParent);
                if (ip != keyIdx.end()) {
                    pIdx = ip->second;
                    if (!done[pIdx]) { if (strictMode) parentReady = false; }
                    else parentXf = wMats[pIdx];
                }
            }
            if (!parentReady) continue;
            Mat4 attXf = m4Id();
            if (!cm.att.empty() && cm.att != "a.origin") {
                bool found = false;
                if (pIdx >= 0) {
                    auto ik = attsByKey.find(meshes[pIdx].key);
                    if (ik != attsByKey.end()) {
                        auto ia = ik->second.find(cm.att);
                        if (ia != ik->second.end()) { attXf = ia->second.xf; found = true; }
                    }
                }
                if (!found) {
                    auto ia = atts.find(cm.att);
                    if (ia != atts.end()) { attXf = ia->second.xf; found = true; }
                }
                if (!found) {
                    if (strictMode) continue;
                    tzFileLog("ATT MISS key=%s mesh=%s att=%s par=%s", cm.key.c_str(), cm.mesh.c_str(), cm.att.c_str(), cm.attParent.c_str());
                    meshSkipped++; done[i] = 1; continue;
                }
            }
            Mat4 wXf = m4Mul(m4Mul(parentXf, attXf), locMat(cm));
            wMats[i] = wXf; done[i] = 1; any = true;
            const std::unordered_map<std::string,std::string> *useB = &byB, *useR = &byR;
            std::string fp = resolveMeshPath(cm, useB, useR);
            bool isRoot = (cm.attParent.empty() && cm.att.empty()) || lm.find("invis") != std::string::npos;
            if (!fp.empty()) loadImFile(fp, *useB, *useR, texC, wXf, false, &attsByKey[cm.key], &atts, isRoot);
            else { tzFileLog("MESH FILE MISS key=%s mesh=%s", cm.key.c_str(), cm.mesh.c_str()); meshSkipped++; }
        }
        if (!any) {
            if (strictMode) { strictMode = false; continue; }
            break;
        }
    }
    if (g_cur.parts.empty() && !m.meshFile.empty()) {
        std::string fp = findFile(m.dir, m.meshFile, byB, byR);
        if (!fp.empty()) loadImFile(fp, byB, byR, texC, m4Id(), false, nullptr, &atts, false);
    }
    int bogOk = 0;
    for (const auto& bg : bogeys) {
        auto ik = g_kuidMap.find(bg.kuid); if (ik == g_kuidMap.end()) { tzFileLog("BOGEY KUID MISS slot=%d kuid=%s", bg.slot, bg.kuid.c_str()); continue; }
        std::unordered_map<std::string, std::string> bb, br; indexDir(ik->second, "", bb, br);
        std::vector<CfgMesh> bm; std::vector<CfgBog> bd;
        std::string bc = findFile(ik->second, "config.txt", bb, br);
        if (!bc.empty()) parseConfigFull(bc, bm, bd);
        std::string bIm;
        for (const auto& x : bm) if (x.autoCreate && endsWithCI(x.mesh, ".im")) { bIm = findFile(ik->second, x.mesh, bb, br); break; }
        if (bIm.empty()) for (const auto& x : bm) if (endsWithCI(x.mesh, ".im")) { bIm = findFile(ik->second, x.mesh, bb, br); break; }
        if (bIm.empty()) continue;
        Mat4 bXf = m4Trans(0, bg.slot == 0 ? 3.6f : -3.6f, 0);
        auto ia = atts.find("a.bog" + std::to_string(bg.slot));
        if (ia != atts.end()) bXf = ia->second.xf;
        if (bg.rev) bXf = m4Mul(bXf, m4RotZ(3.14159265f));
        float animDist = 0.0f;
        if (!bc.empty()) {
            std::ifstream af(bc); std::string al;
            while (std::getline(af, al)) {
                std::string tl = lowStr(trimStr(al));
                if (tl.rfind("animdist", 0) == 0) {
                    size_t sp = 8; while (sp < tl.size() && (tl[sp]==' '||tl[sp]=='\t')) sp++;
                    animDist = std::strtof(tl.c_str() + sp, nullptr); break;
                }
            }
        }
        tzFileLog("BOGEY slot=%d rev=%d animdist=%.2f file=%s", bg.slot, bg.rev?1:0, animDist, bIm.c_str());
        loadImFile(bIm, bb, br, texC, bXf, true, nullptr, nullptr, false, animDist, bg.rev ? -1.0f : 1.0f); bogOk++;
    }
    g_cur.ready = true; char buf[160];
    std::snprintf(buf, sizeof(buf), "%zu mesh | %dK tri | %zu tex | %d bogey%s", g_cur.parts.size(), g_cur.tris/1000, g_cur.textures.size(), bogOk, g_curHasHorn ? " | WAV" : "");
    g_status = buf; TZLOG("Loaded '%s': %s", m.name.c_str(), buf); g_cur.flip180 = true;
    auto ilf = atts.find("a.limfront");
    if (ilf != atts.end()) {
        if (ilf->second.xf.m[13] > 0.5f) g_cur.flip180 = false;
        else if (ilf->second.xf.m[13] < -0.5f) g_cur.flip180 = true;
    } else {
        auto icb = atts.find("a.cabfront");
        if (icb != atts.end() && icb->second.xf.m[13] > 0.5f) g_cur.flip180 = false;
    }
    g_cur.cabCams.clear(); g_cur.cabCamIdx = 0;
    float cabTx = 0.0f, cabTy = g_cur.flip180 ? -5.0f : 5.0f, cabTz = 2.75f;
    auto icf = atts.find("a.cabfront");
    if (icf != atts.end()) { cabTx = icf->second.xf.m[12]; cabTy = icf->second.xf.m[13]; cabTz = icf->second.xf.m[14]; }
    std::vector<CabCam> rawCams; int defCam = 0;
    if (!m.interiorKuid.empty()) {
        auto ii = g_kuidMap.find(m.interiorKuid);
        if (ii != g_kuidMap.end()) {
            std::unordered_map<std::string,std::string> ib, ir; indexDir(ii->second, "", ib, ir);
            std::string icfg = findFile(ii->second, "config.txt", ib, ir);
            if (!icfg.empty()) parseInteriorCams(icfg, rawCams, defCam);
        } else { tzFileLog("INTERIOR KUID MISS %s", m.interiorKuid.c_str()); }
    }
    if (rawCams.empty()) { CabCam c0; rawCams.push_back(c0); }
    float fwdSign = g_cur.flip180 ? -1.0f : 1.0f;
    for (const auto& rc : rawCams) {
        float tx = cabTx + rc.pos[0] * fwdSign;
        float ty = cabTy + rc.pos[1] * fwdSign;
        float tz = cabTz + rc.pos[2];
        CabCam wc;
        if (g_cur.flip180) { wc.pos[0] = -tx; wc.pos[1] = tz; wc.pos[2] = ty; }
        else               { wc.pos[0] =  tx; wc.pos[1] = tz; wc.pos[2] = -ty; }
        wc.yaw = rc.yaw; wc.pitch = rc.pitch;
        g_cur.cabCams.push_back(wc);
    }
    if (defCam >= 0 && defCam < (int)g_cur.cabCams.size()) g_cur.cabCamIdx = defCam;
    tzFileLog("ORIENT flip180=%d | CAMS=%d def=%d | attMiss=%d", g_cur.flip180?1:0, (int)g_cur.cabCams.size(), g_cur.cabCamIdx, meshSkipped);
    tzFileLog("LOAD done: %s", buf);
}
void buildModel(float m[16], const MeshPart& pt, float yOff, float tz) {
    Mat4 gxf = pt.glXf;
    if (pt.isWheel && pt.wheelRadius > 0.1f && std::fabs(tz) > 0.0001f) {
        float spinSign = g_cur.flip180 ? -1.0f : 1.0f;
        gxf = m4Mul(gxf, m4RotX((tz * spinSign) / pt.wheelRadius * pt.wheelDir));
    }
    const float* g = gxf.m;
    std::memcpy(m, g, 64);
    if (g_cur.flip180) {
        m[0] = -g[0]; m[2] = -g[2]; m[4] = -g[4]; m[6] = -g[6];
        m[8] = -g[8]; m[10] = -g[10]; m[12] = -g[12]; m[14] = -g[14];
    }
    m[13] += pt.tyExtra + 0.38f + yOff; m[14] += tz;
}
void scanRoot(const char* rootDir) {
    DIR* d = opendir(rootDir); if (!d) return; g_activeDir = rootDir;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::string sub = std::string(rootDir) + "/" + e->d_name; struct stat st{};
        if (stat(sub.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) continue;
        std::unordered_map<std::string, std::string> byB, byR; indexDir(sub, "", byB, byR);
        std::string cfg = findFile(sub, "config.txt", byB, byR);
        TrainzModInfo info; info.dir = sub; info.name = e->d_name; info.imStatus = "no .im";
        if (!cfg.empty()) parseConfigMeta(cfg, info);
        if (!info.kuid.empty()) g_kuidMap[info.kuid] = sub;
        if (info.meshFile.empty()) for (const auto& kv : byR) if (endsWithCI(kv.first, ".im")) { info.meshFile = kv.first; break; }
        if (!info.meshFile.empty()) info.imStatus = "JIRF";
        g_allAssets.push_back(info);
        if (info.kind == "traincar" && !info.meshFile.empty()) g_traincars.push_back(info);
    }
    closedir(d);
}
} // namespace
void trainzSetJni(JNIEnv* env, jclass cls) {
    g_env = env;
    g_tzProg = 0; uTzVP=uTzMod=uTzLS=uTzTex=uTzShMap=uTzHasTex=uTzAlphaMode=uTzStudio=uTzShMode=-1;
    uTzOpacity=uTzBaseCol=uTzSunDir=uTzSunCol=uTzFogCol=uTzFogD=uTzCamPos=-1;
    g_cur = LoadedMod{}; g_status = "Memuat ulang mod...";
    TZLOG("GL context recreated -> reset shader & mod handles");
    if (!g_audCls) {
        jclass lc = env->FindClass("dev/trainsim64/TrainzAudio");
        if (lc) {
            g_audCls = (jclass)env->NewGlobalRef(lc);
            g_audLoadMid = env->GetStaticMethodID(g_audCls, "loadMod", "(Ljava/lang/String;Ljava/lang/String;Ljava/lang/String;)V");
            g_audStateMid = env->GetStaticMethodID(g_audCls, "setState", "(IZZZ)V");
            env->DeleteLocalRef(lc);
        } else env->ExceptionClear();
    }
    if (!g_actCls && cls) {
        g_actCls = (jclass)env->NewGlobalRef(cls);
        g_decodeMid = env->GetStaticMethodID(g_actCls, "decodeTexRgba", "(Ljava/lang/String;I)[B");
    }
}
void trainzSetEnv(JNIEnv* env) { g_env = env; }
void trainzScanAll() {
    g_allAssets.clear(); g_traincars.clear(); g_kuidMap.clear();
    const char* roots[] = {
        "/storage/emulated/0/TrainSim64/trains",
        "/storage/emulated/0/Download/TrainSim64/trains",
        "/storage/emulated/0/Android/data/dev.trainsim64/files/trains",
    };
    for (const char* r : roots) scanRoot(r);
    std::sort(g_traincars.begin(), g_traincars.end(), [](const TrainzModInfo& x, const TrainzModInfo& y){ return x.name < y.name; });
    TZLOG("trainzScanAll: %zu assets, %zu traincar(s), %zu kuid(s)", g_allAssets.size(), g_traincars.size(), g_kuidMap.size());
}
const std::vector<TrainzModInfo>& trainzGetMods() { return g_traincars; }
const char* trainzGetActiveDir() { return g_activeDir.c_str(); }
const char* trainzGetActiveStatus() { return g_status.c_str(); }
const char* trainzGetActiveName() { return g_curName.empty() ? "Mod Trainz" : g_curName.c_str(); }
bool trainzHasModHorn() { return g_curHasHorn; }
void trainzSyncAudio(int notch0to8, bool driving, bool hornHeld, bool muted) {
    if (!g_env || !g_audCls || !g_audLoadMid || !g_audStateMid) return;
    static std::string sentKey; std::string key = g_curCarDir + "|" + g_curHornDir + "|" + g_curEngDir;
    if (!g_curCarDir.empty() && key != sentKey) {
        sentKey = key;
        jstring jc = g_env->NewStringUTF(g_curCarDir.c_str());
        jstring jh = g_env->NewStringUTF(g_curHornDir.c_str());
        jstring je = g_env->NewStringUTF(g_curEngDir.c_str());
        g_env->CallStaticVoidMethod(g_audCls, g_audLoadMid, jc, jh, je);
        g_env->DeleteLocalRef(jc); g_env->DeleteLocalRef(jh); g_env->DeleteLocalRef(je);
    }
    g_env->CallStaticVoidMethod(g_audCls, g_audStateMid, (jint)notch0to8, (jboolean)driving, (jboolean)hornHeld, (jboolean)muted);
}
void trainzRequestLoad(int traincarIdx) { g_wantIdx = traincarIdx; g_cur.ready = false; g_deferFrames = 2; g_status = "Memuat mod..."; if (traincarIdx>=0 && traincarIdx<(int)g_traincars.size()) g_curName=g_traincars[traincarIdx].name; }
void trainzDrawShadow(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz) {
    (void)uShLS; (void)ls16; ensureLoaded(); if (!g_cur.ready || uShModel < 0) return;
    glDisable(GL_CULL_FACE);
    for (const auto& pt : g_cur.parts) {
        if (pt.alphaMode == 2) continue;
        float mod[16]; buildModel(mod, pt, yOff, tz);
        glUniformMatrix4fv(uShModel, 1, GL_FALSE, mod);
        glBindVertexArray(pt.vao); glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
    }
    glBindVertexArray(0); glEnable(GL_CULL_FACE);
}
void trainzDrawMain(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, int shadowMode, bool studio, float yOff, float tz) {
    ensureShader(); ensureLoaded(); if (!g_cur.ready || !g_tzProg) return;
    GLint uShM = glGetUniformLocation(mainProg, "uShadowMap"), uCamM = glGetUniformLocation(mainProg, "uCamPos");
    GLint shUnit = 0, shTex = 0; float cam[3] = {0, 2, 10};
    if (uShM >= 0) { glGetUniformiv(mainProg, uShM, &shUnit); glActiveTexture(GL_TEXTURE0 + shUnit); glGetIntegerv(GL_TEXTURE_BINDING_2D, &shTex); }
    if (uCamM >= 0) glGetUniformfv(mainProg, uCamM, cam);
    glUseProgram(g_tzProg);
    glUniformMatrix4fv(uTzVP, 1, GL_FALSE, vp16); glUniformMatrix4fv(uTzLS, 1, GL_FALSE, ls16);
    glUniform3fv(uTzSunDir, 1, sunDir3); glUniform3fv(uTzSunCol, 1, sunCol3);
    glUniform3fv(uTzFogCol, 1, fogCol3); glUniform3fv(uTzCamPos, 1, cam);
    glUniform1f(uTzFogD, fogD); glUniform1i(uTzShMode, shadowMode);
    glUniform1i(uTzStudio, studio ? 1 : 0); glUniform1i(uTzTex, 0); glUniform1i(uTzShMap, 1);
    glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, (GLuint)shTex);
    glActiveTexture(GL_TEXTURE0); glDisable(GL_CULL_FACE);
    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) { glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDepthMask(GL_FALSE); }
        for (const auto& pt : g_cur.parts) {
            if ((pass == 0 && pt.alphaMode == 2) || (pass == 1 && pt.alphaMode != 2)) continue;
            float mod[16]; buildModel(mod, pt, yOff, tz);
            glUniformMatrix4fv(uTzMod, 1, GL_FALSE, mod); glUniform1i(uTzHasTex, pt.hasTex ? 1 : 0);
            glUniform1i(uTzAlphaMode, pt.alphaMode); glUniform1f(uTzOpacity, pt.opacity); glUniform3fv(uTzBaseCol, 1, pt.baseCol);
            glBindTexture(GL_TEXTURE_2D, pt.hasTex ? pt.texId : 0);
            glBindVertexArray(pt.vao); glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
        }
        if (pass == 1) { glDepthMask(GL_TRUE); glDisable(GL_BLEND); }
    }
    glBindVertexArray(0); glEnable(GL_CULL_FACE);
    if (uShM >= 0) { glActiveTexture(GL_TEXTURE0 + shUnit); glBindTexture(GL_TEXTURE_2D, (GLuint)shTex); }
    glActiveTexture(GL_TEXTURE0); glUseProgram(mainProg);
}

int trainzGetCabCamCount() { return g_cur.ready ? (int)g_cur.cabCams.size() : 0; }
int trainzGetCabCamIdx() { return g_cur.cabCamIdx; }
bool trainzCycleCabCam() {
    if (!g_cur.ready || g_cur.cabCams.empty()) return false;
    if (g_cur.cabCamIdx + 1 < (int)g_cur.cabCams.size()) { g_cur.cabCamIdx++; return true; }
    g_cur.cabCamIdx = 0; return false;
}
bool trainzGetCabCam(float outPos3[3], float& outYaw, float& outPitch) {
    if (!g_cur.ready || g_cur.cabCams.empty()) return false;
    int idx = std::clamp(g_cur.cabCamIdx, 0, (int)g_cur.cabCams.size() - 1);
    const CabCam& cc = g_cur.cabCams[idx];
    outPos3[0] = cc.pos[0]; outPos3[1] = cc.pos[1] + 0.38f; outPos3[2] = cc.pos[2];
    outYaw = cc.yaw; outPitch = cc.pitch; return true;
}
