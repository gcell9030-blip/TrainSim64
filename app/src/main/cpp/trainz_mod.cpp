#include "trainz_mod.h"
#include "trainz_cfg.h"
static int g_camMode = 0;
void trainzSetCamMode(int mode) { g_camMode = mode; }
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
#include <unordered_set>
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
    int kinIdx=-1, kinBone=-1; std::string boneName;
    Mat4 worldTz={{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1}}, localBoneTz={{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1}};
    float opacity = 1.0f, baseCol[3] = {0.75f, 0.75f, 0.78f}, tyExtra = 0.0f, wheelRadius = 0.47f, wheelDir = 1.0f;
    bool isWheel = false;
    int lightGroup = 0; float lightZ = 0.0f;
    Mat4 glXf;
};

struct CfgCorona { std::string kind, att, texKuid, texStr, defMesh; float size=0.45f; bool directional=true; };
struct CfgSmoke { std::string att, texStr; float rate=6, velocity=2, minSize=0.25f, maxSize=1.6f, life=1.6f, col[4]={0.26f,0.26f,0.28f,0.42f}; };
struct KinKey { float tx=0,ty=0,tz=0,qx=0,qy=0,qz=0,qw=1; };
struct KinAnim { int numFrames=0,fps=30,mode=0; std::vector<std::string> bones; std::unordered_map<std::string,int> boneMap; std::vector<KinKey> keys; std::vector<Mat4> invBind; };
struct CoronaInst { float pos[3]={0,0,0}, size=0.45f, col[3]={1,0.96f,0.85f}; bool isFront=true, directional=true, isSemboyan=false, isRed=false, hasTex=false; GLuint texId=0; };
struct SmokeEmit { float pos[3]={0,4.1f,-1.5f}, rate=6, velocity=2.2f, minSize=0.28f, maxSize=1.8f, life=1.6f, col[4]={0.25f,0.25f,0.27f,0.42f}, acc=0; GLuint texId=0; bool hasTex=false; };
struct SmokePuff { float pos[3]={0,0,0}, vel[3]={0,0,0}, age=0, life=1.6f, s0=0.28f, s1=1.8f, col[4]={0.25f,0.25f,0.27f,0.42f}; GLuint texId=0; bool hasTex=false; };
struct TzSimState { float dt=0.016f, simTime=0, speedMps=0, mrPsi=136, eqPsi=90, tpPsi=90, bcPsi=0; int rev=2, thr=0, dyn=0, trn=0, ind=0; bool headlightOn=true, hornOn=false, inDrive=false; };
static TzSimState g_sim;
static bool g_hasEngSpec=false; static float g_engMaxMps=34.4f, g_engAccel=1.25f, g_engDecel=1.0f, g_engDrag=0.0011f;
static GLuint g_fxProg=0, g_fxVao=0, g_fxVbo=0;
static GLint uFxVP=-1, uFxPos=-1, uFxR=-1, uFxU=-1, uFxSz=-1, uFxCol=-1, uFxTex=-1, uFxHasTex=-1, uFxAdd=-1;
static GLuint g_bmProg=0, g_bmVao=0, g_bmVbo=0; static int g_bmCnt=0;
static GLint uBmVP=-1, uBmOri=-1, uBmR=-1, uBmU=-1, uBmD=-1, uBmP=-1, uBmCol=-1, uBmCam=-1;
struct LoadedMod {
    std::vector<KinAnim> kins; std::vector<CoronaInst> coronas; std::vector<SmokeEmit> smokeEmitters; std::vector<SmokePuff> smokePuffs;
    bool flip180 = true;
    float lightCol[3] = {1.0f, 0.94f, 0.59f};
    std::vector<CabCam> cabCams;
    int cabCamIdx = 0; int idx = -1, tris = 0; bool ready = false; std::vector<MeshPart> parts; std::vector<GLuint> textures; } g_cur;
int g_wantIdx = -1;
struct ModLim { float zFront = -8.0f, zRear = 8.0f; };
struct ModMeta { std::string hornDir, engDir, name, status; bool hasHorn=false, hasEngSpec=false; float engMax=34.4f, engAcc=1.25f, engDec=1.0f, engDrag=0.0011f; };
static std::unordered_map<int, LoadedMod> g_modCache;
static std::unordered_map<int, ModLim> g_modLim;
static std::unordered_map<int, float> g_modMass;
static std::unordered_map<int, ModMeta> g_modMeta;
static std::vector<int> g_consist;
static bool g_consistLocked = false, g_showConsist = false, g_inConsistDraw = false, g_cacheDirty = false;
static int g_lastLocoIdx = -1, g_previewIdx = -1;
static std::string g_consistSum = "Belum ada rangkaian";
static std::string g_consistFile;

GLuint g_tzProg = 0;
GLint uTzVP=-1, uTzMod=-1, uTzLS=-1, uTzTex=-1, uTzShMap=-1, uTzHasTex=-1, uTzAlphaMode=-1, uTzStudio=-1, uTzShMode=-1;
GLint uTzOpacity=-1, uTzBaseCol=-1, uTzSunDir=-1, uTzSunCol=-1, uTzFogCol=-1, uTzFogD=-1, uTzCamPos=-1, uTzEmissive=-1;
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
std::string kuidBase(const std::string& raw) {
    std::string k = normKuid(raw);
    if (k.rfind("kuid2:", 0) == 0) {
        std::string r = k.substr(6); size_t c1 = r.find(':');
        if (c1 == std::string::npos) return k;
        size_t c2 = r.find(':', c1 + 1);
        return "kuid:" + (c2 == std::string::npos ? r : r.substr(0, c2));
    }
    return k;
}
int kuidVer(const std::string& raw) {
    std::string k = normKuid(raw);
    if (k.rfind("kuid2:", 0) != 0) return 0;
    size_t c = k.rfind(':');
    return (c == std::string::npos) ? 0 : std::atoi(k.substr(c + 1).c_str());
}
std::unordered_map<std::string, std::string>::iterator findKuidIt(const std::string& raw) {
    std::string k = normKuid(raw);
    if (k.empty()) return g_kuidMap.end();
    auto it = g_kuidMap.find(k);
    if (it != g_kuidMap.end()) return it;
    return g_kuidMap.find(kuidBase(k));
}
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
    const std::unordered_map<std::string,std::string>& byB, const std::unordered_map<std::string,std::string>& byR,
    std::unordered_map<std::string,TexInfo>& cache) {
    std::string stem=stripExtCI(baseName(matTexPath),".texture"), key=lowStr(imDir+"|"+stem);
    auto it=cache.find(key); if (it!=cache.end()) return it->second;
    TexInfo out; std::string primary, alphaFile; bool tileS=true, tileT=true;
    std::string txtPath=findFile(imDir, stem+".texture.txt", byB, byR);
    if (!txtPath.empty()) {
        std::ifstream f(txtPath); std::string line, td=dirName(txtPath);
        while (std::getline(f, line)) {
            if (!line.empty() && line.back()=='\r') line.pop_back();
            line=trimStr(line); size_t eq=line.find('='); if (eq==std::string::npos) continue;
            std::string k=lowStr(trimStr(line.substr(0,eq))), v=trimStr(line.substr(eq+1));
            if (k=="primary") primary=findFile(td,v,byB,byR);
            else if (k=="alpha") alphaFile=findFile(td,v,byB,byR);
            else if (k=="alphahint") { std::string lv=lowStr(v); out.alphaHint=lv.find("semi")!=std::string::npos?2:(lv.find("mask")!=std::string::npos?1:0); }
            else if (k=="tile") { std::string lv=lowStr(v); tileS=lv.find('s')!=std::string::npos; tileT=lv.find('t')!=std::string::npos; }
        }
    } else for (const char* ex : {".tga",".png",".jpg",".jpeg",".bmp"}) {
        std::string f=findFile(imDir, stem+ex, byB, byR); if (!f.empty()) { primary=f; break; }
    }
    if (primary.empty()) { cache[key]=out; return out; }
    std::vector<uint8_t> rgba; int w=0, h=0; bool anyTrans=false;
    if (!decodeImageFile(primary, 512, rgba, w, h, anyTrans)) { cache[key]=out; return out; }
    if (!alphaFile.empty() && lowStr(alphaFile)!=lowStr(primary)) {
        std::vector<uint8_t> argba; int aw=0, ah=0; bool aT=false;
        if (decodeImageFile(alphaFile, 512, argba, aw, ah, aT) && aw>0 && ah>0)
            for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
                uint8_t a=argba[((size_t)(ah==h?y:y*ah/h)*aw+(aw==w?x:x*aw/w))*4];
                rgba[((size_t)y*w+x)*4+3]=a; if (a<245) anyTrans=true;
            }
    }
    std::string ls=lowStr(stem);
    bool nameSemi=(ls.find("kaca")!=std::string::npos||ls.find("glass")!=std::string::npos||ls.find("window")!=std::string::npos||ls.find("windshield")!=std::string::npos||ls.find("corona")!=std::string::npos||ls.find("flare")!=std::string::npos||ls.find("smoke")!=std::string::npos||ls.find("glow")!=std::string::npos);
    size_t totPx=(size_t)w*(size_t)h, transPx=0, semiPx=0;
    for (size_t i=0;i<totPx;++i) { uint8_t a=rgba[i*4+3]; if (a<245) { transPx++; if (a>12) semiPx++; } }
    out.hasAlpha=anyTrans||(transPx>0);
    if (out.hasAlpha && (nameSemi || (out.alphaHint==0 && semiPx>totPx/250 && semiPx*4>transPx))) out.alphaHint=2;
    else if (out.hasAlpha && out.alphaHint==0) out.alphaHint=1;
    GLuint tid=0; glGenTextures(1,&tid); glBindTexture(GL_TEXTURE_2D,tid);
    glPixelStorei(GL_UNPACK_ALIGNMENT,1);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,rgba.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,tileS?GL_REPEAT:GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,tileT?GL_REPEAT:GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT,4); glBindTexture(GL_TEXTURE_2D,0);
    out.id=tid; out.ok=true; g_cur.textures.push_back(tid); cache[key]=out; return out;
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

static Mat4 tzQToMat(float x,float y,float z,float w,float tx,float ty,float tz){
    float l=std::sqrt(x*x+y*y+z*z+w*w); if(l>1e-6f){x/=l;y/=l;z/=l;w/=l;}else{x=y=z=0;w=1;}
    Mat4 r=m4Id(); float xx=x*x,yy=y*y,zz=z*z,xy=x*y,xz=x*z,yz=y*z,wx=w*x,wy=w*y,wz=w*z;
    r.m[0]=1-2*(yy+zz); r.m[1]=2*(xy+wz); r.m[2]=2*(xz-wy);
    r.m[4]=2*(xy-wz); r.m[5]=1-2*(xx+zz); r.m[6]=2*(yz+wx);
    r.m[8]=2*(xz+wy); r.m[9]=2*(yz-wx); r.m[10]=1-2*(xx+yy);
    r.m[12]=tx; r.m[13]=ty; r.m[14]=tz; return r;
}
static Mat4 m4InvRigid(const Mat4& a){
    Mat4 r=m4Id();
    r.m[0]=a.m[0]; r.m[1]=a.m[4]; r.m[2]=a.m[8];
    r.m[4]=a.m[1]; r.m[5]=a.m[5]; r.m[6]=a.m[9];
    r.m[8]=a.m[2]; r.m[9]=a.m[6]; r.m[10]=a.m[10];
    float tx=a.m[12],ty=a.m[13],tz=a.m[14];
    r.m[12]=-(r.m[0]*tx+r.m[4]*ty+r.m[8]*tz);
    r.m[13]=-(r.m[1]*tx+r.m[5]*ty+r.m[9]*tz);
    r.m[14]=-(r.m[2]*tx+r.m[6]*ty+r.m[10]*tz); return r;
}
static void parseKinSkelBones(const uint8_t* p,size_t sz,size_t& off,int depth,std::vector<std::string>& out){
    if(depth>32||out.size()>=256) return;
    while(off+8<=sz&&out.size()<256){
        if(std::memcmp(p+off,"BONE",4)!=0) break;
        uint32_t csz=rdU32(p+off+4); off+=8;
        if((uint64_t)off+csz>sz||csz<12) break;
        size_t bEnd=off+csz, q=off+4;
        if(q+4>bEnd){off=bEnd; continue;}
        uint32_t nlen=rdU32(p+q); q+=4; size_t adv=((size_t)nlen+3u)&~3u;
        if(nlen>256||q+adv+4>bEnd){off=bEnd; continue;}
        std::string nm((const char*)(p+q),nlen); while(!nm.empty()&&nm.back()=='\0') nm.pop_back(); q+=adv;
        uint32_t nCh=rdU32(p+q); q+=4; out.push_back(lowStr(nm));
        for(uint32_t ci=0;ci<nCh&&q+8<=bEnd;++ci) parseKinSkelBones(p,bEnd,q,depth+1,out);
        off=bEnd;
    }
}
static int classifyKinMode(const std::string& af,const std::string& mk,int& gIdx){
    std::string la=lowStr(af), lk=lowStr(mk);
    if(la.find("lvl-throttle")!=std::string::npos||lk.find("throttle")!=std::string::npos) return 6;
    if(la.find("lvl-dynamic")!=std::string::npos) return 7;
    if(la.find("lvl-loco-auto-brake")!=std::string::npos||lk.find("indep")!=std::string::npos) return 9;
    if(la.find("lvl-auto-brake")!=std::string::npos) return 8;
    if(la.find("lvl-rev")!=std::string::npos) return 10;
    if(la.find("lvl-horn")!=std::string::npos) return 11;
    if(la.find("fan")!=std::string::npos||la.find("kipas")!=std::string::npos) return 12;
    if(la.find("sway")!=std::string::npos) return 13;
    if(la.find("jarum")!=std::string::npos||la.find("needle")!=std::string::npos){
        if(lk.find("speed")!=std::string::npos||lk.find("kmh")!=std::string::npos||la.find("putih2")!=std::string::npos) return 1;
        if(lk.find("mr")!=std::string::npos) return 2;
        if(lk.find("bc")!=std::string::npos) return 4;
        if(lk.find("eq")!=std::string::npos) return 5;
        if(lk.find("tp")!=std::string::npos||lk.find("bp")!=std::string::npos) return 3;
        int m=(la.find("merah")!=std::string::npos)?((gIdx%2==0)?4:5):((gIdx%2==0)?2:3); gIdx++; return m;
    }
    return 0;
}
static int loadKinFile(const std::string& path,const std::string& mk,int& gIdx){
    std::vector<uint8_t> b;
    if(!readAllBytes(path,b)||b.size()<20||std::memcmp(b.data(),"JIRF",4)||std::memcmp(b.data()+8,"ANIM",4)) return -1;
    KinAnim ka; ka.mode=classifyKinMode(baseName(path),mk,gIdx);
    std::vector<std::vector<KinKey>> frames;
    for(size_t pos=12;pos+8<=b.size();){
        const uint8_t* tg=b.data()+pos; uint32_t sz=rdU32(b.data()+pos+4);
        if((uint64_t)pos+8ULL+sz>b.size()) break;
        const uint8_t* pay=b.data()+pos+8; pos+=8+sz;
        if(!std::memcmp(tg,"INFO",4)&&sz>=16){
            uint32_t nl=rdU32(pay+4); size_t adv=((size_t)nl+3u)&~3u;
            if(8+adv+8<=sz) ka.fps=std::max(1,(int)rdU32(pay+8+adv+4));
        } else if(!std::memcmp(tg,"SKEL",4)&&sz>=12){
            size_t off=4; parseKinSkelBones(pay,sz,off,0,ka.bones);
            for(int bi=0;bi<(int)ka.bones.size();++bi) ka.boneMap[ka.bones[bi]]=bi;
        } else if(!std::memcmp(tg,"FRAM",4)&&sz>=8&&!ka.bones.empty()){
            size_t nb=ka.bones.size(); if(8+nb*28>sz) continue;
            std::vector<KinKey> fk(nb);
            for(size_t bi=0;bi<nb;++bi){
                const uint8_t* kp=pay+8+bi*28; float fv[7]; bool ok=true;
                for(int k=0;k<7;++k){fv[k]=rdF32(kp+k*4); if(!std::isfinite(fv[k])) ok=false;}
                if(ok) fk[bi]={fv[0],fv[1],fv[2],fv[3],fv[4],fv[5],fv[6]};
            }
            frames.push_back(std::move(fk));
        }
    }
    if(frames.empty()||ka.bones.empty()) return -1;
    ka.numFrames=(int)frames.size(); size_t nb=ka.bones.size(); ka.keys.resize(ka.numFrames*nb);
    for(int fi=0;fi<ka.numFrames;++fi) for(size_t bi=0;bi<nb;++bi) ka.keys[fi*nb+bi]=frames[fi][bi];
    ka.invBind.resize(nb);
    for(size_t bi=0;bi<nb;++bi){ const KinKey& k0=ka.keys[bi]; ka.invBind[bi]=m4InvRigid(tzQToMat(k0.qx,k0.qy,k0.qz,k0.qw,k0.tx,k0.ty,k0.tz)); }
    g_cur.kins.push_back(std::move(ka)); return (int)g_cur.kins.size()-1;
}
static Mat4 evalKinDelta(const KinAnim& ka,int bi,float nt){
    if(ka.numFrames<=1||bi<0||bi>=(int)ka.bones.size()) return m4Id();
    nt=std::clamp(nt,0.0f,1.0f); float ff=nt*(ka.numFrames-1);
    int f0=std::clamp((int)ff,0,ka.numFrames-1), f1=std::min(f0+1,ka.numFrames-1); float t=ff-f0;
    size_t nb=ka.bones.size(); const KinKey& a=ka.keys[f0*nb+bi]; KinKey b=ka.keys[f1*nb+bi];
    if(a.qx*b.qx+a.qy*b.qy+a.qz*b.qz+a.qw*b.qw<0){b.qx=-b.qx;b.qy=-b.qy;b.qz=-b.qz;b.qw=-b.qw;}
    return m4Mul(tzQToMat(a.qx+(b.qx-a.qx)*t,a.qy+(b.qy-a.qy)*t,a.qz+(b.qz-a.qz)*t,a.qw+(b.qw-a.qw)*t,
                          a.tx+(b.tx-a.tx)*t,a.ty+(b.ty-a.ty)*t,a.tz+(b.tz-a.tz)*t), ka.invBind[bi]);
}
static float kinNormT(int m){
    switch(m){
        case 1: return std::clamp(std::fabs(g_sim.speedMps)*3.6f/120.0f,0.0f,1.0f);
        case 2: return std::clamp(g_sim.mrPsi/150.0f,0.0f,1.0f);
        case 3: return std::clamp(g_sim.tpPsi/120.0f,0.0f,1.0f);
        case 4: return std::clamp(g_sim.bcPsi/100.0f,0.0f,1.0f);
        case 5: return std::clamp(g_sim.eqPsi/120.0f,0.0f,1.0f);
        case 6: return std::clamp(g_sim.thr/8.0f,0.0f,1.0f);
        case 7: return std::clamp(g_sim.dyn/8.0f,0.0f,1.0f);
        case 8: return std::clamp(g_sim.trn/4.0f,0.0f,1.0f);
        case 9: return std::clamp(g_sim.ind/100.0f,0.0f,1.0f);
        case 10: return std::clamp(g_sim.rev/2.0f,0.0f,1.0f);
        case 11: return g_sim.hornOn?1.0f:0.0f;
        case 12: return std::fmod(g_sim.simTime*(0.45f+0.14f*g_sim.thr),1.0f);
        case 13: { float sp=std::clamp(std::fabs(g_sim.speedMps)/10.0f,0.0f,1.0f); return sp>0.02f?0.5f+0.45f*std::sin(g_sim.simTime*3.4f)*sp:0.0f; }
        default: return 0.0f;
    }
}
void loadImFile(const std::string& path,
    const std::unordered_map<std::string, std::string>& byB, const std::unordered_map<std::string, std::string>& byR,
    std::unordered_map<std::string, TexInfo>& texCache, const Mat4& worldTz, bool isBogey,
    std::unordered_map<std::string, AttPt>* attOut, std::unordered_map<std::string, AttPt>* attGlob,
    bool skipTinyFlat, float animDist = 0.0f, float wheelDir = 1.0f, int kinIdx = -1, int lightGroup = 0) {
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
        if (gv != 201 || pr != 4 || nB > 1 || !nV || nV > 65535 || nI < 3 || nI > 600000 || bL > 512 || vnO + (uint64_t)nV * 12ULL > (uint64_t)gSz) {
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
        Mat4 localBoneTz = m4Id();
        if (!boneName.empty()) { auto ib = boneMap.find(boneName); if (ib != boneMap.end()) localBoneTz = ib->second; }
        Mat4 partTz = m4Mul(worldTz, localBoneTz);
        MeshPart pt; pt.indexCount = (GLsizei)useI; pt.opacity = opacity; pt.glXf = tzToGl(partTz);
        pt.worldTz = worldTz; pt.localBoneTz = localBoneTz; pt.boneName = boneName;
        if (kinIdx >= 0 && kinIdx < (int)g_cur.kins.size()) {
            const KinAnim& ka = g_cur.kins[kinIdx]; pt.kinIdx = kinIdx;
            if (!boneName.empty()) { auto ikb = ka.boneMap.find(boneName); if (ikb != ka.boneMap.end()) pt.kinBone = ikb->second; }
            if (pt.kinBone < 0 && !ka.bones.empty()) pt.kinBone = (int)ka.bones.size() - 1;
        }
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
        pt.lightGroup = lightGroup;
        if (lightGroup != 0 && nV > 0) { double sx=0, sy=0, sz=0; for (uint32_t vi=0; vi<nV; ++vi) { sx+=verts[vi*8]; sy+=verts[vi*8+1]; sz+=verts[vi*8+2]; } float mx=(float)(sx/nV), my=(float)(sy/nV), mz=(float)(sz/nV); const float* gm=pt.glXf.m; pt.lightZ = gm[2]*mx + gm[6]*my + gm[10]*mz + gm[14]; }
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
    // Bogey offset murni mengikuti attachment a.bog* dari add-on
    (void)isBogey;
    g_cur.tris += fileTris;
    TZLOG("IM loaded %s tris=%d bones=%d minZ=%.2f maxZ=%.2f", baseName(path).c_str(), fileTris, (int)boneMap.size(), minZ, maxZ);
}

static void scanImAtts(const std::string& path, std::unordered_map<std::string, AttPt>& out) {
    std::vector<uint8_t> b;
    if (!readAllBytes(path, b) || b.size() < 16 || std::memcmp(b.data(),"JIRF",4) || std::memcmp(b.data()+8,"IDXM",4)) return;
    for (size_t pos = 12; pos + 8 <= b.size();) {
        const uint8_t* tag = b.data() + pos; uint32_t sz = rdU32(b.data() + pos + 4);
        if ((uint64_t)pos + 8ULL + (uint64_t)sz > (uint64_t)b.size()) break;
        const uint8_t* pay = b.data() + pos + 8; pos += 8 + (size_t)sz;
        if (!std::memcmp(tag, "ATCH", 4)) parseAtch(pay, sz, out);
    }
}
static bool isBoundTok(const std::string& s, const char* tok, const char* okNext) {
    size_t tlen = std::strlen(tok), p = 0;
    while ((p = s.find(tok, p)) != std::string::npos) {
        bool okL = (p == 0 || !std::isalnum((unsigned char)s[p - 1]));
        size_t e = p + tlen;
        bool okR = (e >= s.size() || !std::isalnum((unsigned char)s[e]) || (okNext && std::strchr(okNext, s[e]) != nullptr));
        if (okL && okR) return true;
        p++;
    }
    return false;
}
static bool hasExcludedLightName(const std::string& s) {
    static const char* ex[] = {"shadow","invis","interior","dash","panel","gauge","jarum","needle",
        "instrument","radio","switch","lever","lvl-","door","pintu","window","jendela","kaca",
        "wind_","wiper","wip_","seat","kursi","sekop","nosekop","mu_box","tralis","bogie","wheel",
        "roda","axle","coup","plate","platenum","logo","stiker","fan","kipas","sway","horn",
        "klakson","driver","masinis","pass","mirror","spion","handrail","ladder","tangga",
        "pipe","hose","chain","plow","cow","exhaust","smoke","asap","split","pant","bell",
        "origin","limfront","limback",nullptr};
    for (int i = 0; ex[i]; ++i) if (s.find(ex[i]) != std::string::npos) return true;
    if (isBoundTok(s, "cab", "0123456789") || isBoundTok(s, "ac", "0123456789") ||
        isBoundTok(s, "num", "0123456789") || isBoundTok(s, "int", "0123456789")) return true;
    return false;
}
static int classifyLightAtt(const std::string& rawName) {
    std::string s = lowStr(rawName);
    if (s.rfind("a.", 0) == 0) s = s.substr(2);
    if (s.empty() || hasExcludedLightName(s)) return 0;
    if (s.find("s21") != std::string::npos || s.find("taillight") != std::string::npos ||
        s.find("tail_l") != std::string::npos || s.find("redlight") != std::string::npos ||
        s.find("red_l") != std::string::npos || s.find("merah") != std::string::npos ||
        s.find("sb_m") != std::string::npos || s.find("marker_r") != std::string::npos) return 3;
    if (s.find("sb_") != std::string::npos || s.find("semboyan") != std::string::npos ||
        s.find("s20") != std::string::npos || s.find("s23") != std::string::npos ||
        s.find("hijau") != std::string::npos || s.find("green") != std::string::npos ||
        s.find("marker") != std::string::npos || isBoundTok(s, "sb", "0123456789fr")) return 2;
    static const char* pos[] = {"headlight","headlamp","lampu","lamp","light","lite","flare",
        "ditch","foglamp","foglight","kabut","sorot","beam","corona","highbeam","lowbeam",nullptr};
    for (int i = 0; pos[i]; ++i) if (s.find(pos[i]) != std::string::npos) return 1;
    if (isBoundTok(s, "hl", "0123456789frsl") || isBoundTok(s, "lp", "0123456789frsl") ||
        isBoundTok(s, "cor", "0123456789fr") || isBoundTok(s, "fl", "0123456789") ||
        isBoundTok(s, "rl", "0123456789")) return 1;
    return 0;
}
struct CfgMesh { std::string key,mesh,meshAsset,att,attParent,anim; bool autoCreate=false, hasAutoCreate=false; float pos[3]={0,0,0},ori[3]={0,0,0}; std::vector<CfgCorona> coronas; };
static int classifyLightMesh(const CfgMesh& cm) {
    std::string s = lowStr(cm.key + " " + baseName(cm.mesh));
    if (hasExcludedLightName(s)) return 0;
    static const char* pos[] = {"flare","headlight","headlamp","lampu","lamp","light","ditch",
        "beam","sorot","foglamp","foglight","kabut","corona","highbeam","lowbeam",nullptr};
    bool hit = false;
    for (int i = 0; pos[i]; ++i) if (s.find(pos[i]) != std::string::npos) { hit = true; break; }
    if (!hit) hit = isBoundTok(s, "hl", "0123456789frsl") || isBoundTok(s, "lp", "0123456789frsl") ||
                    isBoundTok(s, "cor", "0123456789fr");
    if (!hit) return 0;
    if (s.find("front") != std::string::npos || s.find("depan") != std::string::npos ||
        s.find("flaref") != std::string::npos || s.find("hlf") != std::string::npos ||
        s.find("lpf") != std::string::npos || isBoundTok(s, "ff", nullptr) ||
        isBoundTok(s, "f", "0123456789") || isBoundTok(s, "sh", nullptr)) return 1;
    if (s.find("rear") != std::string::npos || s.find("back") != std::string::npos ||
        s.find("belakang") != std::string::npos || s.find("flarer") != std::string::npos ||
        s.find("hlr") != std::string::npos || s.find("lpr") != std::string::npos ||
        isBoundTok(s, "rr", nullptr) || isBoundTok(s, "r", "0123456789") || isBoundTok(s, "lh", nullptr)) return 2;
    return 3;
}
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
            else if (k=="enginespec" && !v.empty()) m.engSpecKuid=normKuid(v);
            else if (k=="category-class" && !v.empty()) m.catClass=unquote(v);
            else if (k=="engine" && !v.empty()) m.engineTag=(unquote(v)=="1"||lowStr(unquote(v))=="true")?1:0;
            else if (k=="mass" && !v.empty()) { float mv=std::strtof(unquote(v).c_str(),nullptr); if(std::isfinite(mv)&&mv>0.0f) m.massKg=mv; }
        }
        if (k=="mesh" && m.meshFile.empty() && !v.empty() && endsWithCI(unquote(v), ".im")) m.meshFile = unquote(v);
        if (oe) depth++;
    }

    std::string uc; for(char ch:m.catClass) uc.push_back((ch>='a'&&ch<='z')?(char)(ch-32):ch);
    if(m.engineTag==1) m.isLoco=true;
    else if(m.engineTag==0) m.isLoco=false;
    else m.isLoco=(uc.rfind("AL",0)==0||uc.rfind("AE",0)==0||uc.rfind("AS",0)==0||uc.rfind("AD",0)==0||uc.rfind("AR",0)==0||uc.rfind("AM",0)==0);
}
void parseConfigFull(const std::string& path,std::vector<CfgMesh>& meshes,std::vector<CfgBog>& bogeys,std::vector<CfgSmoke>& smokes){
    auto pv=[](const std::string& raw,float* out,int maxN)->int{
        const char* q=raw.c_str(); int n=0;
        for(int i=0;i<maxN&&*q;++i){ while(*q==' '||*q=='\t'||*q==',') q++; char* e=nullptr; float v=std::strtof(q,&e); if(e==q) break; if(std::isfinite(v)) out[i]=v; q=e; n++; }
        return n;
    };
    std::ifstream f(path); if(!f) return; std::string line,sec,prev;
    int depth=0,sDep=-1,eDep=-1,fxDep=-1,fxItem=-1; CfgMesh cm; CfgBog cb; CfgCorona cor; CfgSmoke sm; bool first=true;
    auto isSm=[](const std::string& t){ return t.size()>=6&&t.rfind("smoke",0)==0&&t[5]>='0'&&t[5]<='9'; };
    auto kv=[&](const std::string& k,const std::string& v){
        if(sec=="mesh-table"&&depth==eDep+1){
            if(k=="mesh") cm.mesh=v; else if(k=="mesh-asset") cm.meshAsset=normKuid(v);
            else if(k=="att") cm.att=lowStr(v); else if(k=="att-parent") cm.attParent=lowStr(v);
            else if(k=="anim") cm.anim=v; else if(k=="position") pv(v,cm.pos,3); else if(k=="orientation") pv(v,cm.ori,3);
            else if(k=="auto-create") { cm.autoCreate=(v=="1"||lowStr(v)=="true"); cm.hasAutoCreate=true; }
        } else if(sec=="mesh-table"&&fxItem>=0&&depth==fxItem+1){
            if(k=="kind") cor.kind=lowStr(v); else if(k=="att") cor.att=lowStr(v);
            else if(k=="texture-kuid") cor.texKuid=normKuid(v);
            else if(k=="texture"||k=="corona") cor.texStr=v;
            else if(k=="default-mesh") cor.defMesh=normKuid(v);
            else if(k=="object-size"){ float z=cor.size; if(pv(v,&z,1)==1) cor.size=std::clamp(z,0.03f,2.0f); }
            else if(k=="directional") cor.directional=(v!="0"&&lowStr(v)!="false");
        } else if(sec=="bogeys"&&depth==eDep+1){
            if(k=="bogey") cb.kuid=normKuid(v); else if(k=="reversed") cb.rev=(v=="1");
        } else if(sec=="smoke"&&depth==sDep+1){
            if(k=="attachment") sm.att=lowStr(v);
            else if(k=="rate"){ float x=0; if(pv(v,&x,1)==1) sm.rate=std::clamp(x,0.0f,60.0f); }
            else if(k=="velocity"){ float x=0; if(pv(v,&x,1)==1) sm.velocity=std::clamp(x,0.2f,15.0f); }
            else if(k=="minsize"){ float x=0; if(pv(v,&x,1)==1) sm.minSize=std::clamp(x,0.05f,3.0f); }
            else if(k=="maxsize"){ float x=0; if(pv(v,&x,1)==1) sm.maxSize=std::clamp(x,0.1f,6.0f); }
            else if(k=="lifetime"){ float x=0; if(pv(v,&x,1)==1) sm.life=std::clamp(x,0.2f,8.0f); }
            else if(k=="texture"||k=="texture-kuid") sm.texStr=(v.find('<')!=std::string::npos)?normKuid(v):v;
        }
    };
    auto op=[&](const std::string& raw){
        std::string t=lowStr(unquote(trimStr(raw)));
        if(depth==0&&(t=="mesh-table"||t=="bogeys")){sec=t;sDep=depth;}
        else if(depth==0&&isSm(t)){sec="smoke";sDep=depth;sm=CfgSmoke{};}
        else if(sec=="mesh-table"&&depth==sDep+1){eDep=depth;fxDep=-1;fxItem=-1;cm=CfgMesh{};cm.key=t;}
        else if(sec=="mesh-table"&&eDep>=0&&depth==eDep+1&&t=="effects"){fxDep=depth;}
        else if(sec=="mesh-table"&&fxDep>=0&&depth==fxDep+1){fxItem=depth;cor=CfgCorona{};}
        else if(sec=="bogeys"&&depth==sDep+1){eDep=depth;cb=CfgBog{};std::string lt=lowStr(t);cb.slot=(!lt.empty()&&lt[0]>='0'&&lt[0]<='9')?std::atoi(lt.c_str()):((lt.find("coup")!=std::string::npos)?((lt.find("rear")!=std::string::npos||lt.find("back")!=std::string::npos)?3:2):((lt.find("rear")!=std::string::npos||lt.find("back")!=std::string::npos)?1:((lt.find("front")!=std::string::npos)?0:-1)));}
        depth++;
    };
    auto cl=[&](){
        depth=std::max(0,depth-1);
        if(sec=="mesh-table"&&depth==fxItem){if((cor.kind=="corona"||(cor.kind=="attachment"&&!cor.defMesh.empty()))&&!cor.att.empty()) cm.coronas.push_back(cor); fxItem=-1;}
        else if(sec=="mesh-table"&&depth==fxDep){fxDep=-1;}
        else if(!sec.empty()&&depth==eDep){if(sec=="mesh-table"&&!cm.mesh.empty()) meshes.push_back(cm); else if(sec=="bogeys"&&!cb.kuid.empty()) bogeys.push_back(cb); eDep=-1;}
        else if(!sec.empty()&&depth==sDep){if(sec=="smoke") smokes.push_back(sm); sec.clear(); sDep=-1;}
    };
    bool inMultiQ=false;
    while(std::getline(f,line)){
        if(first&&line.size()>=3&&(unsigned char)line[0]==0xEF&&(unsigned char)line[1]==0xBB&&(unsigned char)line[2]==0xBF) line.erase(0,3);
        first=false; if(!line.empty()&&line.back()=='\r') line.pop_back();
        if(inMultiQ){
            size_t qp=line.find('"');
            if(qp==std::string::npos) continue;
            inMultiQ=false; line=line.substr(qp+1);
        }
        line=trimStr(stripTzLineComment(line)); if(line.empty()||line[0]=='#'||line[0]==';') continue;
        { int qc=0; for(size_t qi=0;qi<line.size();++qi) if(line[qi]=='"'&&(qi==0||line[qi-1]!='\\')) qc++; if(qc%2==1) inMultiQ=true; }
        if(line.find('{')!=std::string::npos&&line.find('}')!=std::string::npos){
            size_t lb=line.find('{'), rb=line.rfind('}');
            if(rb>lb){
                std::string hd=trimStr(line.substr(0,lb)), mid=trimStr(line.substr(lb+1,rb-lb-1));
                op(hd.empty()?prev:hd);
                if(!mid.empty()){ size_t sp=0; while(sp<mid.size()&&(unsigned char)mid[sp]>' ') sp++; kv(lowStr(unquote(mid.substr(0,sp))), sp<mid.size()?unquote(mid.substr(sp)):""); }
                cl(); continue;
            }
        }
        if(line=="{"){op(prev);prev.clear();continue;}
        if(line=="}"){cl();continue;}
        if(line.back()=='{'){op(line.substr(0,line.size()-1));prev.clear();continue;}
        size_t sp=0; while(sp<line.size()&&(unsigned char)line[sp]>' ') sp++;
        std::string k=lowStr(unquote(line.substr(0,sp))), v=sp<line.size()?unquote(line.substr(sp)):"";
        if(v.empty()){prev=k;continue;} prev.clear(); kv(k,v);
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
    if (!g_tzProg) {
        static const char* vs = R"(#version 300 es
precision highp float;
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNorm; layout(location=2) in vec2 aUv;
uniform mat4 uVP, uModel, uLightSpace;
out vec3 vWP, vWN; out vec2 vUv; out vec4 vLP;
void main(){ vec4 wp=uModel*vec4(aPos,1.0); vWP=wp.xyz; vWN=mat3(uModel)*aNorm; vUv=aUv; vLP=uLightSpace*wp; gl_Position=uVP*wp; })";
        static const char* fs = R"(#version 300 es
precision highp float;
in vec3 vWP, vWN; in vec2 vUv; in vec4 vLP;
uniform sampler2D uTex, uShadowMap;
uniform int uHasTex, uAlphaMode, uStudioMode, uShadowMode, uEmissive;
uniform float uOpacity, uFogD;
uniform vec3 uBaseCol, uSunDir, uSunCol, uFogCol, uCamPos;
out vec4 fragColor;
vec3 toLin(vec3 c){ return pow(max(c,vec3(0.0)),vec3(2.2)); }
float calcSh(vec4 lp,vec3 n,vec3 l){
    if(uShadowMode==0) return 0.0;
    vec3 p=lp.xyz/lp.w*0.5+0.5;
    if(p.z>1.0||p.x<0.0||p.x>1.0||p.y<0.0||p.y>1.0) return 0.0;
    float bias=max(0.0025*(1.0-dot(n,l)),0.0008);
    if(uShadowMode==1) return (p.z-bias>texture(uShadowMap,p.xy).r)?0.55:0.0;
    vec2 ts=1.0/vec2(textureSize(uShadowMap,0)); float s=0.0;
    for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y) s+=(p.z-bias>texture(uShadowMap,p.xy+vec2(x,y)*ts).r)?1.0:0.0;
    return (s/9.0)*0.55;
}
void main(){
    vec4 tc=(uHasTex==1)?texture(uTex,vUv):vec4(uBaseCol,1.0);
    if(uEmissive==1){ float ea=(uAlphaMode==0)?(max(tc.r,max(tc.g,tc.b))*uOpacity):(tc.a*uOpacity); if(ea<0.02) discard; fragColor=vec4(tc.rgb*uBaseCol*1.35,clamp(ea,0.0,1.0)); return; }
    if(uAlphaMode==1&&tc.a<0.45) discard;
    float a=(uAlphaMode==2)?(tc.a*uOpacity):1.0;
    if(uAlphaMode==2&&a<0.02) discard;
    vec3 alb=toLin(tc.rgb), n=normalize(vWN); if(!gl_FrontFacing) n=-n;
    vec3 l=normalize(uSunDir), v=normalize(uCamPos-vWP), h=normalize(l+v);
    float nd=max(dot(n,l),0.0), sh=calcSh(vLP,n,l); if(uAlphaMode==2) sh*=0.15;
    vec3 amb=(uStudioMode==1)?alb*mix(vec3(0.46,0.48,0.52),vec3(0.70,0.72,0.76),n.y*0.5+0.5):alb*mix(vec3(0.32,0.34,0.38),vec3(0.50,0.56,0.68),n.y*0.5+0.5);
    vec3 sc=(uStudioMode==1)?vec3(1.25,1.24,1.22):uSunCol;
    vec3 col=amb+alb*sc*nd*(1.0-sh*(uStudioMode==1?0.55:1.0));
    col+=sc*(pow(max(dot(n,h),0.0),uAlphaMode==2?96.0:28.0)*(uAlphaMode==2?0.48:0.16)*(1.0-sh));
    if(uAlphaMode==2){
        float fres=pow(1.0-max(dot(n,v),0.0),4.0);
        col=mix(col,mix(vec3(0.50,0.60,0.72),vec3(0.84,0.92,1.0),n.y*0.5+0.5)*0.80,fres*0.42);
        a=clamp(a*0.82+fres*0.18,0.0,0.90);
    }
    if(uStudioMode==0){ float d=length(uCamPos-vWP); col=mix(col,toLin(uFogCol),clamp(1.0-exp(-uFogD*uFogD*d*d),0.0,1.0)); }
    fragColor=vec4(pow(clamp(col,vec3(0.0001),vec3(1.0)),vec3(1.0/2.2)),a);
})";
        GLuint v=compileSh(GL_VERTEX_SHADER,vs), f=compileSh(GL_FRAGMENT_SHADER,fs);
        g_tzProg=glCreateProgram(); glAttachShader(g_tzProg,v); glAttachShader(g_tzProg,f); glLinkProgram(g_tzProg);
        glDeleteShader(v); glDeleteShader(f);
        uTzVP=glGetUniformLocation(g_tzProg,"uVP"); uTzMod=glGetUniformLocation(g_tzProg,"uModel");
        uTzLS=glGetUniformLocation(g_tzProg,"uLightSpace"); uTzTex=glGetUniformLocation(g_tzProg,"uTex");
        uTzShMap=glGetUniformLocation(g_tzProg,"uShadowMap"); uTzHasTex=glGetUniformLocation(g_tzProg,"uHasTex");
        uTzAlphaMode=glGetUniformLocation(g_tzProg,"uAlphaMode"); uTzStudio=glGetUniformLocation(g_tzProg,"uStudioMode");
        uTzShMode=glGetUniformLocation(g_tzProg,"uShadowMode"); uTzOpacity=glGetUniformLocation(g_tzProg,"uOpacity");
        uTzBaseCol=glGetUniformLocation(g_tzProg,"uBaseCol"); uTzSunDir=glGetUniformLocation(g_tzProg,"uSunDir");
        uTzSunCol=glGetUniformLocation(g_tzProg,"uSunCol"); uTzFogCol=glGetUniformLocation(g_tzProg,"uFogCol");
        uTzFogD=glGetUniformLocation(g_tzProg,"uFogD"); uTzCamPos=glGetUniformLocation(g_tzProg,"uCamPos");
        uTzEmissive=glGetUniformLocation(g_tzProg,"uEmissive");
    }
    if (!g_fxProg) {
        static const char* fvs = R"(#version 300 es
precision highp float;
layout(location=0) in vec2 aCorner;
uniform mat4 uVP; uniform vec3 uPos, uCamR, uCamU; uniform float uSize;
out vec2 vUv;
void main(){ vUv=aCorner+vec2(0.5); gl_Position=uVP*vec4(uPos+(uCamR*aCorner.x+uCamU*aCorner.y)*uSize,1.0); })";
        static const char* ffs = R"(#version 300 es
precision highp float;
in vec2 vUv; uniform sampler2D uTex; uniform vec4 uColor; uniform int uHasTex, uAdditive;
out vec4 fragColor;
void main(){
    float r=clamp(1.0-length(vUv-vec2(0.5))*2.0,0.0,1.0);
    if(uHasTex==1){ vec4 t=texture(uTex,vUv);
        if(uAdditive==1){ float core=pow(r,3.0); float m=max(smoothstep(0.0,0.72,r)*((t.a>0.98)?max(t.r,max(t.g,t.b)):t.a),core*0.95); vec3 gc=mix(t.rgb*uColor.rgb,vec3(1.0,0.97,0.88),core*0.65); fragColor=vec4(gc*1.12,m*uColor.a); }
        else fragColor=vec4(t.rgb*uColor.rgb,t.a*uColor.a*smoothstep(0.0,0.25,r));
    } else fragColor=vec4(uColor.rgb*(uAdditive==1?1.35:1.0),(uAdditive==1?pow(r,2.3):smoothstep(0.0,0.85,r))*uColor.a);
    if(fragColor.a<0.01) discard;
})";
        GLuint v=compileSh(GL_VERTEX_SHADER,fvs), f=compileSh(GL_FRAGMENT_SHADER,ffs);
        g_fxProg=glCreateProgram(); glAttachShader(g_fxProg,v); glAttachShader(g_fxProg,f); glLinkProgram(g_fxProg);
        glDeleteShader(v); glDeleteShader(f);
        uFxVP=glGetUniformLocation(g_fxProg,"uVP"); uFxPos=glGetUniformLocation(g_fxProg,"uPos");
        uFxR=glGetUniformLocation(g_fxProg,"uCamR"); uFxU=glGetUniformLocation(g_fxProg,"uCamU");
        uFxSz=glGetUniformLocation(g_fxProg,"uSize"); uFxCol=glGetUniformLocation(g_fxProg,"uColor");
        uFxTex=glGetUniformLocation(g_fxProg,"uTex"); uFxHasTex=glGetUniformLocation(g_fxProg,"uHasTex");
        uFxAdd=glGetUniformLocation(g_fxProg,"uAdditive");
        static const float q[12]={-0.5f,-0.5f,0.5f,-0.5f,0.5f,0.5f,-0.5f,-0.5f,0.5f,0.5f,-0.5f,0.5f};
        glGenVertexArrays(1,&g_fxVao); glGenBuffers(1,&g_fxVbo);
        glBindVertexArray(g_fxVao); glBindBuffer(GL_ARRAY_BUFFER,g_fxVbo);
        glBufferData(GL_ARRAY_BUFFER,sizeof(q),q,GL_STATIC_DRAW);
        glEnableVertexAttribArray(0); glVertexAttribPointer(0,2,GL_FLOAT,GL_FALSE,8,(void*)0);
        glBindVertexArray(0);
    }

    if (!g_bmProg) {
        static const char* bvs = R"(#version 300 es
precision highp float;
layout(location=0) in vec3 aC;
uniform mat4 uVP; uniform vec3 uOri, uR, uU, uD; uniform vec4 uP;
out vec3 vWP, vWN; out float vT;
void main(){
    float t=aC.z, r=mix(uP.x,uP.y,t);
    vWP=uOri+(uR*aC.x+uU*aC.y)*r+uD*(t*uP.z);
    vWN=normalize((uR*aC.x+uU*aC.y)-uD*uP.w);
    vT=t; gl_Position=uVP*vec4(vWP,1.0);
})";
        static const char* bfs = R"(#version 300 es
precision highp float;
in vec3 vWP, vWN; in float vT;
uniform vec3 uCam; uniform vec4 uCol;
out vec4 fragColor;
void main(){
    float edge=pow(abs(dot(normalize(vWN),normalize(uCam-vWP))),1.7);
    float dF=pow(clamp(1.0-vT,0.0,1.0),1.55), nF=smoothstep(0.0,0.04,vT);
    vec3 c=mix(vec3(1.0,0.96,0.86),uCol.rgb,clamp(vT*2.0,0.0,1.0));
    float a=edge*dF*nF*uCol.a; if(a<0.004) discard;
    fragColor=vec4(c*0.85,a);
})";
        GLuint v=compileSh(GL_VERTEX_SHADER,bvs), f=compileSh(GL_FRAGMENT_SHADER,bfs);
        g_bmProg=glCreateProgram(); glAttachShader(g_bmProg,v); glAttachShader(g_bmProg,f); glLinkProgram(g_bmProg);
        glDeleteShader(v); glDeleteShader(f);
        uBmVP=glGetUniformLocation(g_bmProg,"uVP"); uBmOri=glGetUniformLocation(g_bmProg,"uOri");
        uBmR=glGetUniformLocation(g_bmProg,"uR"); uBmU=glGetUniformLocation(g_bmProg,"uU");
        uBmD=glGetUniformLocation(g_bmProg,"uD"); uBmP=glGetUniformLocation(g_bmProg,"uP");
        uBmCol=glGetUniformLocation(g_bmProg,"uCol"); uBmCam=glGetUniformLocation(g_bmProg,"uCam");
        std::vector<float> cv; const int seg=24, rings=4;
        for(int ri=0;ri<rings;++ri){ float t0=(float)ri/rings, t1=(float)(ri+1)/rings;
            for(int i=0;i<seg;++i){ float a0=6.2831853f*i/seg, a1=6.2831853f*(i+1)/seg;
                float c0=std::cos(a0),s0=std::sin(a0),c1=std::cos(a1),s1=std::sin(a1);
                float tr[18]={c0,s0,t0,c1,s1,t0,c1,s1,t1,c0,s0,t0,c1,s1,t1,c0,s0,t1};
                cv.insert(cv.end(),tr,tr+18);
            }
        }
        g_bmCnt=(int)(cv.size()/3);
        glGenVertexArrays(1,&g_bmVao); glGenBuffers(1,&g_bmVbo);
        glBindVertexArray(g_bmVao); glBindBuffer(GL_ARRAY_BUFFER,g_bmVbo);
        glBufferData(GL_ARRAY_BUFFER,cv.size()*4,cv.data(),GL_STATIC_DRAW);
        glEnableVertexAttribArray(0); glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,12,(void*)0);
        glBindVertexArray(0);
    }
}
void ensureLoaded() {
    if (g_inConsistDraw) return;
    if (g_wantIdx < 0 || g_wantIdx >= (int)g_traincars.size()) return;
    if (g_cur.ready && g_cur.idx == g_wantIdx) return;
    if (g_deferFrames > 0) { g_deferFrames--; return; }
    std::remove("/storage/emulated/0/TrainSim64/trainz_debug.log");
    tzFileLog("LOAD start idx=%d name=%s", g_wantIdx, g_traincars[g_wantIdx].name.c_str());
    freeLoaded(); g_cur.idx = g_wantIdx;
    const TrainzModInfo& m = g_traincars[g_wantIdx];
    g_curName = m.name; g_curCarDir = m.dir;
    auto ih = findKuidIt(m.hornKuid); g_curHornDir = (ih != g_kuidMap.end()) ? ih->second : "";
    auto ie = findKuidIt(m.engKuid); g_curEngDir = (ie != g_kuidMap.end()) ? ie->second : "";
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
    std::vector<CfgSmoke> smokes; if (!cfg.empty()) parseConfigFull(cfg, meshes, bogeys, smokes);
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
            auto ik = findKuidIt(cm.meshAsset);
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
    (void)keyIdx; (void)resolveMeshPath;
    std::unordered_map<std::string, Mat4> worldAtts;
    std::unordered_map<std::string, int> attOwner;
    int meshSkipped = 0, gGaugeIdx = 0;

    auto shouldLoadMesh = [](const CfgMesh& cm, bool fallbackAll) -> bool {
        if (!endsWithCI(cm.mesh, ".im")) return false;
        std::string lm = lowStr(cm.mesh);
        if (lm.find("shadow") != std::string::npos) return false;
        if (cm.hasAutoCreate) return cm.autoCreate;
        return fallbackAll || cm.key == "default" || cm.key == "base-default";
    };

    auto runMeshTable = [&](const std::string& assetDir,
                            const std::unordered_map<std::string, std::string>& aByB,
                            const std::unordered_map<std::string, std::string>& aByR,
                            std::vector<CfgMesh>& mt,
                            const Mat4& rootXf,
                            bool isBogey,
                            bool isSubAsset,
                            float animDist,
                            float wheelDir,
                            std::vector<uint8_t>& outDone,
                            std::vector<Mat4>& outWMats,
                            std::unordered_map<std::string, std::unordered_map<std::string, AttPt>>& outAttsByKey,
                            std::unordered_map<std::string, AttPt>& outLocalAtts,
                            std::unordered_map<std::string, Mat4>& outWorldAtts,
                            std::unordered_map<std::string, int>* outOwner) -> int {
        std::unordered_map<std::string, int> kIdxMap;
        for (int i = 0; i < (int)mt.size(); ++i)
            if (!mt[i].key.empty()) kIdxMap[mt[i].key] = i;
        outDone.assign(mt.size(), 0);
        outWMats.assign(mt.size(), rootXf);
        bool anyExplicitAuto = false;
        for (const auto& cm : mt)
            if (cm.autoCreate && endsWithCI(cm.mesh, ".im") && lowStr(cm.mesh).find("shadow") == std::string::npos)
                anyExplicitAuto = true;

        int loadedCnt = 0;
        bool strictMode = true;
        for (int pass = 0; pass < 16; ++pass) {
            bool any = false;
            for (int i = 0; i < (int)mt.size(); ++i) {
                if (outDone[i]) continue;
                const CfgMesh& cm = mt[i];
                int lGrp = (!isBogey && !isSubAsset && cm.hasAutoCreate && !cm.autoCreate) ? classifyLightMesh(cm) : 0;
                bool wantMesh = shouldLoadMesh(cm, isSubAsset && !anyExplicitAuto) || (lGrp != 0);
                if (!wantMesh) {
                    bool hasCor = false;
                    for (const auto& _c : cm.coronas) if (_c.kind == "corona") { hasCor = true; break; }
                    if (!hasCor) { outDone[i] = 1; continue; }
                }

                Mat4 parentXf = rootXf;
                bool parentReady = true;
                int pIdx = -1;
                if (!cm.attParent.empty()) {
                    auto ip = kIdxMap.find(cm.attParent);
                    if (ip != kIdxMap.end()) {
                        pIdx = ip->second;
                        if (!outDone[pIdx]) { if (strictMode) parentReady = false; }
                        else parentXf = outWMats[pIdx];
                    }
                }
                if (!parentReady) continue;

                Mat4 attXf = m4Id();
                bool usedWorldAtt = false;
                if (!cm.att.empty() && cm.att != "a.origin") {
                    bool found = false;
                    if (pIdx >= 0) {
                        auto ik = outAttsByKey.find(mt[pIdx].key);
                        if (ik != outAttsByKey.end()) {
                            auto ia = ik->second.find(cm.att);
                            if (ia != ik->second.end()) { attXf = ia->second.xf; found = true; }
                        }
                    }
                    if (!found && cm.attParent.empty()) {
                        auto iw = outWorldAtts.find(cm.att);
                        if (iw != outWorldAtts.end()) { attXf = iw->second; usedWorldAtt = true; found = true; }
                    }
                    if (!found) {
                        auto ia = outLocalAtts.find(cm.att);
                        if (ia != outLocalAtts.end()) { attXf = ia->second.xf; found = true; }
                    }
                    if (!found) {
                        if (strictMode) continue;
                        tzFileLog("ATT MISS key=%s mesh=%s att=%s par=%s", cm.key.c_str(), cm.mesh.c_str(), cm.att.c_str(), cm.attParent.c_str());
                        if (!isSubAsset) meshSkipped++;
                        outDone[i] = 1;
                        continue;
                    }
                }

                Mat4 wXf = usedWorldAtt ? m4Mul(attXf, locMat(cm))
                                        : m4Mul(m4Mul(parentXf, attXf), locMat(cm));
                outWMats[i] = wXf;
                outDone[i] = 1;
                any = true;

                const std::unordered_map<std::string, std::string> *useB = &aByB, *useR = &aByR;
                std::string fp;
                if (!cm.meshAsset.empty()) {
                    auto ik = findKuidIt(cm.meshAsset);
                    if (ik != g_kuidMap.end()) {
                        auto& pair = extDirs[cm.meshAsset];
                        if (pair.first.empty()) indexDir(ik->second, "", pair.first, pair.second);
                        useB = &pair.first; useR = &pair.second;
                        fp = findFile(ik->second, cm.mesh, pair.first, pair.second);
                    }
                } else {
                    fp = findFile(assetDir, cm.mesh, aByB, aByR);
                }
                std::string lm = lowStr(cm.mesh);
                if (!wantMesh) {
                    if (!fp.empty()) {
                        std::unordered_map<std::string, AttPt> curAtts;
                        scanImAtts(fp, curAtts);
                        for (const auto& akv : curAtts) {
                            outAttsByKey[cm.key][akv.first] = akv.second;
                            if (outWorldAtts.find(akv.first) == outWorldAtts.end())
                                outWorldAtts[akv.first] = m4Mul(wXf, akv.second.xf);
                            if (outOwner && outOwner->find(akv.first) == outOwner->end())
                                (*outOwner)[akv.first] = i;
                        }
                    }
                    continue;
                }
                bool isRoot = !isBogey && !isSubAsset && lGrp == 0 && ((cm.attParent.empty() && cm.att.empty()) || lm.find("invis") != std::string::npos);
                int kIdx = -1;
                if (!isBogey && !cm.anim.empty() && endsWithCI(cm.anim, ".kin")) {
                    std::string kfp = findFile(cm.meshAsset.empty() ? assetDir : dirName(fp), cm.anim, *useB, *useR);
                    if (kfp.empty()) kfp = findFile(assetDir, cm.anim, aByB, aByR);
                    if (!kfp.empty()) kIdx = loadKinFile(kfp, cm.key, gGaugeIdx);
                }
                if (!fp.empty()) {
                    std::unordered_map<std::string, AttPt> curAtts;
                    loadImFile(fp, *useB, *useR, texC, wXf, isBogey, &curAtts, &outLocalAtts, isRoot, animDist, wheelDir, kIdx, lGrp);
                    for (const auto& akv : curAtts) {
                        outAttsByKey[cm.key][akv.first] = akv.second;
                        if (outWorldAtts.find(akv.first) == outWorldAtts.end())
                            outWorldAtts[akv.first] = m4Mul(wXf, akv.second.xf);
                        if (outOwner && outOwner->find(akv.first) == outOwner->end())
                            (*outOwner)[akv.first] = i;
                    }
                    loadedCnt++;
                } else {
                    tzFileLog("MESH FILE MISS key=%s mesh=%s", cm.key.c_str(), cm.mesh.c_str());
                    if (!isSubAsset) meshSkipped++;
                }
            }
            if (!any) {
                if (strictMode) { strictMode = false; continue; }
                break;
            }
        }
        return loadedCnt;
    };

    runMeshTable(m.dir, byB, byR, meshes, m4Id(), false, false, 0.0f, 1.0f, done, wMats, attsByKey, atts, worldAtts, &attOwner);
    if (g_cur.parts.empty() && !m.meshFile.empty()) {
        std::string fp = findFile(m.dir, m.meshFile, byB, byR);
        if (!fp.empty()) {
            std::unordered_map<std::string, AttPt> curAtts;
            loadImFile(fp, byB, byR, texC, m4Id(), false, &curAtts, &atts, false);
            for (const auto& akv : curAtts)
                if (worldAtts.find(akv.first) == worldAtts.end()) worldAtts[akv.first] = akv.second.xf;
        }
    }
    for (const auto& kw : worldAtts) atts[kw.first].xf = kw.second;

    int bogOk = 0, attOk = 0;
    { std::string _ak; for (const auto& _kv : atts) { if (!_ak.empty()) _ak += ","; _ak += _kv.first; } tzFileLog("ATTS(%zu): %s", atts.size(), _ak.c_str()); }

    for (int i = 0; i < (int)meshes.size(); ++i) {
        const CfgMesh& cm = meshes[i];
        for (const auto& cor : cm.coronas) {
            if (cor.kind != "attachment" || cor.defMesh.empty()) continue;
            Mat4 fullXf = m4Id(); bool ok = false;
            auto ik = attsByKey.find(cm.key);
            if (ik != attsByKey.end()) {
                auto ia = ik->second.find(cor.att);
                if (ia != ik->second.end()) { fullXf = m4Mul(wMats[i], ia->second.xf); ok = true; }
            }
            if (!ok) { auto iw = worldAtts.find(cor.att); if (iw != worldAtts.end()) { fullXf = iw->second; ok = true; } }
            if (!ok) { auto ia = atts.find(cor.att); if (ia != atts.end()) { fullXf = ia->second.xf; ok = true; } }
            if (!ok) continue;
            auto imk = findKuidIt(cor.defMesh);
            if (imk == g_kuidMap.end()) { tzFileLog("ATT KUID MISS %s -> %s", cor.att.c_str(), cor.defMesh.c_str()); continue; }
            std::unordered_map<std::string, std::string> ab, ar; indexDir(imk->second, "", ab, ar);
            std::string acfg = findFile(imk->second, "config.txt", ab, ar);
            std::vector<CfgMesh> am; std::vector<CfgBog> abg; std::vector<CfgSmoke> asm_;
            if (!acfg.empty()) parseConfigFull(acfg, am, abg, asm_);
            if (!am.empty()) {
                std::vector<uint8_t> ad; std::vector<Mat4> aw;
                std::unordered_map<std::string, std::unordered_map<std::string, AttPt>> aak;
                std::unordered_map<std::string, AttPt> al; std::unordered_map<std::string, Mat4> awa;
                if (runMeshTable(imk->second, ab, ar, am, fullXf, false, true, 0.0f, 1.0f, ad, aw, aak, al, awa, nullptr) > 0) attOk++;
            } else {
                for (const auto& kv : ab) if (endsWithCI(kv.first, ".im") && kv.first.find("shadow") == std::string::npos) {
                    loadImFile(kv.second, ab, ar, texC, fullXf, false, nullptr, nullptr, false); attOk++; break;
                }
            }
        }
    }

    for (const auto& bg : bogeys) {
        auto ik = findKuidIt(bg.kuid);
        if (ik == g_kuidMap.end()) { tzFileLog("BOGEY KUID MISS slot=%d kuid=%s", bg.slot, bg.kuid.c_str()); continue; }
        std::unordered_map<std::string, std::string> bb, br; indexDir(ik->second, "", bb, br);
        std::vector<CfgMesh> bm; std::vector<CfgBog> bd; std::vector<CfgSmoke> bSm;
        std::string bc = findFile(ik->second, "config.txt", bb, br);
        if (!bc.empty()) parseConfigFull(bc, bm, bd, bSm);
        Mat4 bXf = m4Trans(0, bg.slot == 0 ? 3.6f : -3.6f, 0);
        static const char* bCands[4][4] = {{"a.bog0","a.bog_front","a.bogie0",nullptr},{"a.bog1","a.bog_rear","a.bogie1",nullptr},{"a.bog2","a.coupler0","a.couple0","a.limfront"},{"a.bog3","a.coupler1","a.couple1","a.limback"}};
        bool gotAtt = false;
        if (bg.slot >= 0 && bg.slot < 4) for (int ck = 0; ck < 4 && bCands[bg.slot][ck]; ++ck) {
            auto iw = worldAtts.find(bCands[bg.slot][ck]);
            if (iw != worldAtts.end()) { bXf = iw->second; gotAtt = true; break; }
            auto ia = atts.find(bCands[bg.slot][ck]);
            if (ia != atts.end()) { bXf = ia->second.xf; gotAtt = true; break; }
        }
        if (!gotAtt) {
            std::string ak = "a.bog" + std::to_string(bg.slot);
            auto iw = worldAtts.find(ak);
            if (iw != worldAtts.end()) bXf = iw->second;
            else { auto ia = atts.find(ak); if (ia != atts.end()) bXf = ia->second.xf; }
        }
        if (bg.rev) bXf = m4Mul(bXf, m4RotZ(3.14159265f));
        float animDist = 0.0f;
        if (!bc.empty()) {
            std::ifstream af(bc); std::string al;
            while (std::getline(af, al)) {
                std::string tl = lowStr(trimStr(al));
                if (tl.rfind("animdist", 0) == 0) {
                    size_t sp = 8; while (sp < tl.size() && (tl[sp] == ' ' || tl[sp] == '\t')) sp++;
                    animDist = std::strtof(tl.c_str() + sp, nullptr); break;
                }
            }
        }
        int bCnt = 0;
        if (!bm.empty()) {
            std::vector<uint8_t> bdone; std::vector<Mat4> bwm;
            std::unordered_map<std::string, std::unordered_map<std::string, AttPt>> bak;
            std::unordered_map<std::string, AttPt> bal; std::unordered_map<std::string, Mat4> bwa;
            bCnt = runMeshTable(ik->second, bb, br, bm, bXf, true, true, animDist, bg.rev ? -1.0f : 1.0f, bdone, bwm, bak, bal, bwa, nullptr);
        } else {
            for (const auto& kv : bb) if (endsWithCI(kv.first, ".im") && kv.first.find("shadow") == std::string::npos) {
                loadImFile(kv.second, bb, br, texC, bXf, true, nullptr, nullptr, false, animDist, bg.rev ? -1.0f : 1.0f);
                bCnt++; break;
            }
        }
        tzFileLog("BOGEY slot=%d rev=%d animdist=%.2f meshes=%d dir=%s", bg.slot, bg.rev ? 1 : 0, animDist, bCnt, baseName(ik->second).c_str());
        if (bCnt > 0) bogOk++;
    }
    g_cur.ready = true; char buf[160];
    std::snprintf(buf, sizeof(buf), "%s | %.0ft | %zu mesh | %dK tri | %d bog | %d att%s", m.isLoco?"LOKO":"GERBONG", m.massKg/1000.0f, g_cur.parts.size(), g_cur.tris/1000, bogOk, attOk, g_curHasHorn?" | WAV":"");
    g_status = buf; TZLOG("Loaded '%s': %s", m.name.c_str(), buf); g_cur.flip180 = true;
    auto ilf = atts.find("a.limfront");
    if (ilf != atts.end()) {
        if (ilf->second.xf.m[13] > 0.5f) g_cur.flip180 = false;
        else if (ilf->second.xf.m[13] < -0.5f) g_cur.flip180 = true;
    } else {
        auto icb = atts.find("a.cabfront");
        if (icb != atts.end() && icb->second.xf.m[13] > 0.5f) g_cur.flip180 = false;
    }
    for (auto& pt : g_cur.parts) {
        if (pt.lightGroup == 0) continue;
        float fz = g_cur.flip180 ? -pt.lightZ : pt.lightZ;
        if (std::fabs(fz) > 0.5f) pt.lightGroup = (fz < 0.0f) ? 1 : 2;
        tzFileLog("LMESH grp=%d z=%.2f bone=%s", pt.lightGroup, fz, pt.boneName.c_str());
    }
    g_cur.cabCams.clear(); g_cur.cabCamIdx = 0;
    float cabTx = 0.0f, cabTy = g_cur.flip180 ? -5.0f : 5.0f, cabTz = 2.75f;
    auto icf = atts.find("a.cabfront");
    if (icf != atts.end()) { cabTx = icf->second.xf.m[12]; cabTy = icf->second.xf.m[13]; cabTz = icf->second.xf.m[14]; }
    std::vector<CabCam> rawCams; int defCam = 0;
    if (!m.interiorKuid.empty()) {
        auto ii = findKuidIt(m.interiorKuid);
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
    auto loadKuidTex=[&](const std::string& ks,const char* hint,std::unordered_map<std::string,TexInfo>& tc)->TexInfo{
        TexInfo r; auto ik=findKuidIt(ks); if(ks.empty()||ik==g_kuidMap.end()) return r;
        std::unordered_map<std::string,std::string> kb,kr; indexDir(ik->second,"",kb,kr);
        std::string kc=findFile(ik->second,"config.txt",kb,kr), tn;
        if(!kc.empty()){ std::ifstream kf(kc); std::string kl; while(std::getline(kf,kl)){ kl=trimStr(stripTzLineComment(kl));
            if(lowStr(kl).rfind("texture",0)==0&&kl.size()>7&&(kl[7]==' '||kl[7]=='\t')){ tn=unquote(trimStr(kl.substr(7))); break; } } }
        if(!tn.empty()) r=loadTrainzTex(tn,ik->second,kb,kr,tc);
        if(!r.ok) for(const auto& kv:kb) if(kv.first.find(hint)!=std::string::npos&&(endsWithCI(kv.first,".tga")||endsWithCI(kv.first,".png")))
            { r=loadTrainzTex(kv.first,ik->second,kb,kr,tc); if(r.ok) break; }
        return r;
    };
    g_cur.coronas.clear(); g_cur.smokeEmitters.clear(); g_cur.smokePuffs.clear();
    g_cur.lightCol[0] = 1.0f; g_cur.lightCol[1] = 0.94f; g_cur.lightCol[2] = 0.59f;
    bool cfgHasLight = true;
    if (!cfg.empty()) {
        std::ifstream lf(cfg); std::string ln; int ld = 0;
        while (std::getline(lf, ln)) {
            ln = trimStr(stripTzLineComment(ln));
            if (ln.empty()) continue;
            if (ln == "{") { ld++; continue; } if (ln == "}") { ld = std::max(0, ld - 1); continue; }
            if (ln.back() == '{') { ld++; continue; }
            if (ld != 0) continue;
            size_t sp = 0; while (sp < ln.size() && (unsigned char)ln[sp] > ' ') sp++;
            std::string k = lowStr(unquote(ln.substr(0, sp))), v = sp < ln.size() ? unquote(ln.substr(sp)) : "";
            if (k == "light" && !v.empty()) cfgHasLight = (v != "0" && lowStr(v) != "false");
            else if (k == "light_color" && !v.empty()) {
                int rr = 255, gg = 240, bb = 150;
                if (std::sscanf(v.c_str(), "%d,%d,%d", &rr, &gg, &bb) == 3 ||
                    std::sscanf(v.c_str(), "%d %d %d", &rr, &gg, &bb) == 3) {
                    g_cur.lightCol[0] = std::clamp(rr / 255.0f, 0.0f, 1.0f);
                    g_cur.lightCol[1] = std::clamp(gg / 255.0f, 0.0f, 1.0f);
                    g_cur.lightCol[2] = std::clamp(bb / 255.0f, 0.0f, 1.0f);
                }
            }
        }
    }
    tzFileLog("LIGHT_CFG has=%d rgb=%.2f,%.2f,%.2f", cfgHasLight ? 1 : 0, g_cur.lightCol[0], g_cur.lightCol[1], g_cur.lightCol[2]);
    std::unordered_set<std::string> usedCorAtts;
    for (int i = 0; i < (int)meshes.size(); ++i) {
        const CfgMesh& cm = meshes[i];
        for (const auto& cor : cm.coronas) {
            if (cor.kind != "corona") continue;
            Mat4 fullXf = m4Id(); bool ok = false;
            auto ik = attsByKey.find(cm.key);
            if (ik != attsByKey.end()) {
                auto ia = ik->second.find(cor.att);
                if (ia != ik->second.end()) { fullXf = m4Mul(wMats[i], ia->second.xf); ok = true; }
            }
            if (!ok) {
                auto iw = worldAtts.find(cor.att);
                if (iw != worldAtts.end()) { fullXf = iw->second; ok = true; }
            }
            if (!ok) {
                auto io = attOwner.find(cor.att);
                if (io != attOwner.end()) {
                    auto okm = attsByKey.find(meshes[io->second].key);
                    if (okm != attsByKey.end()) {
                        auto ia = okm->second.find(cor.att);
                        if (ia != okm->second.end()) { fullXf = m4Mul(wMats[io->second], ia->second.xf); ok = true; }
                    }
                }
            }
            if (!ok) { tzFileLog("COR MISS mesh=%s att=%s", cm.key.c_str(), cor.att.c_str()); continue; }
            Mat4 gl = tzToGl(fullXf); CoronaInst ci;
            ci.pos[0] = g_cur.flip180 ? -gl.m[12] : gl.m[12];
            ci.pos[1] = gl.m[13];
            ci.pos[2] = g_cur.flip180 ? -gl.m[14] : gl.m[14];
            ci.isFront = (ci.pos[2] < 0.0f);
            ci.isSemboyan = (cor.att.find("sb_") != std::string::npos);
            ci.size = cor.size * (ci.isSemboyan ? 1.15f : 0.78f);
            ci.directional = cor.directional;
            if (!cor.texKuid.empty()) {
                TexInfo ti = loadKuidTex(cor.texKuid, "corona", texC);
                if (ti.ok) { ci.texId = ti.id; ci.hasTex = true; }
                ci.col[0] = 1.0f; ci.col[1] = 0.86f; ci.col[2] = 0.45f;
            } else if (!cor.texStr.empty()) {
                TexInfo ti = loadTrainzTex(cor.texStr, m.dir, byB, byR, texC);
                if (ti.ok) { ci.texId = ti.id; ci.hasTex = true; }
                ci.col[0] = 1.0f; ci.col[1] = 0.94f; ci.col[2] = 0.78f;
            } else {
                ci.col[0] = 1.0f; ci.col[1] = 0.96f; ci.col[2] = 0.84f;
            }
            if (ci.isSemboyan) { ci.col[0] = 0.25f; ci.col[1] = 1.0f; ci.col[2] = 0.45f; }
            usedCorAtts.insert(cor.att);
            g_cur.coronas.push_back(ci);
        }
    }
    if (m.isLoco && cfgHasLight) {
        for (const auto& kv : worldAtts) {
            if (usedCorAtts.count(kv.first)) continue;
            int at = classifyLightAtt(kv.first);
            if (at == 0) continue;
            Mat4 gl = tzToGl(kv.second);
            float px = g_cur.flip180 ? -gl.m[12] : gl.m[12];
            float py = gl.m[13];
            float pz = g_cur.flip180 ? -gl.m[14] : gl.m[14];
            if (std::fabs(px) > 2.2f || py < 0.35f || py > 4.6f || std::fabs(pz) < 1.2f) continue;
            bool dup = false;
            for (const auto& ex : g_cur.coronas) {
                float dx = ex.pos[0] - px, dy = ex.pos[1] - py, dz = ex.pos[2] - pz;
                if (dx*dx + dy*dy + dz*dz < 0.01f) { dup = true; break; }
            }
            if (dup) continue;
            CoronaInst ci;
            ci.pos[0] = px; ci.pos[1] = py; ci.pos[2] = pz;
            ci.isFront = (pz < 0.0f);
            ci.isSemboyan = (at == 2);
            ci.isRed = (at == 3);
            ci.directional = true;
            ci.hasTex = false;
            if (at == 1) {
                ci.col[0] = g_cur.lightCol[0]; ci.col[1] = g_cur.lightCol[1]; ci.col[2] = g_cur.lightCol[2];
                ci.size = (py > 2.2f) ? 0.38f : 0.28f;
            } else if (at == 2) {
                ci.col[0] = 0.25f; ci.col[1] = 1.0f; ci.col[2] = 0.45f;
                ci.size = 0.18f;
            } else {
                ci.col[0] = 1.0f; ci.col[1] = 0.18f; ci.col[2] = 0.14f;
                ci.size = 0.24f;
            }
            tzFileLog("AUTO_L att=%s t=%d pos=%.2f,%.2f,%.2f", kv.first.c_str(), at, px, py, pz);
            g_cur.coronas.push_back(ci);
        }
    }
    if(!smokes.empty()){
        TexInfo stx=loadKuidTex("<kuid:501228:99912>","smoke",texC);
        if(!stx.ok) for(const auto& kv:g_kuidMap) if(lowStr(kv.second).find("smoke")!=std::string::npos){ stx=loadKuidTex(kv.first,"smoke",texC); if(stx.ok) break; }
        bool added=false;
        for(const auto& sm:smokes){ auto ia=atts.find(sm.att); if(ia==atts.end()) continue;
            Mat4 gl=tzToGl(ia->second.xf); SmokeEmit em;
            em.pos[0]=g_cur.flip180?-gl.m[12]:gl.m[12]; em.pos[1]=gl.m[13]; em.pos[2]=g_cur.flip180?-gl.m[14]:gl.m[14];
            em.rate=std::max(em.rate,sm.rate>0.1f?sm.rate:4.0f); em.velocity=sm.velocity>0.2f?sm.velocity:2.2f;
            em.minSize=std::max(0.22f,sm.minSize); em.maxSize=std::max(em.minSize+0.8f,sm.maxSize); em.life=std::max(1.0f,sm.life);
            if(stx.ok){em.texId=stx.id;em.hasTex=true;} g_cur.smokeEmitters.push_back(em); added=true; if(g_cur.smokeEmitters.size()>=2) break;
        }
        if(!added){ SmokeEmit em; em.pos[0]=0;em.pos[1]=4.15f;em.pos[2]=-1.8f; if(stx.ok){em.texId=stx.id;em.hasTex=true;} g_cur.smokeEmitters.push_back(em); }
    }
    tzFileLog("FX v0.9.3b | kins=%d | coronas=%d | smokeEmit=%d",(int)g_cur.kins.size(),(int)g_cur.coronas.size(),(int)g_cur.smokeEmitters.size());
    for(size_t ci=0;ci<g_cur.coronas.size()&&ci<12;++ci){ const auto& cr=g_cur.coronas[ci]; tzFileLog("COR#%d pos=%.2f,%.2f,%.2f sz=%.2f f=%d sb=%d tx=%d",(int)ci,cr.pos[0],cr.pos[1],cr.pos[2],cr.size,cr.isFront?1:0,cr.isSemboyan?1:0,cr.hasTex?1:0); }
    g_hasEngSpec=false; float mKg=84000.0f, eMax=0.0f, eAcc=0.0f, eDec=0.0f, eDrg=0.0011f;
    auto rdKeyVal=[](const std::string& p,const char* want,float& out)->bool{
        std::ifstream f(p); if(!f) return false; std::string l;
        while(std::getline(f,l)){ l=trimStr(stripTzLineComment(l)); size_t sp=0;
            while(sp<l.size()&&(unsigned char)l[sp]>' ') sp++;
            if(lowStr(unquote(l.substr(0,sp)))==want && sp<l.size()){
                float v=std::strtof(unquote(l.substr(sp)).c_str(),nullptr);
                if(std::isfinite(v)&&v>0.0f){ out=v; return true; }
            }
        } return false;
    };
    if(!cfg.empty()) rdKeyVal(cfg,"mass",mKg);
    std::string engSpecDir;
    if(!m.engSpecKuid.empty()){ auto ies=findKuidIt(m.engSpecKuid); if(ies!=g_kuidMap.end()) engSpecDir=ies->second; }
    if(!engSpecDir.empty()){
        std::unordered_map<std::string,std::string> eb,er; indexDir(engSpecDir,"",eb,er);
        std::string ec=findFile(engSpecDir,"config.txt",eb,er);
        if(!ec.empty()){
            bool okM=rdKeyVal(ec,"maxspeed",eMax);
            rdKeyVal(ec,"max-accel",eAcc); rdKeyVal(ec,"max-decel",eDec); rdKeyVal(ec,"air-drag-coefficient",eDrg);
            if(okM){
                g_engMaxMps=std::clamp(eMax,12.0f,55.0f);
                g_engAccel=eAcc>0?std::clamp(eAcc/std::max(mKg,20000.0f)*24.0f,0.45f,1.80f):1.05f;
                g_engDecel=eDec>0?std::clamp(eDec/std::max(mKg,20000.0f)*1.8f,0.85f,2.60f):1.20f;
                g_engDrag=std::clamp(eDrg,0.0004f,0.006f); g_hasEngSpec=true;
            }
        }
    }
    tzFileLog("ENG v0.9.2a ok=%d spec=%s mass=%.0f max=%.1f acc=%.2f dec=%.2f",g_hasEngSpec?1:0,m.engSpecKuid.c_str(),mKg,g_engMaxMps,g_engAccel,g_engDecel);
    { auto ilf=atts.find("a.limfront"), ilb=atts.find("a.limback"); float zf=ilf!=atts.end()?tzToGl(ilf->second.xf).m[14]:0, zb=ilb!=atts.end()?tzToGl(ilb->second.xf).m[14]:0; if(g_cur.flip180){zf=-zf;zb=-zb;} tzFileLog("LIM %s cat=%s front=%.2f back=%.2f len=%.2f attOk=%d",m.isLoco?"LOKO":"GERBONG",m.catClass.c_str(),zf,zb,std::fabs(zf-zb),attOk);
    { float _z0=std::min(zf,zb), _z1=std::max(zf,zb); if(std::fabs(_z1-_z0)<3.0f){ float _hl=m.isLoco?7.6f:10.2f; _z0=-_hl; _z1=_hl; } g_modLim[g_cur.idx]={_z0,_z1}; g_modMass[g_cur.idx]=(m.massKg>0.0f?m.massKg:(m.isLoco?84000.0f:32000.0f)); } }
    tzFileLog("ORIENT flip180=%d | CAMS=%d def=%d | attMiss=%d", g_cur.flip180?1:0, (int)g_cur.cabCams.size(), g_cur.cabCamIdx, meshSkipped);
    tzFileLog("LOAD done: %s", buf);
}
static bool g_poseOn = false;
static TrainzPose g_pose{};
static bool (*g_carPoseFn)(float, TrainzPose&) = nullptr;
void buildModel(float m[16], const MeshPart& pt, float yOff, float tz) {
    Mat4 gxf = pt.glXf;
    if (pt.kinIdx >= 0 && pt.kinIdx < (int)g_cur.kins.size()) {
        const KinAnim& ka = g_cur.kins[pt.kinIdx];
        if (ka.mode != 0 && pt.kinBone >= 0)
            gxf = tzToGl(m4Mul(pt.worldTz, m4Mul(evalKinDelta(ka, pt.kinBone, kinNormT(ka.mode)), pt.localBoneTz)));
    }
    if (pt.isWheel && pt.wheelRadius > 0.1f && std::fabs(tz) > 0.0001f)
        gxf = m4Mul(gxf, m4RotX((tz * (g_cur.flip180 ? -1.0f : 1.0f)) / pt.wheelRadius * pt.wheelDir));
    const float* g = gxf.m; std::memcpy(m, g, 64);
    if (g_cur.flip180) { m[0]=-g[0]; m[2]=-g[2]; m[4]=-g[4]; m[6]=-g[6]; m[8]=-g[8]; m[10]=-g[10]; m[12]=-g[12]; m[14]=-g[14]; }
    if (g_poseOn) {
        float rx=-g_pose.fz, rz=g_pose.fx, bx=-g_pose.fx, bz=-g_pose.fz;
        for (int c=0; c<3; ++c) {
            float vx=m[c*4+0], vz=m[c*4+2];
            m[c*4+0]=rx*vx+bx*vz; m[c*4+2]=rz*vx+bz*vz;
        }
        float vx=m[12], vz=m[14];
        m[12]=rx*vx+bx*vz+g_pose.x;
        m[13]+=pt.tyExtra+0.38f+yOff+g_pose.y;
        m[14]=rz*vx+bz*vz+g_pose.z;
    } else { m[13] += pt.tyExtra + 0.38f + yOff; m[14] += tz; }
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
        if (!info.kuid.empty()) {
            g_kuidMap[info.kuid] = sub;
            static std::unordered_map<std::string, int> g_kv;
            std::string kb = kuidBase(info.kuid); int kv = kuidVer(info.kuid);
            if (g_kuidMap.find(kb) == g_kuidMap.end() || kv >= g_kv[kb]) { g_kuidMap[kb] = sub; g_kv[kb] = kv; }
        }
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
    uTzOpacity=uTzBaseCol=uTzSunDir=uTzSunCol=uTzFogCol=uTzFogD=uTzCamPos=uTzEmissive=-1;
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
    g_cacheDirty=true; g_consist.clear(); g_consistLocked=false; g_showConsist=false; g_lastLocoIdx=-1; g_previewIdx=-1; g_modLim.clear(); g_modMass.clear(); g_modMeta.clear(); g_consistSum="Belum ada rangkaian";
    g_allAssets.clear(); g_traincars.clear(); g_kuidMap.clear();
    const char* roots[] = {
        "/storage/emulated/0/TrainSim64/trains",
        "/storage/emulated/0/Download/TrainSim64/trains",
        "/storage/emulated/0/Android/data/dev.trainsim64/files/trains",
    };
    for (const char* r : roots) scanRoot(r);
    std::sort(g_traincars.begin(), g_traincars.end(), [](const TrainzModInfo& x, const TrainzModInfo& y){ return x.name < y.name; });
    TZLOG("trainzScanAll: %zu assets, %zu traincar(s), %zu kuid(s)", g_allAssets.size(), g_traincars.size(), g_kuidMap.size());
    if (g_consistFile.empty()) {
        static const char* kCF[] = {
            "/storage/emulated/0/TrainSim64/consist.krt",
            "/storage/emulated/0/Download/TrainSim64/consist.krt",
            "/storage/emulated/0/Android/data/dev.trainsim64/files/consist.krt",
        };
        for (const char* cp : kCF) {
            std::FILE* tf = std::fopen(cp, "rb");
            if (tf) { std::fclose(tf); g_consistFile = cp; break; }
        }
        if (g_consistFile.empty()) {
            g_consistFile = g_activeDir + "/../consist.krt";
        }
    }
    trainzConsistLoad(nullptr);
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
static std::string shortCarName(const std::string& nm) {
    if (nm.size() <= 14) return nm;
    size_t p = nm.find(" - "); std::string t = (p != std::string::npos && p + 3 < nm.size()) ? nm.substr(p + 3) : nm;
    if (t.rfind("JIRC ", 0) == 0) t = t.substr(5);
    p = t.find('['); if (p != std::string::npos && p > 2) t = trimStr(t.substr(0, p));
    p = t.find(" v"); if (p != std::string::npos && p > 2) t = trimStr(t.substr(0, p));
    return t.size() > 14 ? t.substr(0, 14) : t;
}
static float carMassKg(int idx) {
    auto it = g_modMass.find(idx); if (it != g_modMass.end()) return it->second;
    if (idx < 0 || idx >= (int)g_traincars.size()) return 32000.0f;
    return g_traincars[idx].massKg > 0.0f ? g_traincars[idx].massKg : (g_traincars[idx].isLoco ? 84000.0f : 32000.0f);
}
static void refreshConsistSum() {
    if (g_consist.empty()) { g_consistSum = "Rangkaian kosong (pilih mod + RANGKAI)"; return; }
    float totT = 0.0f; for (int idx : g_consist) totT += carMassKg(idx) / 1000.0f;
    std::string lead = shortCarName(g_traincars[g_consist[0]].name);
    char b[96];
    if (g_consist.size() == 1) std::snprintf(b, sizeof(b), "RANGKAIAN (1 | %.0ft): %s", totT, lead.c_str());
    else {
        int nTr = (int)g_consist.size() - 1;
        std::snprintf(b, sizeof(b), "RANGKAIAN (%zu | %.0ft): %s + %d %s", g_consist.size(), totT, lead.c_str(), nTr, nTr==1?shortCarName(g_traincars[g_consist[1]].name).c_str():"gerbong");
    }
    g_consistSum = b;
}
static void applyMeta(int idx) {
    auto it = g_modMeta.find(idx); if (it == g_modMeta.end()) return;
    const ModMeta& mm = it->second;
    g_curHornDir=mm.hornDir; g_curEngDir=mm.engDir; g_curName=mm.name; g_status=mm.status;
    g_curHasHorn=mm.hasHorn; g_hasEngSpec=mm.hasEngSpec;
    g_engMaxMps=mm.engMax; g_engAccel=mm.engAcc; g_engDecel=mm.engDec; g_engDrag=mm.engDrag;
}
static void flushDirtyCache() {
    if (!g_cacheDirty) return; g_cacheDirty = false;
    for (auto& kv : g_modCache) { g_cur = std::move(kv.second); freeLoaded(); }
    g_modCache.clear(); freeLoaded(); g_cur = LoadedMod{}; g_wantIdx = -1;
}
static void stashCur() {
    if (g_cur.ready && g_cur.idx >= 0) { g_modCache[g_cur.idx] = std::move(g_cur); g_cur = LoadedMod{}; }
}
static void restoreCur(int idx) {
    auto it = g_modCache.find(idx);
    if (it != g_modCache.end()) { g_cur = std::move(it->second); g_modCache.erase(it); applyMeta(idx); }
}
static bool ensureCarCached(int targetIdx, bool isLead) {
    if (targetIdx < 0 || targetIdx >= (int)g_traincars.size()) return false;
    if ((g_cur.ready && g_cur.idx == targetIdx) || g_modCache.count(targetIdx)) return true;
    stashCur();
    std::string svH=g_curHornDir,svE=g_curEngDir,svN=g_curName,svS=g_status;
    bool svHH=g_curHasHorn,svES=g_hasEngSpec; float svM=g_engMaxMps,svA=g_engAccel,svD=g_engDecel,svDr=g_engDrag;
    int svWant=g_wantIdx, svDef=g_deferFrames;
    g_wantIdx = targetIdx; g_deferFrames = 0; ensureLoaded();
    bool ok = (g_cur.ready && g_cur.idx == targetIdx);
    if (ok) {
        g_modMeta[targetIdx] = {g_curHornDir,g_curEngDir,g_curName,g_status,g_curHasHorn,g_hasEngSpec,g_engMaxMps,g_engAccel,g_engDecel,g_engDrag};
        g_modCache[targetIdx] = std::move(g_cur); g_cur = LoadedMod{};
    }
    if (!isLead) { g_curHornDir=svH; g_curEngDir=svE; g_curName=svN; g_status=svS; g_curHasHorn=svHH; g_hasEngSpec=svES; g_engMaxMps=svM; g_engAccel=svA; g_engDecel=svD; g_engDrag=svDr; }
    g_wantIdx = svWant; g_deferFrames = svDef; return ok;
}
static std::vector<int> buildDrawList(bool studio) {
    if (!g_consist.empty() && (!studio || g_showConsist)) return g_consist;
    if (g_previewIdx >= 0 && g_previewIdx < (int)g_traincars.size()) return {g_previewIdx};
    if (g_wantIdx >= 0 && g_wantIdx < (int)g_traincars.size()) return {g_wantIdx};
    return {};
}
static void prepConsistFrame(const std::vector<int>& list, bool studio) {
    flushDirtyCache();
    if (!studio && g_deferFrames > 0) g_deferFrames = 0;
    for (size_t i = 0; i < list.size(); ++i) {
        int idx = list[i];
        if ((g_cur.ready && g_cur.idx == idx) || g_modCache.count(idx)) continue;
        if (g_deferFrames > 0) { g_deferFrames--; break; }
        ensureCarCached(idx, i == 0); break;
    }
}
static void computeOffsets(const std::vector<int>& list, std::vector<float>& outZ, float& outCenter) {
    outZ.assign(list.size(), 0.0f); outCenter = 0.0f; if (list.empty()) return;
    float zMin=-7.6f, zMax=7.6f;
    for (size_t i=0; i<list.size(); ++i) {
        auto it=g_modLim.find(list[i]);
        float zf=it!=g_modLim.end()?it->second.zFront:(g_traincars[list[i]].isLoco?-7.6f:-10.2f);
        float zr=it!=g_modLim.end()?it->second.zRear:(g_traincars[list[i]].isLoco?7.6f:10.2f);
        if (i==0) { outZ[0]=0.0f; zMin=zf; zMax=zr; }
        else {
            auto itp=g_modLim.find(list[i-1]);
            float pzr=itp!=g_modLim.end()?itp->second.zRear:(g_traincars[list[i-1]].isLoco?7.6f:10.2f);
            outZ[i]=outZ[i-1]+pzr-zf+0.08f; zMin=std::min(zMin,outZ[i]+zf); zMax=std::max(zMax,outZ[i]+zr);
        }
    }
    outCenter = 0.5f * (zMin + zMax);
}
void trainzRequestLoad(int traincarIdx) {
    g_previewIdx = traincarIdx; g_wantIdx = traincarIdx;
    if (traincarIdx>=0 && traincarIdx<(int)g_traincars.size()) {
        if (g_traincars[traincarIdx].isLoco) g_lastLocoIdx = traincarIdx;
        if (!g_consistLocked) { g_consist = {traincarIdx}; g_showConsist = false; refreshConsistSum(); }
        if ((g_cur.ready && g_cur.idx == traincarIdx) || g_modCache.count(traincarIdx)) applyMeta(traincarIdx);
        else { g_deferFrames = 1; g_status = "Memuat mod..."; g_curName = g_traincars[traincarIdx].name; }
    }
}
void trainzSetConsistFile(const char* path) { g_consistFile = (path && path[0]) ? path : ""; }
bool trainzConsistSave(const char* path) {
    const char* dst = (path && path[0]) ? path : g_consistFile.c_str();
    if (!dst || !dst[0]) return false;
    std::FILE* f = std::fopen(dst, "wb");
    if (!f) return false;
    std::fprintf(f, "TS64_CONSIST 1\n%d %d\n", g_showConsist ? 1 : 0, g_consistLocked ? 1 : 0);
    for (int idx : g_consist) {
        if (idx >= 0 && idx < (int)g_traincars.size()) {
            std::string nm = g_traincars[idx].name;
            for (char& ch : nm) if (ch == '\r' || ch == '\n') ch = ' ';
            std::fprintf(f, "%s\n", nm.c_str());
        }
    }
    std::fclose(f);
    return true;
}
int trainzConsistLoad(const char* path) {
    const char* src = (path && path[0]) ? path : g_consistFile.c_str();
    if (!src || !src[0]) return -1;
    std::FILE* f = std::fopen(src, "rb");
    if (!f) return -1;
    char buf[512];
    if (!std::fgets(buf, sizeof(buf), f) || std::strncmp(buf, "TS64_CONSIST 1", 14) != 0) {
        std::fclose(f); return -1;
    }
    int svShow = 0, svLock = 0;
    if (std::fgets(buf, sizeof(buf), f)) std::sscanf(buf, "%d %d", &svShow, &svLock);
    std::vector<int> loaded;
    while ((int)loaded.size() < 8 && std::fgets(buf, sizeof(buf), f)) {
        std::string nm(buf);
        while (!nm.empty() && (nm.back() == '\n' || nm.back() == '\r')) nm.pop_back();
        if (nm.empty()) continue;
        int hit = -1;
        for (size_t i = 0; i < g_traincars.size(); ++i) {
            if (g_traincars[i].name == nm) { hit = (int)i; break; }
        }
        if (hit >= 0) loaded.push_back(hit);
    }
    std::fclose(f);
    if (loaded.empty()) return -1;
    g_consist = loaded;
    g_consistLocked = (svLock != 0) && (g_consist.size() > 1);
    g_showConsist = (svShow != 0) || (g_consist.size() > 1);
    g_previewIdx = g_consist[0];
    if (g_traincars[g_consist[0]].isLoco) g_lastLocoIdx = g_consist[0];
    refreshConsistSum();
    return g_consist[0];
}
void trainzConsistAdd(int traincarIdx) {
    if (traincarIdx < 0 || traincarIdx >= (int)g_traincars.size() || g_consist.size() >= 8) return;
    if (!g_consistLocked) {
        g_consistLocked = true; g_consist.clear();
        if (!g_traincars[traincarIdx].isLoco && g_lastLocoIdx >= 0 && g_lastLocoIdx < (int)g_traincars.size()) g_consist.push_back(g_lastLocoIdx);
    }
    g_consist.push_back(traincarIdx); g_showConsist = true; refreshConsistSum(); trainzConsistSave(nullptr);
}
void trainzConsistPop() { if (g_consist.size() > 1) g_consist.pop_back(); if (g_consist.size() <= 1) g_consistLocked = false; refreshConsistSum(); trainzConsistSave(nullptr); }
void trainzConsistReset() {
    g_consistLocked = false; g_showConsist = false; g_consist.clear();
    if (g_previewIdx >= 0 && g_previewIdx < (int)g_traincars.size()) g_consist.push_back(g_previewIdx);
    refreshConsistSum(); trainzConsistSave(nullptr);
}
void trainzToggleConsistView() { g_showConsist = !g_showConsist; trainzConsistSave(nullptr); }
bool trainzIsConsistView() { return g_showConsist; }
int trainzGetConsistCount() { return (int)g_consist.size(); }
const char* trainzGetConsistSummary() { return g_consistSum.c_str(); }

static void trainzDrawShadowOne(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz) {
    (void)uShLS; (void)ls16; ensureLoaded(); if (!g_cur.ready || uShModel < 0) return;
    glDisable(GL_CULL_FACE);
    for (const auto& pt : g_cur.parts) {
        if (pt.alphaMode == 2 || pt.lightGroup != 0) continue;
        float mod[16]; buildModel(mod, pt, yOff, tz);
        glUniformMatrix4fv(uShModel, 1, GL_FALSE, mod);
        glBindVertexArray(pt.vao); glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
    }
    glBindVertexArray(0); glEnable(GL_CULL_FACE);
}
void trainzSetPose(bool on, float x, float y, float z, float fx, float fz) {
    float l = std::hypot(fx, fz);
    g_poseOn = on && (l > 1e-5f);
    if (g_poseOn) g_pose = {x, y, z, fx / l, fz / l};
}
void trainzSetCarPoseFn(bool (*fn)(float, TrainzPose&)) { g_carPoseFn = fn; }
void trainzDrawShadow(GLint uShLS, GLint uShModel, const float* ls16, float yOff, float tz) {
    bool studio = (yOff < -0.1f);
    bool svPO = g_poseOn; TrainzPose svP = g_pose; if (studio) g_poseOn = false;
    std::vector<int> list = buildDrawList(studio);
    if (list.empty()) { trainzDrawShadowOne(uShLS, uShModel, ls16, yOff, tz); g_poseOn=svPO; g_pose=svP; return; }
    prepConsistFrame(list, studio);
    std::vector<float> oz; float zc=0.0f; computeOffsets(list, oz, zc);
    float baseTz = (studio && list.size()>1) ? (tz-zc) : tz;
    stashCur(); g_inConsistDraw=true;
    for (size_t i=0; i<list.size(); ++i) {
        auto it=g_modCache.find(list[i]); if(it==g_modCache.end()||!it->second.ready) continue;
        TrainzPose cp=svP; if(!studio&&svPO&&g_carPoseFn) g_carPoseFn(oz[i]-oz[0], cp); g_pose=cp;
        std::swap(g_cur, it->second);
        trainzDrawShadowOne(uShLS, uShModel, ls16, yOff, baseTz+oz[i]);
        std::swap(g_cur, it->second);
    }
    g_poseOn=svPO; g_pose=svP; g_inConsistDraw=false; restoreCur(list[0]);
}
static void trainzDrawMainOne(GLuint mainProg, const float* vp16, const float* ls16,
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
    glActiveTexture(GL_TEXTURE0); glDisable(GL_CULL_FACE); glUniform1i(uTzEmissive, 0);
    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) { glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDepthMask(GL_FALSE); }
        for (const auto& pt : g_cur.parts) {
            if (pt.lightGroup != 0 || (pass == 0 && pt.alphaMode == 2) || (pass == 1 && pt.alphaMode != 2)) continue;
            float mod[16]; buildModel(mod, pt, yOff, tz);
            glUniformMatrix4fv(uTzMod, 1, GL_FALSE, mod); glUniform1i(uTzHasTex, pt.hasTex ? 1 : 0);
            glUniform1i(uTzAlphaMode, pt.alphaMode); glUniform1f(uTzOpacity, pt.opacity); glUniform3fv(uTzBaseCol, 1, pt.baseCol);
            glBindTexture(GL_TEXTURE_2D, pt.hasTex ? pt.texId : 0);
            glBindVertexArray(pt.vao); glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
        }
        if (pass == 1) { glDepthMask(GL_TRUE); glDisable(GL_BLEND); }
    }
    // v0.9.0a FX pass
    float fxDt=std::clamp(g_sim.dt,0.0f,0.05f); g_sim.dt=0.0f;
    if(!studio&&g_sim.inDrive&&fxDt>0.0f){
        static uint32_t rng=0x1234567u;
        auto fr=[&](){ rng=rng*1664525u+1013904223u; return (float)((rng>>8)&0xFFFF)/65535.0f; };
        float tf=g_sim.thr/8.0f;
        for(auto& em:g_cur.smokeEmitters){ em.acc+=fxDt*(2.5f+tf*14.0f);
            while(em.acc>=1.0f&&g_cur.smokePuffs.size()<72){ em.acc-=1.0f; SmokePuff pf;
                float ex=g_cur.flip180?-em.pos[0]:em.pos[0], ez=g_cur.flip180?-em.pos[2]:em.pos[2]; if(g_poseOn){float rx=-g_pose.fz,rz=g_pose.fx,bx=-g_pose.fx,bz=-g_pose.fz; pf.pos[0]=rx*ex+bx*ez+g_pose.x+(fr()-0.5f)*0.22f; pf.pos[1]=em.pos[1]+0.38f+yOff+g_pose.y; pf.pos[2]=rz*ex+bz*ez+g_pose.z+(fr()-0.5f)*0.22f;} else{pf.pos[0]=ex+(fr()-0.5f)*0.22f; pf.pos[1]=em.pos[1]+0.38f+yOff; pf.pos[2]=ez+tz+(fr()-0.5f)*0.22f;}
                pf.vel[0]=(fr()-0.5f)*0.35f; pf.vel[1]=em.velocity*(0.65f+tf*1.15f); pf.vel[2]=(fr()-0.5f)*0.35f;
                pf.age=0; pf.life=em.life*(0.75f+0.5f*fr()); pf.s0=em.minSize*(0.8f+0.7f*tf); pf.s1=em.maxSize*(0.75f+0.9f*tf);
                float sh=0.62f-0.36f*tf; pf.col[0]=sh;pf.col[1]=sh;pf.col[2]=sh+0.02f;pf.col[3]=0.22f+0.32f*tf;
                pf.texId=em.texId; pf.hasTex=em.hasTex; g_cur.smokePuffs.push_back(pf);
            }
        }
        for(size_t i=0;i<g_cur.smokePuffs.size();){ auto& pf=g_cur.smokePuffs[i]; pf.age+=fxDt;
            if(pf.age>=pf.life){ g_cur.smokePuffs[i]=g_cur.smokePuffs.back(); g_cur.smokePuffs.pop_back(); continue; }
            pf.pos[0]+=pf.vel[0]*fxDt; pf.pos[1]+=pf.vel[1]*fxDt; pf.pos[2]+=pf.vel[2]*fxDt; pf.vel[1]*=(1.0f-fxDt*0.45f); ++i;
        }
    }
    if (g_sim.headlightOn && g_tzProg) {
        bool hlFwdM = (g_sim.rev != 0);
        bool anyLM = false;
        for (const auto& pt : g_cur.parts) {
            if (pt.lightGroup == 0) continue;
            bool vis = (pt.lightGroup == 3) || (pt.lightGroup == 1 && (hlFwdM || studio)) || (pt.lightGroup == 2 && !hlFwdM && !studio);
            if (!vis) continue;
            if (!anyLM) {
                glUseProgram(g_tzProg);
                glUniformMatrix4fv(uTzVP, 1, GL_FALSE, vp16);
                glUniform1i(uTzStudio, studio ? 1 : 0);
                glUniform1i(uTzEmissive, 1);
                glUniform1i(uTzTex, 0);
                glActiveTexture(GL_TEXTURE0);
                glDisable(GL_CULL_FACE);
                glDepthMask(GL_FALSE);
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE);
                anyLM = true;
            }
            float mod[16]; buildModel(mod, pt, yOff, tz);
            glUniformMatrix4fv(uTzMod, 1, GL_FALSE, mod);
            glUniform1i(uTzHasTex, pt.hasTex ? 1 : 0);
            glUniform1i(uTzAlphaMode, pt.alphaMode);
            glUniform1f(uTzOpacity, pt.opacity);
            glUniform3fv(uTzBaseCol, 1, pt.baseCol);
            glBindTexture(GL_TEXTURE_2D, pt.hasTex ? pt.texId : 0);
            glBindVertexArray(pt.vao);
            glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
        }
        if (anyLM) {
            glUniform1i(uTzEmissive, 0);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }
    if(g_fxProg&&((!studio&&!g_cur.smokePuffs.empty())||g_sim.headlightOn)){
        auto vl=[](float x,float y,float z){ float l=std::sqrt(x*x+y*y+z*z); return l>1e-5f?l:1.0f; };
        float rl=vl(vp16[0],vp16[4],vp16[8]), ul=vl(vp16[1],vp16[5],vp16[9]);
        float cR[3]={vp16[0]/rl,vp16[4]/rl,vp16[8]/rl}, cU[3]={vp16[1]/ul,vp16[5]/ul,vp16[9]/ul};
        glUseProgram(g_fxProg); glUniformMatrix4fv(uFxVP,1,GL_FALSE,vp16); glUniform3fv(uFxR,1,cR); glUniform3fv(uFxU,1,cU);
        glUniform1i(uFxTex,0); glActiveTexture(GL_TEXTURE0); glDisable(GL_CULL_FACE); glDepthMask(GL_FALSE); glEnable(GL_BLEND); glBindVertexArray(g_fxVao);
        if(!studio&&!g_cur.smokePuffs.empty()){ glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA); glUniform1i(uFxAdd,0);
            for(const auto& pf:g_cur.smokePuffs){ float k=pf.age/pf.life, sz=pf.s0+(pf.s1-pf.s0)*k, a=pf.col[3]*(1.0f-k)*(k<0.15f?k/0.15f:1.0f);
                glUniform3fv(uFxPos,1,pf.pos); glUniform1f(uFxSz,sz); glUniform4f(uFxCol,pf.col[0],pf.col[1],pf.col[2],a);
                glUniform1i(uFxHasTex,pf.hasTex?1:0); glBindTexture(GL_TEXTURE_2D,pf.hasTex?pf.texId:0); glDrawArrays(GL_TRIANGLES,0,6);
            }
        }
        if(g_sim.headlightOn&&!g_cur.coronas.empty()){ glBlendFunc(GL_SRC_ALPHA,GL_ONE); glUniform1i(uFxAdd,1);
            for(const auto& ci:g_cur.coronas){ float fzS=ci.isFront?-1.0f:1.0f; float lx=g_cur.flip180?-ci.pos[0]:ci.pos[0], lz=g_cur.flip180?-ci.pos[2]:ci.pos[2]; float wp[3]={lx,ci.pos[1]+0.38f+yOff,lz+tz}; if(g_poseOn){float rx=-g_pose.fz,rz=g_pose.fx,bx=-g_pose.fx,bz=-g_pose.fz; wp[0]=rx*lx+bx*lz+g_pose.x; wp[1]=ci.pos[1]+0.38f+yOff+g_pose.y; wp[2]=rz*lx+bz*lz+g_pose.z;}
                float dx=cam[0]-wp[0],dy=cam[1]-wp[1],dz=cam[2]-wp[2],d2=dx*dx+dy*dy+dz*dz; if(d2<0.45f) continue;
                float dl=std::sqrt(d2); wp[0]+=dx/dl*0.06f; wp[1]+=dy/dl*0.04f; wp[2]+=dz/dl*0.06f;
                float wdx=0.0f, wdz=fzS; if(g_poseOn){ wdx=-g_pose.fx*fzS; wdz=-g_pose.fz*fzS; }
                float fdot=(dx*wdx+dz*wdz)/dl; if(ci.directional && fdot<-0.45f) continue;
                float angF=ci.directional?std::clamp((fdot+0.45f)/0.85f,0.30f,1.0f):1.0f;
                bool hlFwdC=(g_sim.rev!=0); float bo=angF*(ci.isSemboyan?0.85f:(ci.isRed?((ci.isFront!=hlFwdC)?0.90f:0.06f):(((ci.isFront&&hlFwdC)||(!ci.isFront&&!hlFwdC)||(studio&&ci.isFront))?1.0f:0.25f))); if(bo<0.10f) continue;
                glUniform3fv(uFxPos,1,wp); glUniform1f(uFxSz,ci.size); glUniform4f(uFxCol,ci.col[0],ci.col[1],ci.col[2],bo);
                glUniform1i(uFxHasTex,ci.hasTex?1:0); glBindTexture(GL_TEXTURE_2D,ci.hasTex?ci.texId:0); glDrawArrays(GL_TRIANGLES,0,6);
                if(!ci.isSemboyan&&bo>0.4f){ glUniform1f(uFxSz,ci.size*1.75f); glUniform4f(uFxCol,ci.col[0],ci.col[1],ci.col[2],bo*0.18f); glUniform1i(uFxHasTex,0); glBindTexture(GL_TEXTURE_2D,0); glDrawArrays(GL_TRIANGLES,0,6); }
            }
        }
        if(g_sim.headlightOn && (studio || g_camMode != 1)){
            bool hlFwd=(g_sim.rev!=0); float dzF=hlFwd?-1.0f:1.0f;
            int nTop=0; float topS[4][3];
            auto pushTop = [&](const auto& ci){
                float lx=g_cur.flip180?-ci.pos[0]:ci.pos[0], lz=g_cur.flip180?-ci.pos[2]:ci.pos[2];
                if(g_poseOn){ float rx=-g_pose.fz,rz=g_pose.fx,bx=-g_pose.fx,bz=-g_pose.fz;
                    topS[nTop][0]=rx*lx+bx*lz+g_pose.x; topS[nTop][1]=ci.pos[1]+0.38f+yOff+g_pose.y; topS[nTop][2]=rz*lx+bz*lz+g_pose.z; }
                else { topS[nTop][0]=lx; topS[nTop][1]=ci.pos[1]+0.38f+yOff; topS[nTop][2]=lz+tz; }
                nTop++;
            };
            for(const auto& ci:g_cur.coronas){
                if(!ci.isSemboyan&&!ci.isRed&&ci.isFront==hlFwd&&ci.pos[1]>2.2f&&nTop<4) pushTop(ci);
            }
            if(nTop==0){
                for(const auto& ci:g_cur.coronas){
                    if(!ci.isSemboyan&&!ci.isRed&&ci.isFront==hlFwd&&ci.pos[1]>0.5f&&nTop<4) pushTop(ci);
                }
            }
            if(nTop>0&&!studio&&g_camMode!=1&&g_bmProg&&g_bmCnt>0){
                float cx=0,cy=0,cz=0; for(int k=0;k<nTop;++k){ cx+=topS[k][0]; cy+=topS[k][1]; cz+=topS[k][2]; }
                cx/=nTop; cy/=nTop; cz/=nTop;
                float sF = -dzF;
                float hx = g_poseOn ? (g_pose.fx * sF) : 0.0f;
                float hz = g_poseOn ? (g_pose.fz * sF) : dzF;
                float dyB=-0.11f, dlB=std::sqrt(1.0f+dyB*dyB), bD[3]={hx/dlB,dyB/dlB,hz/dlB};
                float bR[3]={-hz,0.0f,hx}, bU[3]={-hx*dyB/dlB,1.0f/dlB,-hz*dyB/dlB};
                float ori[3]={cx,cy,cz};
                glBlendFunc(GL_SRC_ALPHA,GL_ONE); glUseProgram(g_bmProg); glBindVertexArray(g_bmVao);
                glUniformMatrix4fv(uBmVP,1,GL_FALSE,vp16); glUniform3fv(uBmCam,1,cam);
                glUniform3fv(uBmOri,1,ori); glUniform3fv(uBmR,1,bR); glUniform3fv(uBmU,1,bU); glUniform3fv(uBmD,1,bD);
                glUniform4f(uBmP,0.18f,1.55f,19.0f,(1.55f-0.18f)/19.0f);
                glUniform4f(uBmCol,g_cur.lightCol[0],g_cur.lightCol[1],g_cur.lightCol[2],0.09f); glDrawArrays(GL_TRIANGLES,0,g_bmCnt);
                glUniform4f(uBmP,0.30f,2.9f,25.0f,(2.9f-0.30f)/25.0f);
                glUniform4f(uBmCol,g_cur.lightCol[0],g_cur.lightCol[1],g_cur.lightCol[2],0.04f); glDrawArrays(GL_TRIANGLES,0,g_bmCnt);
            }
        }
        glDepthMask(GL_TRUE); glDisable(GL_BLEND);
    }
    glBindVertexArray(0); glEnable(GL_CULL_FACE);
    if (uShM >= 0) { glActiveTexture(GL_TEXTURE0 + shUnit); glBindTexture(GL_TEXTURE_2D, (GLuint)shTex); }
    glActiveTexture(GL_TEXTURE0); glUseProgram(mainProg);
}
void trainzDrawMain(GLuint mainProg, const float* vp16, const float* ls16, const float* sunDir3, const float* sunCol3, const float* fogCol3, float fogD, int shadowMode, bool studio, float yOff, float tz) {
    bool svPO = g_poseOn; TrainzPose svP = g_pose; if (studio) g_poseOn = false;
    std::vector<int> list = buildDrawList(studio);
    if (list.empty()) { trainzDrawMainOne(mainProg, vp16, ls16, sunDir3, sunCol3, fogCol3, fogD, shadowMode, studio, yOff, tz); g_poseOn=svPO; g_pose=svP; return; }
    prepConsistFrame(list, studio);
    std::vector<float> oz; float zc=0.0f; computeOffsets(list, oz, zc);
    float baseTz = (studio && list.size()>1) ? (tz-zc) : tz;
    stashCur(); bool svHL=g_sim.headlightOn; float svDt=g_sim.dt; g_inConsistDraw=true;
    for (size_t i=0; i<list.size(); ++i) {
        auto it=g_modCache.find(list[i]); if(it==g_modCache.end()||!it->second.ready) continue;
        g_sim.headlightOn=(i==0)?svHL:false; g_sim.dt=(i==0)?svDt:0.0f;
        TrainzPose cp=svP; if(!studio&&svPO&&g_carPoseFn) g_carPoseFn(oz[i]-oz[0], cp); g_pose=cp;
        std::swap(g_cur, it->second);
        trainzDrawMainOne(mainProg, vp16, ls16, sunDir3, sunCol3, fogCol3, fogD, shadowMode, studio, yOff, baseTz+oz[i]);
        std::swap(g_cur, it->second);
    }
    g_poseOn=svPO; g_pose=svP; g_inConsistDraw=false; g_sim.headlightOn=svHL; g_sim.dt=0.0f; restoreCur(list[0]);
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

void trainzSetSimState(float dt,bool headlightOn,int rev02,int thr08,int dyn08,int trn04,int ind0100,float speedMps,float mrPsi,float eqPsi,float tpPsi,float bcPsi,bool hornOn,bool inDrive){
    g_sim.dt+=std::clamp(dt,0.0f,0.05f); g_sim.simTime+=std::clamp(dt,0.0f,0.05f);
    g_sim.headlightOn=headlightOn; g_sim.rev=rev02; g_sim.thr=thr08; g_sim.dyn=dyn08; g_sim.trn=trn04; g_sim.ind=ind0100;
    g_sim.speedMps=speedMps; g_sim.mrPsi=mrPsi; g_sim.eqPsi=eqPsi; g_sim.tpPsi=tpPsi; g_sim.bcPsi=bcPsi; g_sim.hornOn=hornOn; g_sim.inDrive=inDrive;
}

bool trainzGetEngineSpec(float& maxMps,float& accelMps2,float& decelMps2,float& dragK){
    if(!g_hasEngSpec) return false;
    float sc=1.0f;
    if(g_consist.size()>1){ float lm=std::max(carMassKg(g_consist[0]),20000.0f), tm=0.0f; for(int idx:g_consist) tm+=carMassKg(idx); sc=std::clamp(lm/std::max(tm,lm),0.25f,1.0f); }
    maxMps=g_engMaxMps; accelMps2=g_engAccel*sc; decelMps2=g_engDecel*std::clamp(0.65f+0.35f*sc,0.55f,1.0f); dragK=g_engDrag; return true;
}

// --- v0.9.6 N3V Scenery Library ---
static std::vector<SceneryAssetInfo> g_sceneryAssets;
static std::unordered_map<int, LoadedMod> g_sceneryCache;
static bool g_sceneryScanned = false;
static bool g_sceneryDirty = false;

static void freeLoadedModGl(LoadedMod& lm) {
    for (auto& p : lm.parts) {
        if (p.vao) glDeleteVertexArrays(1, &p.vao);
        if (p.vbo) glDeleteBuffers(1, &p.vbo);
        if (p.ibo) glDeleteBuffers(1, &p.ibo);
    }
    for (GLuint t : lm.textures) if (t) glDeleteTextures(1, &t);
    lm.parts.clear();
    lm.textures.clear();
    lm.ready = false;
    lm.tris = 0;
}

static void sceneryWalkFiles(const std::string& base, const std::string& cur, int depth,
    std::unordered_map<std::string, std::string>& byB,
    std::unordered_map<std::string, std::string>& byR,
    std::vector<std::string>& ims) {
    if (depth > 4) return;
    DIR* d = opendir(cur.c_str());
    if (!d) return;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::string full = cur + "/" + e->d_name;
        struct stat st{};
        if (stat(full.c_str(), &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            sceneryWalkFiles(base, full, depth + 1, byB, byR, ims);
        } else if (S_ISREG(st.st_mode)) {
            std::string rel = (full.size() > base.size() + 1) ? full.substr(base.size() + 1) : e->d_name;
            byB[lowStr(e->d_name)] = full;
            byR[lowStr(rel)] = full;
            if (endsWithCI(rel, ".im")) ims.push_back(full);
        }
    }
    closedir(d);
}

void sceneryScanAll() {
    g_sceneryAssets.clear();
    g_sceneryDirty = true;
    g_sceneryScanned = true;
    static const char* kRoots[2] = {"/sdcard/TrainSim64/scenery", "/storage/emulated/0/TrainSim64/scenery"};
    std::string root;
    DIR* d = nullptr;
    for (const char* r : kRoots) {
        d = opendir(r);
        if (d) { root = r; break; }
    }
    if (!d) { tzFileLog("SCENERY SCAN: folder tidak ditemukan"); return; }
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::string dir = root + "/" + e->d_name;
        struct stat st{};
        if (stat(dir.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) continue;
        std::unordered_map<std::string, std::string> byB, byR;
        std::vector<std::string> ims;
        sceneryWalkFiles(dir, dir, 0, byB, byR, ims);
        if (ims.empty()) continue;
        std::sort(ims.begin(), ims.end(), [](const std::string& a, const std::string& b) {
            std::string la = lowStr(baseName(a)), lb = lowStr(baseName(b));
            bool aBad = (la.find("shadow") != std::string::npos || la.find("night") != std::string::npos);
            bool bBad = (lb.find("shadow") != std::string::npos || lb.find("night") != std::string::npos);
            if (aBad != bBad) return !aBad;
            if (a.size() != b.size()) return a.size() < b.size();
            return a < b;
        });
        SceneryAssetInfo info;
        info.dir = dir;
        info.name = e->d_name;
        info.imPath = ims[0];
        g_sceneryAssets.push_back(std::move(info));
    }
    closedir(d);
    std::sort(g_sceneryAssets.begin(), g_sceneryAssets.end(),
        [](const SceneryAssetInfo& a, const SceneryAssetInfo& b) { return lowStr(a.name) < lowStr(b.name); });
    tzFileLog("SCENERY SCAN: %zu aset dari %s", g_sceneryAssets.size(), root.c_str());
}

const std::vector<SceneryAssetInfo>& sceneryGetAssets() {
    if (!g_sceneryScanned) sceneryScanAll();
    return g_sceneryAssets;
}

struct ScnMt { std::string name, rel, path; int ac = -1; bool night = false; float px = 0, py = 0, pz = 0; };
static void scnParseMeshTable(const std::string& cfgPath,
    const std::unordered_map<std::string, std::string>& byB,
    const std::unordered_map<std::string, std::string>& byR,
    std::vector<ScnMt>& out) {
    FILE* f = std::fopen(cfgPath.c_str(), "r"); if (!f) return;
    auto tr = [](std::string x) {
        size_t a = 0, b = x.size();
        while (a < b && std::isspace((unsigned char)x[a])) ++a;
        while (b > a && std::isspace((unsigned char)x[b-1])) --b;
        return x.substr(a, b - a);
    };
    char buf[512]; bool waitMT = false, inMT = false; int depth = 0; ScnMt cur;
    while (std::fgets(buf, sizeof(buf), f)) {
        std::string t = tr(buf); if (t.empty() || t[0] == ';' || (t.size()>1 && t[0]=='/' && t[1]=='/')) continue;
        if (t == "}") {
            if (inMT) {
                if (depth == 2) { if (!cur.rel.empty()) out.push_back(cur); cur = ScnMt{}; }
                if (--depth <= 0) inMT = false;
            }
            continue;
        }
        bool openB = (t.back() == '{');
        if (!inMT) {
            std::string h = lowStr(tr(openB ? t.substr(0, t.size()-1) : t));
            if (h == "mesh-table") { if (openB) { inMT = true; depth = 1; } else waitMT = true; }
            else if (waitMT && t[0] == '{') { inMT = true; depth = 1; waitMT = false; }
            else waitMT = false;
            continue;
        }
        if (depth == 1) {
            std::string nm = lowStr(tr(openB ? t.substr(0, t.size()-1) : t));
            if (t[0] != '{' && !nm.empty()) cur.name = nm;
            if (openB || t[0] == '{') ++depth;
            continue;
        }
        if (t[0] == '{' || openB) { ++depth; continue; }
        if (depth != 2) continue;
        size_t sp = 0; while (sp < t.size() && !std::isspace((unsigned char)t[sp])) ++sp;
        std::string k = lowStr(t.substr(0, sp)), v = tr(t.substr(sp));
        if (v.size() >= 2 && v.front() == '"') { size_t q = v.find('"', 1); if (q != std::string::npos) v = v.substr(1, q-1); }
        if (k == "mesh") { std::replace(v.begin(), v.end(), '\\', '/'); while (v.size()>=2 && v[0]=='.' && v[1]=='/') v.erase(0,2); cur.rel = v; }
        else if (k == "auto-create") cur.ac = std::atoi(v.c_str());
        else if (k == "night-mesh-base") cur.night = true;
        else if (k == "position") std::sscanf(v.c_str(), "%f , %f , %f", &cur.px, &cur.py, &cur.pz);
    }
    std::fclose(f);
    for (auto& e : out) {
        std::string lr = lowStr(e.rel);
        auto itR = byR.find(lr);
        if (itR != byR.end()) e.path = itR->second;
        else { auto itB = byB.find(lowStr(baseName(lr))); if (itB != byB.end()) e.path = itB->second; }
    }
}
static LoadedMod* sceneryEnsureAsset(int idx) {
    auto it = g_sceneryCache.find(idx); if (it != g_sceneryCache.end()) return &it->second;
    if (idx < 0 || idx >= (int)g_sceneryAssets.size()) return nullptr;
    const SceneryAssetInfo& info = g_sceneryAssets[idx];
    std::unordered_map<std::string, std::string> byB, byR; std::vector<std::string> ims;
    sceneryWalkFiles(info.dir, info.dir, 0, byB, byR, ims);
    std::vector<ScnMt> raw, use; auto ci = byB.find("config.txt");
    scnParseMeshTable(ci != byB.end() ? ci->second : (info.dir + "/config.txt"), byB, byR, raw);
    auto okM = [](const ScnMt& e) {
        if (e.path.empty() || !endsWithCI(e.path, ".im") || e.night) return false;
        std::string lb = lowStr(baseName(e.path));
        return e.name.find("shadow")==std::string::npos && e.name.find("night")==std::string::npos &&
               lb.find("shadow")==std::string::npos && lb.find("night")==std::string::npos;
    };
    for (const auto& e : raw) if (okM(e) && e.ac == 1) use.push_back(e);
    if (use.empty()) for (const auto& e : raw) if (okM(e) && e.ac != 0) use.push_back(e);
    std::unordered_map<std::string, TexInfo> texC; LoadedMod tmp; std::swap(g_cur, tmp);
    for (const auto& e : use) {
        Mat4 wt{}; wt.m[12] = e.px; wt.m[13] = e.py; wt.m[14] = e.pz;
        loadImFile(e.path, byB, byR, texC, wt, false, nullptr, nullptr, false, 0.0f, 1.0f, -1, 0);
    }
    if (tmp.parts.empty()) loadImFile(info.imPath, byB, byR, texC, Mat4{}, false, nullptr, nullptr, false, 0.0f, 1.0f, -1, 0);
    std::swap(g_cur, tmp); tmp.idx = idx; tmp.ready = !tmp.parts.empty();
    tzFileLog("SCENERY LOAD [%d] %s (mt=%zu) -> parts=%zu tris=%d tex=%zu", idx, info.name.c_str(), use.size(), tmp.parts.size(), tmp.tris, tmp.textures.size());
    auto res = g_sceneryCache.emplace(idx, std::move(tmp)); return &res.first->second;
}

static void buildSceneryModel(float mod[16], const MeshPart& pt, const SceneryInstDraw& ins) {
    float cs = std::cos(ins.yawRad) * ins.scale;
    float sn = std::sin(ins.yawRad) * ins.scale;
    float sc = ins.scale;
    const float* g = pt.glXf.m;
    for (int c = 0; c < 3; ++c) {
        float vx = g[c*4+0], vy = g[c*4+1], vz = g[c*4+2];
        mod[c*4+0] =  cs * vx + sn * vz;
        mod[c*4+1] =  sc * vy;
        mod[c*4+2] = -sn * vx + cs * vz;
        mod[c*4+3] = g[c*4+3];
    }
    float vx = g[12], vy = g[13], vz = g[14];
    mod[12] =  cs * vx + sn * vz + ins.x;
    mod[13] =  sc * vy + ins.y;
    mod[14] = -sn * vx + cs * vz + ins.z;
    mod[15] = 1.0f;
}

void sceneryDrawBatch(GLuint mainProg, const float* vp16, const float* ls16,
    const float* sunDir3, const float* sunCol3, const float* fogCol3,
    float fogD, const SceneryInstDraw* insts, int count) {
    if (g_sceneryDirty) {
        for (auto& kv : g_sceneryCache) freeLoadedModGl(kv.second);
        g_sceneryCache.clear();
        g_sceneryDirty = false;
    }
    if (count <= 0 || !insts) return;
    ensureShader();
    if (!g_tzProg) return;
    GLint uShM = glGetUniformLocation(mainProg, "uShadowMap");
    GLint uCamM = glGetUniformLocation(mainProg, "uCamPos");
    GLint shUnit = 0, shTex = 0; float cam[3] = {0, 2, 10};
    if (uShM >= 0) { glGetUniformiv(mainProg, uShM, &shUnit); glActiveTexture(GL_TEXTURE0 + shUnit); glGetIntegerv(GL_TEXTURE_BINDING_2D, &shTex); }
    if (uCamM >= 0) glGetUniformfv(mainProg, uCamM, cam);

    int loadedNow = 0;
    struct VisItem { LoadedMod* lm; const SceneryInstDraw* ins; };
    std::vector<VisItem> vis;
    vis.reserve((size_t)count);
    for (int i = 0; i < count; ++i) {
        const auto& ins = insts[i];
        float dx = ins.x - cam[0], dz = ins.z - cam[2];
        if (dx*dx + dz*dz > 460.0f * 460.0f) continue;
        if (g_sceneryCache.find(ins.assetIdx) == g_sceneryCache.end()) {
            if (loadedNow >= 2) continue;
            ++loadedNow;
        }
        LoadedMod* lm = sceneryEnsureAsset(ins.assetIdx);
        if (!lm || !lm->ready) continue;
        vis.push_back({lm, &ins});
    }
    if (vis.empty()) return;

    glUseProgram(g_tzProg);
    glUniformMatrix4fv(uTzVP, 1, GL_FALSE, vp16);
    glUniformMatrix4fv(uTzLS, 1, GL_FALSE, ls16);
    glUniform3fv(uTzSunDir, 1, sunDir3);
    glUniform3fv(uTzSunCol, 1, sunCol3);
    glUniform3fv(uTzFogCol, 1, fogCol3);
    glUniform3fv(uTzCamPos, 1, cam);
    glUniform1f(uTzFogD, fogD);
    glUniform1i(uTzShMode, 0);
    glUniform1i(uTzStudio, 0);
    glUniform1i(uTzTex, 0);
    glUniform1i(uTzShMap, 1);
    glUniform1i(uTzEmissive, 0);
    glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, (GLuint)shTex);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_CULL_FACE);

    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) { glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDepthMask(GL_FALSE); }
        for (const auto& vi : vis) {
            for (const auto& pt : vi.lm->parts) {
                if (pt.lightGroup != 0 || (pass == 0 && pt.alphaMode == 2) || (pass == 1 && pt.alphaMode != 2)) continue;
                float mod[16];
                buildSceneryModel(mod, pt, *vi.ins);
                glUniformMatrix4fv(uTzMod, 1, GL_FALSE, mod);
                glUniform1i(uTzHasTex, pt.hasTex ? 1 : 0);
                glUniform1i(uTzAlphaMode, pt.alphaMode);
                glUniform1f(uTzOpacity, pt.opacity);
                glUniform3fv(uTzBaseCol, 1, pt.baseCol);
                glBindTexture(GL_TEXTURE_2D, pt.hasTex ? pt.texId : 0);
                glBindVertexArray(pt.vao);
                glDrawElements(GL_TRIANGLES, pt.indexCount, GL_UNSIGNED_SHORT, nullptr);
            }
        }
        if (pass == 1) { glDepthMask(GL_TRUE); glDisable(GL_BLEND); }
    }
    glBindVertexArray(0);
    glEnable(GL_CULL_FACE);
    glActiveTexture(GL_TEXTURE0);
}

void trainzOnContextLost() {
    g_tzProg = 0; uTzEmissive = -1;
    g_fxProg = 0;
    g_fxVao = 0;
    g_fxVbo = 0;
    g_bmProg = 0;
    g_bmVao = 0;
    g_bmVbo = 0;
    g_bmCnt = 0;
    g_modCache.clear();
    g_sceneryCache.clear();
    g_sceneryDirty = false;
    g_cur = LoadedMod{};
    g_cacheDirty = false;
    g_inConsistDraw = false;
    g_deferFrames = 0;
    tzFileLog("EGL context lost -> GL handles & mod cache reset (consist=%zu)", g_consist.size());
}
