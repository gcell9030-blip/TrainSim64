#pragma once
#include <GLES3/gl3.h>
#include <string>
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
    SV_DELETE = 4,
    SV_OBJ = 5
};
struct SvNode { int id = 0; float x = 0, y = 0, z = 0; };
struct SvSeg { int a = 0, b = 0, style = 1; };
struct SvSw { int id = 0, idx = 0; };
struct SvBr { int s = -1, nb = -1; float a = 0; };
struct SvObj { int id = 0; std::string name; float x = 0, y = 0, z = 0, yaw = 0, scale = 1.0f; };
struct SvUndoSnap { std::vector<SvNode> nodes, spNodes; std::vector<SvSeg> segs, spSegs; std::vector<SvSw> swState; std::vector<SvObj> objs; int nextId=1, spNextId=1, selNode=-1, selSeg=-1, spSelNode=-1, spSelSeg=-1, objNextId=1, selObj=-1; };
struct SurveyorState {
    int tool=SV_SELECT, trackStyle=1, splineStyle=0, drawerTab=0, modPage=0;
    bool drawerOpen=false, hasCursor=false, camOrbit=false, showGrid=true, snapGrid=true, dirty=false, initialized=false, dragging=false, dragIsSpline=false;
    int dragStartNode=-1, dragEndNode=-1, nextId=1, selNode=-1, selSeg=-1, spNextId=1, spSelNode=-1, spSelSeg=-1, objIdx=0, objPage=0, objNextId=1, selObj=-1;
    float dragX0=0, dragZ0=0, dragX1=0, dragZ1=0, camX=0, camZ=0, yaw=0.65f, pitch=0.72f, dist=68.f, cursorX=0, cursorZ=0, objYaw=0;
    std::vector<SvNode> nodes, spNodes; std::vector<SvSeg> segs, spSegs; std::vector<SvSw> swState; std::vector<SvObj> objs; std::vector<SvUndoSnap> undoStack;
    char status[96] = "Mode Surveyor siap - Tekan & geser di REL / SPLINE";
};
inline void svEnsureStarter(SurveyorState& sv) {
    if (sv.initialized) return; sv.initialized = true;
    sv.nodes={{1,0,0,-60},{2,0,0,0},{3,0,0,60}}; sv.segs={{1,2,1},{2,3,1}}; sv.nextId=4; sv.selNode=sv.selSeg=-1; sv.dirty=false;
}
inline int svNFind(const std::vector<SvNode>& ns, int id) { for (size_t i=0;i<ns.size();++i) if(ns[i].id==id) return (int)i; return -1; }
inline int svNDeg(const std::vector<SvSeg>& ss, int id) { int d=0; for (const auto& s:ss) if(s.a==id||s.b==id) ++d; return d; }
inline bool svNSegEx(const std::vector<SvSeg>& ss, int a, int b) { for (const auto& s:ss) if((s.a==a&&s.b==b)||(s.a==b&&s.b==a)) return true; return false; }
inline bool svNTan(const std::vector<SvNode>& ns, const std::vector<SvSeg>& ss, int id, float& tx, float& tz) {
    int nIds[2]={-1,-1}, cnt=0;
    for (const auto& s:ss) { if(s.a==id){if(cnt<2)nIds[cnt]=s.b;++cnt;} else if(s.b==id){if(cnt<2)nIds[cnt]=s.a;++cnt;} }
    if (cnt!=2) return false; int ic=svNFind(ns,id), i0=svNFind(ns,nIds[0]), i1=svNFind(ns,nIds[1]); if(ic<0||i0<0||i1<0) return false;
    float d0x=ns[ic].x-ns[i0].x, d0z=ns[ic].z-ns[i0].z, d1x=ns[i1].x-ns[ic].x, d1z=ns[i1].z-ns[ic].z;
    float l0=std::hypot(d0x,d0z), l1=std::hypot(d1x,d1z); if(l0<0.05f||l1<0.05f) return false;
    d0x/=l0; d0z/=l0; d1x/=l1; d1z/=l1; if(d0x*d1x+d0z*d1z<=0.25f) return false;
    float bx=d0x+d1x, bz=d0z+d1z, bl=std::hypot(bx,bz); if(bl<1e-4f) return false; tx=bx/bl; tz=bz/bl; return true;
}
inline bool svOpenTan(const std::vector<SvNode>& ns, const std::vector<SvSeg>& ss, int id, float& tx, float& tz) {
    if (id<0) return false; int nb=-1, cnt=0;
    for (const auto& s:ss) { if(s.a==id){nb=s.b;++cnt;} else if(s.b==id){nb=s.a;++cnt;} }
    if (cnt!=1) return false; int ic=svNFind(ns,id), in=svNFind(ns,nb); if(ic<0||in<0) return false;
    float dx=ns[ic].x-ns[in].x, dz=ns[ic].z-ns[in].z, l=std::hypot(dx,dz); if(l<0.05f) return false; tx=dx/l; tz=dz/l; return true;
}
inline bool svHermite(float ax,float az,float bx,float bz,float t0x,float t0z,float t1x,float t1z,float t,float cl,float& x,float& z,float& fx,float& fz) {
    float t2=t*t, t3=t2*t;
    x=(2*t3-3*t2+1)*ax+(t3-2*t2+t)*(t0x*cl)+(-2*t3+3*t2)*bx+(t3-t2)*(t1x*cl);
    z=(2*t3-3*t2+1)*az+(t3-2*t2+t)*(t0z*cl)+(-2*t3+3*t2)*bz+(t3-t2)*(t1z*cl);
    float vx=(6*t2-6*t)*ax+(3*t2-4*t+1)*(t0x*cl)+(-6*t2+6*t)*bx+(3*t2-2*t)*(t1x*cl);
    float vz=(6*t2-6*t)*az+(3*t2-4*t+1)*(t0z*cl)+(-6*t2+6*t)*bz+(3*t2-2*t)*(t1z*cl);
    float vl=std::hypot(vx,vz); if(vl>1e-4f){fx=vx/vl;fz=vz/vl;} else {fx=(bx-ax)/cl;fz=(bz-az)/cl;} return true;
}
inline bool svEvalG(const std::vector<SvNode>& ns,const std::vector<SvSeg>& ss,const SvSeg& sg,float t,float& x,float& z,float& fx,float& fz,float& cl) {
    int ia=svNFind(ns,sg.a), ib=svNFind(ns,sg.b); if(ia<0||ib<0) return false;
    const auto& a=ns[ia]; const auto& b=ns[ib]; float dx=b.x-a.x, dz=b.z-a.z; cl=std::hypot(dx,dz); if(cl<0.05f) return false;
    float ux=dx/cl, uz=dz/cl, t0x=ux, t0z=uz, t1x=ux, t1z=uz, rx=0, rz=0;
    if(svNTan(ns,ss,sg.a,rx,rz)){if(rx*ux+rz*uz<0){rx=-rx;rz=-rz;} t0x=rx;t0z=rz;}
    if(svNTan(ns,ss,sg.b,rx,rz)){if(rx*ux+rz*uz<0){rx=-rx;rz=-rz;} t1x=rx;t1z=rz;}
    return svHermite(a.x,a.z,b.x,b.z,t0x,t0z,t1x,t1z,t,cl,x,z,fx,fz);
}
inline bool svEvalPreview(const std::vector<SvNode>& ns,const std::vector<SvSeg>& ss,int aId,float ax,float az,int bId,float bx,float bz,float t,float& x,float& z,float& fx,float& fz,float& cl) {
    float dx=bx-ax, dz=bz-az; cl=std::hypot(dx,dz); if(cl<0.05f) return false;
    float ux=dx/cl, uz=dz/cl, t0x=ux, t0z=uz, t1x=ux, t1z=uz, rx=0, rz=0;
    if(svOpenTan(ns,ss,aId,rx,rz)&&rx*ux+rz*uz>0.25f){t0x=rx;t0z=rz;}
    if(svOpenTan(ns,ss,bId,rx,rz)&&(-rx)*ux+(-rz)*uz>0.25f){t1x=-rx;t1z=-rz;}
    return svHermite(ax,az,bx,bz,t0x,t0z,t1x,t1z,t,cl,x,z,fx,fz);
}
inline int svNNear(const std::vector<SvNode>& ns,float px,float pz,float r) { int b=-1; for(const auto& n:ns){float d=std::hypot(n.x-px,n.z-pz); if(d<=r){r=d;b=n.id;}} return b; }
inline int svSNear(const std::vector<SvNode>& ns,const std::vector<SvSeg>& ss,float px,float pz,float r) {
    int b=-1; for(size_t i=0;i<ss.size();++i){ float x0=0,z0=0,fx=0,fz=1,cl=0; if(!svEvalG(ns,ss,ss[i],0,x0,z0,fx,fz,cl)) continue;
    for(int k=1;k<=10;++k){ float x1=0,z1=0; svEvalG(ns,ss,ss[i],k/10.f,x1,z1,fx,fz,cl);
    float sx=x1-x0,sz=z1-z0,sl2=sx*sx+sz*sz,u=sl2>1e-5f?std::clamp(((px-x0)*sx+(pz-z0)*sz)/sl2,0.f,1.f):0.f;
    float d=std::hypot(px-(x0+sx*u),pz-(z0+sz*u)); if(d<=r){r=d;b=(int)i;} x0=x1;z0=z1; } } return b;
}
inline void svDelN(std::vector<SvNode>& ns,std::vector<SvSeg>& ss,int id) {
    ss.erase(std::remove_if(ss.begin(),ss.end(),[id](const SvSeg& s){return s.a==id||s.b==id;}),ss.end());
    ns.erase(std::remove_if(ns.begin(),ns.end(),[id](const SvNode& n){return n.id==id;}),ns.end());
}
inline int svFindNodeIdx(const SurveyorState& sv,int id){return svNFind(sv.nodes,id);}
inline int svNodeDegree(const SurveyorState& sv,int id){return svNDeg(sv.segs,id);}
inline int svCountJunctions(const SurveyorState& sv){int j=0;for(const auto& n:sv.nodes)if(svNDeg(sv.segs,n.id)>=3)++j;return j;}
inline bool svSegExists(const SurveyorState& sv,int a,int b){return svNSegEx(sv.segs,a,b);}
inline bool svEvalSeg(const SurveyorState& sv,const SvSeg& sg,float t,float& x,float& z,float& fx,float& fz,float& cl){return svEvalG(sv.nodes,sv.segs,sg,t,x,z,fx,fz,cl);}
inline int svNearestNode(const SurveyorState& sv,float px,float pz,float r){return svNNear(sv.nodes,px,pz,r);}
inline int svNearestSeg(const SurveyorState& sv,float px,float pz,float r){return svSNear(sv.nodes,sv.segs,px,pz,r);}
inline void svPushUndo(SurveyorState& sv){if(sv.undoStack.size()>=25)sv.undoStack.erase(sv.undoStack.begin());sv.undoStack.push_back({sv.nodes,sv.spNodes,sv.segs,sv.spSegs,sv.swState,sv.objs,sv.nextId,sv.spNextId,sv.selNode,sv.selSeg,sv.spSelNode,sv.spSelSeg,sv.objNextId,sv.selObj});}
inline bool svPopUndo(SurveyorState& sv){if(sv.undoStack.empty())return false;auto sn=std::move(sv.undoStack.back());sv.undoStack.pop_back();sv.nodes=std::move(sn.nodes);sv.spNodes=std::move(sn.spNodes);sv.segs=std::move(sn.segs);sv.spSegs=std::move(sn.spSegs);sv.swState=std::move(sn.swState);sv.objs=std::move(sn.objs);sv.nextId=sn.nextId;sv.spNextId=sn.spNextId;sv.selNode=sn.selNode;sv.selSeg=sn.selSeg;sv.spSelNode=sn.spSelNode;sv.spSelSeg=sn.spSelSeg;sv.objNextId=sn.objNextId;sv.selObj=sn.selObj;sv.dragging=false;sv.dirty=true;return true;}
inline int svOFind(const std::vector<SvObj>& os,int id){for(size_t i=0;i<os.size();++i)if(os[i].id==id)return (int)i;return -1;}
inline int svONear(const std::vector<SvObj>& os,float px,float pz,float r){int best=-1;float bd=r*r;for(const auto& o:os){float d=(o.x-px)*(o.x-px)+(o.z-pz)*(o.z-pz);if(d<=bd){bd=d;best=o.id;}}return best;}
inline void svDeleteObj(SurveyorState& sv,int id){int i=svOFind(sv.objs,id);if(i>=0){sv.objs.erase(sv.objs.begin()+i);if(sv.selObj==id)sv.selObj=-1;sv.dirty=true;}}
inline void svDeleteNode(SurveyorState& sv,int id){svDelN(sv.nodes,sv.segs,id);if(sv.selNode==id)sv.selNode=-1;sv.selSeg=-1;sv.dirty=true;}
inline void svDeleteSegIdx(SurveyorState& sv,int i){if(i>=0&&i<(int)sv.segs.size()){sv.segs.erase(sv.segs.begin()+i);sv.selSeg=-1;sv.dirty=true;}}
inline int svGetSw(const SurveyorState& sv,int id){for(const auto& w:sv.swState)if(w.id==id)return w.idx;return 0;}
inline void svSetSw(SurveyorState& sv,int id,int idx){for(auto& w:sv.swState)if(w.id==id){w.idx=idx;return;}sv.swState.push_back({id,idx});}
inline std::vector<SvBr> svGetBr(const SurveyorState& sv,int id){
    std::vector<SvBr> br; int ic=svNFind(sv.nodes,id); if(ic<0) return br; const auto& c=sv.nodes[ic];
    for(size_t i=0;i<sv.segs.size();++i){int nb=-1;if(sv.segs[i].a==id)nb=sv.segs[i].b;else if(sv.segs[i].b==id)nb=sv.segs[i].a;if(nb<0)continue;
        int in=svNFind(sv.nodes,nb);if(in>=0)br.push_back({(int)i,nb,std::atan2(sv.nodes[in].z-c.z,sv.nodes[in].x-c.x)});}
    std::sort(br.begin(),br.end(),[](const SvBr& x,const SvBr& y){return x.a<y.a;}); return br;
}
inline bool svActiveSwitch(const SurveyorState& sv,int id,int& segIdx,int& nbId){
    auto br=svGetBr(sv,id); int n=(int)br.size(); if(n<3) return false;
    int k=((svGetSw(sv,id)%n)+n)%n; segIdx=br[k].s; nbId=br[k].nb; return true;
}
inline int svToggleSwitch(SurveyorState& sv,int id){
    auto br=svGetBr(sv,id); int n=(int)br.size(); if(n<3) return -1;
    int k=(svGetSw(sv,id)+1)%n; svSetSw(sv,id,k); sv.dirty=true; return br[k].nb;
}
inline bool svAutoJunctionize(SurveyorState& sv, int nodeId, float tol = 2.0f) {
    int ni = svNFind(sv.nodes, nodeId);
    if (ni < 0 || svNDeg(sv.segs, nodeId) <= 0) return false;
    float px = sv.nodes[ni].x, pz = sv.nodes[ni].z;
    int bestSeg = -1; float bestD = tol, bestX = px, bestZ = pz;
    for (size_t i = 0; i < sv.segs.size(); ++i) {
        const SvSeg& sg = sv.segs[i];
        if (sg.a == nodeId || sg.b == nodeId) continue;
        int ia = svNFind(sv.nodes, sg.a), ib = svNFind(sv.nodes, sg.b);
        if (ia < 0 || ib < 0) continue;
        float ax = sv.nodes[ia].x, az = sv.nodes[ia].z;
        float bx = sv.nodes[ib].x, bz = sv.nodes[ib].z;
        if (std::hypot(px-ax, pz-az) < 2.0f || std::hypot(px-bx, pz-bz) < 2.0f) continue;
        float x0=0, z0=0, fx=0, fz=1, cl=0;
        if (!svEvalG(sv.nodes, sv.segs, sg, 0.0f, x0, z0, fx, fz, cl)) continue;
        for (int k = 1; k <= 16; ++k) {
            float x1=0, z1=0;
            svEvalG(sv.nodes, sv.segs, sg, k / 16.0f, x1, z1, fx, fz, cl);
            float sx = x1-x0, sz = z1-z0, sl2 = sx*sx + sz*sz;
            float u = sl2 > 1e-5f ? std::clamp(((px-x0)*sx+(pz-z0)*sz)/sl2, 0.f, 1.f) : 0.f;
            float cx = x0 + sx*u, cz = z0 + sz*u, d = std::hypot(px-cx, pz-cz);
            if (d <= bestD && std::hypot(cx-ax, cz-az) >= 1.6f && std::hypot(cx-bx, cz-bz) >= 1.6f) {
                bestD = d; bestSeg = (int)i; bestX = cx; bestZ = cz;
            }
            x0 = x1; z0 = z1;
        }
    }
    if (bestSeg < 0) return false;
    SvSeg old = sv.segs[bestSeg];
    ni = svNFind(sv.nodes, nodeId);
    if (ni >= 0) { sv.nodes[ni].x = bestX; sv.nodes[ni].z = bestZ; }
    sv.segs.erase(sv.segs.begin() + bestSeg);
    if (old.a != nodeId && !svNSegEx(sv.segs, old.a, nodeId)) sv.segs.push_back({old.a, nodeId, old.style});
    if (old.b != nodeId && !svNSegEx(sv.segs, nodeId, old.b)) sv.segs.push_back({nodeId, old.b, old.style});
    sv.selSeg = -1; sv.dirty = true;
    return true;
}
inline int svCycleNearestSwitch(SurveyorState& sv, int& nbOut) {
    nbOut = -1; int target = -1;
    if (sv.selNode >= 0 && svNDeg(sv.segs, sv.selNode) >= 3) {
        target = sv.selNode;
    } else {
        float rx = sv.hasCursor ? sv.cursorX : sv.camX;
        float rz = sv.hasCursor ? sv.cursorZ : sv.camZ;
        float best = 1e9f;
        for (const auto& n : sv.nodes) if (svNDeg(sv.segs, n.id) >= 3) {
            float d = std::hypot(n.x - rx, n.z - rz);
            if (d < best) { best = d; target = n.id; }
        }
    }
    if (target < 0) return -1;
    svPushUndo(sv); sv.selNode = target; sv.selSeg = -1;
    int ni = svNFind(sv.nodes, target);
    if (ni >= 0) { sv.cursorX = sv.nodes[ni].x; sv.cursorZ = sv.nodes[ni].z; sv.hasCursor = true; }
    nbOut = svToggleSwitch(sv, target);
    return target;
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
int timePreset = 0;  // 0=AUTO, 1=PAGI, 2=SIANG, 3=SORE, 4=MALAM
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
int drvAheadSwitch(float* outDist);
int drvToggleAheadSwitch(int* outNb);
struct SwMarker { int id=-1, idx=0, cnt=0, nbId=-1; float u=0, v=0, dist=0; };
int drvGetSwMarkers(const SwMarker** out);
int drvToggleSwitchById(int id, int* outIdx, int* outCnt, int* outNb);
int svFlipSwitchSmart(int nid, int* outEff, int* outCnt, int* outNb);
int svFlipNearestSwitchSmart(int* outEff, int* outCnt, int* outNb);
void drvGetToast(char* out, int cap, float* outAlpha);
void drvFreeCamMove(float fwd, float right, float up);
void drvFreeCamLook(float dYaw, float dPitch);
void drvFreeCamReset();
