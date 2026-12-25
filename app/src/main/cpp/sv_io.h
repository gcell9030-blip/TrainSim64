#pragma once
#include "sim.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>

inline int& svLoadedRoute() { static int r = -1; return r; }
inline void svMkdirP(const char* base) {
    char p[160];
    std::snprintf(p, sizeof(p), "%s/TrainSim64", base); mkdir(p, 0775);
    std::snprintf(p, sizeof(p), "%s/TrainSim64/routes", base); mkdir(p, 0775);
}
inline std::string svRoutePath(int idx, const char* base) {
    char b[192];
    std::snprintf(b, sizeof(b), "%s/TrainSim64/routes/route_%d.ts64", base, idx);
    return b;
}
inline bool svSaveRoute(SurveyorState& sv, int idx) {
    static const char* kB[2] = {"/sdcard", "/storage/emulated/0"};
    FILE* f = nullptr;
    for (const char* base : kB) {
        svMkdirP(base);
        f = std::fopen(svRoutePath(idx, base).c_str(), "w");
        if (f) break;
    }
    if (!f) { std::snprintf(sv.status, sizeof(sv.status), "Gagal simpan (errno %d)", errno); return false; }
    std::fprintf(f, "TS64V1\nS %d %d %d %d %d\n", sv.trackStyle, sv.splineStyle, sv.nextId, sv.spNextId, sv.objNextId);
    for (const auto& n : sv.nodes) std::fprintf(f, "N %d %.3f %.3f %.3f\n", n.id, n.x, n.y, n.z);
    for (const auto& s : sv.segs) std::fprintf(f, "G %d %d %d\n", s.a, s.b, s.style);
    for (const auto& n : sv.spNodes) std::fprintf(f, "P %d %.3f %.3f %.3f\n", n.id, n.x, n.y, n.z);
    for (const auto& s : sv.spSegs) std::fprintf(f, "L %d %d %d\n", s.a, s.b, s.style);
    for (const auto& w : sv.swState) std::fprintf(f, "W %d %d\n", w.id, w.idx);
    for (const auto& o : sv.objs) std::fprintf(f, "O %d %.3f %.3f %.3f %.4f %.3f %s\n", o.id, o.x, o.y, o.z, o.yaw, o.scale, o.name.c_str());
    int err = std::ferror(f), cl = std::fclose(f);
    if (err == 0 && cl == 0) {
        sv.dirty = false; svLoadedRoute() = idx;
        std::snprintf(sv.status, sizeof(sv.status), "Tersimpan: route_%d.ts64 (%zuN %zuO)", idx, sv.nodes.size(), sv.objs.size());
        return true;
    }
    std::snprintf(sv.status, sizeof(sv.status), "Gagal tulis file rute"); return false;
}
inline bool svLoadRoute(SurveyorState& sv, int idx) {
    static const char* kB[2] = {"/sdcard", "/storage/emulated/0"};
    FILE* f = nullptr;
    for (const char* base : kB) { f = std::fopen(svRoutePath(idx, base).c_str(), "r"); if (f) break; }
    if (!f) return false;
    char ln[512]; if (!std::fgets(ln, sizeof(ln), f) || std::strncmp(ln, "TS64V1", 6) != 0) { std::fclose(f); return false; }
    SurveyorState t = sv;
    t.nodes.clear(); t.segs.clear(); t.spNodes.clear(); t.spSegs.clear(); t.swState.clear(); t.objs.clear(); t.undoStack.clear();
    t.nextId = t.spNextId = t.objNextId = 1; t.selNode = t.selSeg = t.spSelNode = t.spSelSeg = t.selObj = -1; t.dragging = false;
    while (std::fgets(ln, sizeof(ln), f)) {
        char ch = ln[0]; int a=0,b=0,c=0,d=0,e=0,n=0; float x=0,y=0,z=0,yw=0,sc=1.f;
        if (ch=='S' && std::sscanf(ln+1,"%d %d %d %d %d",&a,&b,&c,&d,&e)==5) { t.trackStyle=std::clamp(a,0,2); t.splineStyle=std::clamp(b,0,3); t.nextId=std::max(1,c); t.spNextId=std::max(1,d); t.objNextId=std::max(1,e); }
        else if (ch=='N' && std::sscanf(ln+1,"%d %f %f %f",&a,&x,&y,&z)==4) { t.nodes.push_back({a,x,y,z}); t.nextId=std::max(t.nextId,a+1); }
        else if (ch=='G' && std::sscanf(ln+1,"%d %d %d",&a,&b,&c)==3) t.segs.push_back({a,b,std::clamp(c,0,2)});
        else if (ch=='P' && std::sscanf(ln+1,"%d %f %f %f",&a,&x,&y,&z)==4) { t.spNodes.push_back({a,x,y,z}); t.spNextId=std::max(t.spNextId,a+1); }
        else if (ch=='L' && std::sscanf(ln+1,"%d %d %d",&a,&b,&c)==3) t.spSegs.push_back({a,b,std::clamp(c,0,3)});
        else if (ch=='W' && std::sscanf(ln+1,"%d %d",&a,&b)==2) t.swState.push_back({a,b});
        else if (ch=='O' && std::sscanf(ln+1,"%d %f %f %f %f %f %n",&a,&x,&y,&z,&yw,&sc,&n)==6 && n>0) {
            std::string nm(ln+1+n); while (!nm.empty() && (nm.back()=='\n'||nm.back()=='\r')) nm.pop_back();
            if (!nm.empty()) { t.objs.push_back({a,nm,x,y,z,yw,sc}); t.objNextId=std::max(t.objNextId,a+1); }
        }
    }
    std::fclose(f);
    if (t.nodes.empty()) { t.initialized=false; svEnsureStarter(t); } else t.initialized=true;
    t.dirty=false; sv=std::move(t); svLoadedRoute()=idx;
    std::snprintf(sv.status, sizeof(sv.status), "Dimuat: route_%d.ts64 (%zuN %zuS %zuO)", idx, sv.nodes.size(), sv.segs.size(), sv.objs.size());
    return true;
}
inline void svEnsureRouteLoaded(SurveyorState& sv, int idx) {
    if (svLoadedRoute() == idx) return;
    if (svLoadRoute(sv, idx)) return;
    sv.nodes.clear(); sv.segs.clear(); sv.spNodes.clear(); sv.spSegs.clear(); sv.swState.clear(); sv.objs.clear(); sv.undoStack.clear();
    sv.nextId=sv.spNextId=sv.objNextId=1; sv.selNode=sv.selSeg=sv.spSelNode=sv.spSelSeg=sv.selObj=-1; sv.dragging=false;
    sv.initialized=false; svEnsureStarter(sv); sv.dirty=false; svLoadedRoute()=idx;
    std::snprintf(sv.status, sizeof(sv.status), "Rute baru (starter) - Tekan SAVE untuk simpan");
}
