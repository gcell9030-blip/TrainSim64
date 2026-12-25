#pragma once
#include "sim.h"

struct SvTrackPos {
    int segIdx = -1, dir = 1;
    float u = 0.0f, segLen = 1.0f;
    float x = 0.0f, y = 0.0f, z = 0.0f, fx = 0.0f, fz = -1.0f;
    bool hitEnd = false, valid = false;
};
inline float svSegLen(const SurveyorState& sv, int si) {
    if (si < 0 || si >= (int)sv.segs.size()) return 0.0f;
    float x0=0, z0=0, fx=0, fz=1, cl=0, sum=0;
    if (!svEvalG(sv.nodes, sv.segs, sv.segs[si], 0.0f, x0, z0, fx, fz, cl)) return 0.0f;
    for (int k = 1; k <= 12; ++k) {
        float x1=0, z1=0;
        svEvalG(sv.nodes, sv.segs, sv.segs[si], k / 12.0f, x1, z1, fx, fz, cl);
        sum += std::hypot(x1 - x0, z1 - z0); x0 = x1; z0 = z1;
    }
    return sum;
}
inline bool svTrackEval(const SurveyorState& sv, SvTrackPos& p) {
    if (!p.valid || p.segIdx < 0 || p.segIdx >= (int)sv.segs.size()) return false;
    const auto& sg = sv.segs[p.segIdx]; float fx=0, fz=-1, cl=0;
    p.u = std::clamp(p.u, 0.0f, 1.0f);
    if (!svEvalG(sv.nodes, sv.segs, sg, p.u, p.x, p.z, fx, fz, cl)) return false;
    int ia = svNFind(sv.nodes, sg.a), ib = svNFind(sv.nodes, sg.b);
    p.y = (ia >= 0 && ib >= 0) ? (sv.nodes[ia].y + (sv.nodes[ib].y - sv.nodes[ia].y) * p.u) : 0.0f;
    p.fx = p.dir >= 0 ? fx : -fx; p.fz = p.dir >= 0 ? fz : -fz;
    return true;
}
inline bool svSegOutDir(const SurveyorState& sv, int nid, int segIdx, float& ox, float& oz) {
    if (segIdx < 0 || segIdx >= (int)sv.segs.size()) return false;
    int ni = svNFind(sv.nodes, nid); if (ni < 0) return false;
    const auto& sg = sv.segs[segIdx]; bool fromA = (sg.a == nid);
    float x1 = 0, z1 = 0, fx = 0, fz = 1, cl = 0;
    if (!svEvalG(sv.nodes, sv.segs, sg, fromA ? 0.12f : 0.88f, x1, z1, fx, fz, cl)) return false;
    float dx = x1 - sv.nodes[ni].x, dz = z1 - sv.nodes[ni].z, l = std::hypot(dx, dz);
    if (l > 0.05f) { ox = dx / l; oz = dz / l; return true; }
    float s = fromA ? 1.0f : -1.0f; ox = fx * s; oz = fz * s; return true;
}
inline bool svSwitchDisplayState(const SurveyorState& sv, int nid, int& outActBi, int& outEffIdx, int& outEffCnt, int& outTrunkBi, int& outActSeg, int& outActNb) {
    auto br = svGetBr(sv, nid); int cnt = (int)br.size();
    outActBi = 0; outEffIdx = 0; outEffCnt = cnt; outTrunkBi = -1; outActSeg = -1; outActNb = -1;
    if (cnt < 3) return false;
    int rawBi = ((svGetSw(sv, nid) % cnt) + cnt) % cnt;
    if (cnt == 3) {
        float ox[3] = {0,0,0}, oz[3] = {0,0,0};
        if (svSegOutDir(sv, nid, br[0].s, ox[0], oz[0]) &&
            svSegOutDir(sv, nid, br[1].s, ox[1], oz[1]) &&
            svSegOutDir(sv, nid, br[2].s, ox[2], oz[2])) {
            float d01 = ox[0]*ox[1] + oz[0]*oz[1];
            float d02 = ox[0]*ox[2] + oz[0]*oz[2];
            float d12 = ox[1]*ox[2] + oz[1]*oz[2];
            if (d12 >= d01 && d12 >= d02) outTrunkBi = 0;
            else if (d02 >= d01 && d02 >= d12) outTrunkBi = 1;
            else outTrunkBi = 2;
            int b1 = (outTrunkBi == 0) ? 1 : 0;
            int b2 = (outTrunkBi == 2) ? 1 : 2;
            float dt1 = ox[outTrunkBi]*ox[b1] + oz[outTrunkBi]*oz[b1];
            float dt2 = ox[outTrunkBi]*ox[b2] + oz[outTrunkBi]*oz[b2];
            int straightBi = (dt1 <= dt2) ? b1 : b2;
            int divBi = (straightBi == b1) ? b2 : b1;
            outActBi = (rawBi == outTrunkBi) ? straightBi : rawBi;
            outEffIdx = (outActBi == straightBi) ? 0 : 1;
            outEffCnt = 2;
            outActSeg = br[outActBi].s;
            outActNb = br[outActBi].nb;
            return true;
        }
    }
    outActBi = rawBi; outEffIdx = rawBi; outEffCnt = cnt;
    outActSeg = br[rawBi].s; outActNb = br[rawBi].nb;
    return true;
}
inline int svNextSegAtNode(const SurveyorState& sv, int nid, int prevSeg, float inFx, float inFz) {
    auto br = svGetBr(sv, nid); if (br.size() <= 1) return -1;
    if (br.size() == 2) return (br[0].s == prevSeg) ? br[1].s : br[0].s;
    int actBi = 0, effIdx = 0, effCnt = 0, trunkBi = -1, actS = -1, actNb = -1;
    if (svSwitchDisplayState(sv, nid, actBi, effIdx, effCnt, trunkBi, actS, actNb) && actS != prevSeg) {
        float ox = 0, oz = 0;
        if (svSegOutDir(sv, nid, actS, ox, oz) && ox*inFx + oz*inFz > -0.25f) return actS;
    }
    int bestS = -1; float bestDot = -0.25f;
    for (const auto& b : br) {
        if (b.s == prevSeg) continue;
        float ox = 0, oz = 0;
        if (!svSegOutDir(sv, nid, b.s, ox, oz)) continue;
        float d = ox*inFx + oz*inFz;
        if (d > bestDot) { bestDot = d; bestS = b.s; }
    }
    return bestS;
}
inline bool svTrackAdvance(const SurveyorState& sv, SvTrackPos& p, float ds) {
    if (!p.valid || p.segIdx < 0 || p.segIdx >= (int)sv.segs.size()) return false;
    p.hitEnd = false; float rem = std::fabs(ds); int step = (ds >= 0.0f) ? 1 : -1;
    for (int g = 0; rem > 1e-4f && g < 24; ++g) {
        const auto& sg = sv.segs[p.segIdx]; int eff = p.dir * step;
        float len = std::max(0.1f, p.segLen);
        float distL = (eff > 0 ? (1.0f - p.u) : p.u) * len;
        if (rem <= distL) { p.u += eff * (rem / len); break; }
        rem -= distL; int nid = (eff > 0 ? sg.b : sg.a);
        float ex=0, ez=0, fx=0, fz=1, cl=0;
        svEvalG(sv.nodes, sv.segs, sg, eff > 0 ? 1.0f : 0.0f, ex, ez, fx, fz, cl);
        int ns = svNextSegAtNode(sv, nid, p.segIdx, fx * eff, fz * eff);
        if (ns < 0) { p.u = (eff > 0 ? 1.0f : 0.0f); p.hitEnd = true; break; }
        int newEff = (sv.segs[ns].a == nid) ? 1 : -1;
        p.segIdx = ns; p.u = (newEff > 0 ? 0.0f : 1.0f);
        p.dir = newEff * step; p.segLen = std::max(0.1f, svSegLen(sv, ns));
    }
    return svTrackEval(sv, p);
}
inline bool svTrackInit(const SurveyorState& sv, SvTrackPos& p, float px = 0.0f, float pz = 0.0f) {
    p = SvTrackPos{}; if (sv.segs.empty()) return false;
    float bestD = 1e9f, bestU = 0.5f; int bestS = 0;
    for (size_t i = 0; i < sv.segs.size(); ++i)
        for (int k = 0; k <= 12; ++k) {
            float u = k / 12.0f, x=0, z=0, fx=0, fz=1, cl=0;
            if (!svEvalG(sv.nodes, sv.segs, sv.segs[i], u, x, z, fx, fz, cl)) continue;
            float d = std::hypot(x - px, z - pz);
            if (d < bestD) { bestD = d; bestS = (int)i; bestU = u; }
        }
    p.segIdx = bestS; p.u = bestU; p.segLen = std::max(0.1f, svSegLen(sv, bestS));
    float x=0, z=0, fx=0, fz=-1, cl=0;
    svEvalG(sv.nodes, sv.segs, sv.segs[bestS], bestU, x, z, fx, fz, cl);
    p.dir = (fz <= 0.0f) ? 1 : -1; p.valid = true; return svTrackEval(sv, p);
}
inline int svNextSwitchAhead(const SurveyorState& sv, const SvTrackPos& from, float maxDist, float& outDist) {
    SvTrackPos cur = from; float acc = 0.0f; outDist = 0.0f;
    for (int g = 0; g < 16 && acc <= maxDist && cur.valid; ++g) {
        const auto& sg = sv.segs[cur.segIdx]; float len = std::max(0.1f, cur.segLen);
        float stepL = (cur.dir > 0 ? (1.0f - cur.u) : cur.u) * len; int nid = (cur.dir > 0 ? sg.b : sg.a);
        acc += stepL; if (acc <= maxDist && svNDeg(sv.segs, nid) >= 3) { outDist = acc; return nid; }
        if (!svTrackAdvance(sv, cur, stepL + 0.05f) || cur.hitEnd) break;
    }
    return -1;
}
