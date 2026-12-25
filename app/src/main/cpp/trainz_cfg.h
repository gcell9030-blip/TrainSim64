#pragma once
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace tzcfg {

struct Node {
    std::string key;
    std::string val;
    bool isBlock = false;
    std::vector<Node> children;

    const Node* findChild(const std::string& k) const {
        for (const auto& c : children)
            if (c.key == k) return &c;
        return nullptr;
    }
    std::string getStr(const std::string& k, const std::string& def = "") const {
        const Node* n = findChild(k);
        return (n && !n->isBlock) ? n->val : def;
    }
    int getInt(const std::string& k, int def = 0) const {
        const Node* n = findChild(k);
        return (n && !n->isBlock && !n->val.empty()) ? std::atoi(n->val.c_str()) : def;
    }
    float getFloat(const std::string& k, float def = 0.f) const {
        const Node* n = findChild(k);
        return (n && !n->isBlock && !n->val.empty()) ? static_cast<float>(std::atof(n->val.c_str())) : def;
    }
};

struct MeshEntry {
    std::string name;
    std::string meshRel;
    std::string attParent;
    std::string att;
    bool autoCreate = false;
    bool light = false;
};

struct EffectEntry {
    std::string parentMesh;
    std::string name;
    std::string kind;
    std::string att;
    std::string defaultMeshKuid;
    std::string coronaKuid;
    bool directional = true;
    float objectSize = 0.15f;
    float maxDistance = 1000.f;
};

struct BogeyEntry {
    int slot = 0;
    std::string kuid;
    bool reversed = false;
    int side = 0;
};

inline std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

inline std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

inline std::string normSlash(std::string p) {
    std::replace(p.begin(), p.end(), '\\', '/');
    while (p.size() >= 2 && p[0] == '.' && p[1] == '/') p.erase(0, 2);
    return p;
}

// Normalisasi <kuid2:a:b:v> dan <kuid:a:b> -> "kuid:a:b"
inline std::string baseKuid(const std::string& raw) {
    size_t l = raw.find('<'), r = raw.find('>');
    std::string s = toLower(trim((l != std::string::npos && r != std::string::npos && r > l)
                                     ? raw.substr(l + 1, r - l - 1) : raw));
    if (s.rfind("kuid2:", 0) == 0) {
        size_t c1 = s.find(':', 6);
        size_t c2 = (c1 != std::string::npos) ? s.find(':', c1 + 1) : std::string::npos;
        if (c2 != std::string::npos) return "kuid:" + s.substr(6, c2 - 6);
    }
    return s;
}

inline Node parseText(const std::string& rawIn) {
    Node root;
    root.isBlock = true;
    size_t i = 0, n = rawIn.size();
    if (n >= 3 && static_cast<unsigned char>(rawIn[0]) == 0xEF &&
        static_cast<unsigned char>(rawIn[1]) == 0xBB &&
        static_cast<unsigned char>(rawIn[2]) == 0xBF) i = 3;

    // Pakai index path (bukan raw pointer) biar aman dari vector reallocation
    std::vector<size_t> path;
    auto cur = [&]() -> Node& {
        Node* p = &root;
        for (size_t idx : path) p = &p->children[idx];
        return *p;
    };

    std::string pendingKey;
    while (i < n) {
        while (i < n && std::isspace(static_cast<unsigned char>(rawIn[i]))) ++i;
        if (i >= n) break;
        if (rawIn[i] == '/' && i + 1 < n && rawIn[i + 1] == '/') {
            while (i < n && rawIn[i] != '\n') ++i;
            continue;
        }
        char ch = rawIn[i];
        if (ch == '}') {
            pendingKey.clear();
            if (!path.empty()) path.pop_back();
            ++i;
            continue;
        }
        if (ch == '{') {
            Node blk;
            blk.key = toLower(pendingKey);
            blk.isBlock = true;
            pendingKey.clear();
            Node& parent = cur();
            parent.children.push_back(std::move(blk));
            path.push_back(parent.children.size() - 1);
            ++i;
            continue;
        }

        // Baca key (bisa ber-quote)
        std::string key;
        if (ch == '"') {
            ++i;
            while (i < n && rawIn[i] != '"') {
                if (rawIn[i] == '\\' && i + 1 < n && rawIn[i + 1] == '"') { key.push_back('"'); i += 2; continue; }
                key.push_back(rawIn[i++]);
            }
            if (i < n) ++i;
        } else {
            while (i < n && !std::isspace(static_cast<unsigned char>(rawIn[i])) &&
                   rawIn[i] != '{' && rawIn[i] != '}')
                key.push_back(rawIn[i++]);
        }

        // Lewati spasi/tab saja (jangan lewati newline)
        while (i < n && (rawIn[i] == ' ' || rawIn[i] == '\t')) ++i;
        if (i >= n || rawIn[i] == '\n' || rawIn[i] == '\r' || rawIn[i] == '{') {
            pendingKey = key;
            continue;
        }
        if (rawIn[i] == '}') {
            Node leaf; leaf.key = toLower(key);
            cur().children.push_back(std::move(leaf));
            pendingKey.clear();
            continue;
        }

        // Baca value (aman untuk multi-line quoted string seperti license di K3)
        std::string val;
        if (rawIn[i] == '"') {
            ++i;
            while (i < n && rawIn[i] != '"') {
                if (rawIn[i] == '\\' && i + 1 < n && rawIn[i + 1] == '"') { val.push_back('"'); i += 2; continue; }
                val.push_back(rawIn[i++]);
            }
            if (i < n) ++i;
        } else {
            while (i < n && rawIn[i] != '\n' && rawIn[i] != '\r' && rawIn[i] != '{' && rawIn[i] != '}')
                val.push_back(rawIn[i++]);
            val = trim(val);
        }
        Node leaf;
        leaf.key = toLower(key);
        leaf.val = val;
        cur().children.push_back(std::move(leaf));
        pendingKey.clear();
    }
    return root;
}

inline Node parseFile(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return Node{};
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return parseText(oss.str());
}

// Kumpulkan semua mesh di mesh-table terurut parent -> child (aman dari cycle)
inline std::vector<MeshEntry> collectMeshes(const Node& root, bool autoOnly = true) {
    std::vector<MeshEntry> raw;
    const Node* mt = root.findChild("mesh-table");
    if (!mt || !mt->isBlock) return raw;

    for (const auto& c : mt->children) {
        if (!c.isBlock) continue;
        std::string mesh = normSlash(trim(c.getStr("mesh")));
        if (mesh.empty()) continue;

        MeshEntry e;
        e.name = c.key;
        e.meshRel = mesh;
        e.attParent = toLower(trim(c.getStr("att-parent")));
        e.att = toLower(trim(c.getStr("att")));
        if (c.findChild("auto-create")) e.autoCreate = c.getInt("auto-create", 0) != 0;
        else e.autoCreate = (c.key == "default" || c.key == "base-default");
        e.light = c.getInt("light", 0) != 0;
        if (!e.att.empty() && e.attParent.empty() && e.name != "default") e.attParent = "default";
        if (autoOnly && !e.autoCreate) continue;
        raw.push_back(std::move(e));
    }

    std::unordered_map<std::string, size_t> idx;
    for (size_t i = 0; i < raw.size(); ++i) idx[raw[i].name] = i;

    std::vector<int> state(raw.size(), 0);
    std::vector<MeshEntry> ordered;
    ordered.reserve(raw.size());
    auto visit = [&](auto& self, size_t i) -> void {
        if (state[i] != 0) return;
        state[i] = 1;
        const std::string& p = raw[i].attParent;
        if (!p.empty()) {
            auto it = idx.find(p);
            if (it != idx.end() && state[it->second] == 0) self(self, it->second);
        }
        state[i] = 2;
        ordered.push_back(raw[i]);
    };
    for (size_t i = 0; i < raw.size(); ++i) visit(visit, i);
    return ordered;
}

inline std::vector<EffectEntry> collectEffects(const Node& root) {
    std::vector<EffectEntry> out;
    const Node* mt = root.findChild("mesh-table");
    if (!mt || !mt->isBlock) return out;

    for (const auto& m : mt->children) {
        if (!m.isBlock) continue;
        const Node* fx = m.findChild("effects");
        if (!fx || !fx->isBlock) continue;
        for (const auto& c : fx->children) {
            if (!c.isBlock) continue;
            EffectEntry e;
            e.parentMesh = m.key;
            e.name = c.key;
            e.kind = toLower(trim(c.getStr("kind")));
            e.att = toLower(trim(c.getStr("att")));
            e.defaultMeshKuid = c.getStr("default-mesh");
            e.coronaKuid = c.getStr("corona");
            e.directional = c.getInt("directional", 1) != 0;
            e.objectSize = c.getFloat("object-size", 0.15f);
            e.maxDistance = c.getFloat("max-distance", 1000.f);
            out.push_back(std::move(e));
        }
    }
    return out;
}

inline std::vector<BogeyEntry> collectBogeys(const Node& root) {
    std::vector<BogeyEntry> out;
    const Node* bg = root.findChild("bogeys");
    if (!bg || !bg->isBlock) return out;

    for (const auto& c : bg->children) {
        if (!c.isBlock) continue;
        BogeyEntry e;
        e.slot = std::atoi(c.key.c_str());
        e.kuid = c.getStr("bogey");
        e.reversed = c.getInt("reversed", 0) != 0;
        e.side = c.getInt("side", 0);
        if (!e.kuid.empty()) out.push_back(std::move(e));
    }
    return out;
}

inline std::vector<std::string> collectAutoMeshPaths(const std::string& assetDir) {
    std::string cfg = assetDir;
    if (!cfg.empty() && cfg.back() != '/') cfg.push_back('/');
    cfg += "config.txt";
    std::vector<std::string> paths;
    for (const auto& m : collectMeshes(parseFile(cfg), true)) paths.push_back(m.meshRel);
    return paths;
}

// Helper transform posisi attachment child di dalam frame parent (row-major 3x3)
inline void chainAttachPos(const float pPos[3], const float pRot[9], const float cPos[3], float outPos[3]) {
    for (int r = 0; r < 3; ++r)
        outPos[r] = pPos[r] + pRot[r * 3 + 0] * cPos[0] + pRot[r * 3 + 1] * cPos[1] + pRot[r * 3 + 2] * cPos[2];
}

} // namespace tzcfg
