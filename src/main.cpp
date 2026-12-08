#include <Geode/Geode.hpp>
#include <Geode/modify/EditorUI.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

using namespace geode::prelude;

namespace m3d {

constexpr float PI = 3.14159265f;
constexpr float BASE = 30.f;     // raggio base delle forme (1 blocco = 30)
constexpr float CAMERA = 600.f;  // distanza della camera (prospettiva)

enum Type { Cube, Sphere, Cone, Cylinder, Torus, Pyramid, Stroke };

struct V3 { float x = 0, y = 0, z = 0; };
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
V3 cross(V3 a, V3 b) { return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x}; }
V3 norm(V3 a) {
    float l = std::sqrt(a.x*a.x + a.y*a.y + a.z*a.z);
    return l > 0.0001f ? a * (1.f / l) : V3{0, 0, 1};
}

struct Shape {
    int type = Cube;
    int color = 0;
    float thick = 5.f;
    V3 pos, rot;
    V3 scale{1, 1, 1};
    std::vector<V3> pts;  // solo per il pennello (relativi a pos)
};

struct Face {
    std::vector<V3> v;
    int color = 0;
    bool selected = false;
    float depth = 0;
};

// anello orizzontale di raggio r all'altezza y
std::vector<V3> ring(float r, float y, int n) {
    std::vector<V3> out;
    for (int i = 0; i < n; i++) {
        float a = 2 * PI * i / n;
        out.push_back({r * std::cos(a), y, r * std::sin(a)});
    }
    return out;
}

void bridge(std::vector<std::vector<V3>>& f, std::vector<V3> const& a, std::vector<V3> const& b) {
    size_t n = a.size();
    for (size_t i = 0; i < n; i++) {
        size_t j = (i + 1) % n;
        f.push_back({a[i], a[j], b[j], b[i]});
    }
}

void cap(std::vector<std::vector<V3>>& f, std::vector<V3> const& a, V3 center) {
    for (size_t i = 0; i < a.size(); i++) f.push_back({a[i], a[(i + 1) % a.size()], center});
}

std::vector<std::vector<V3>> mesh(Shape const& s) {
    std::vector<std::vector<V3>> f;
    if (s.type == Cube) {
        auto lo = ring(1.414f, -1, 4), hi = ring(1.414f, 1, 4);
        // ruota di 45 gradi per avere un cubo dritto
        for (auto* r : {&lo, &hi}) for (auto& p : *r) {
            float x = p.x, z = p.z;
            p.x = (x - z) * 0.7071f;
            p.z = (x + z) * 0.7071f;
        }
        bridge(f, lo, hi);
        f.push_back(lo);
        f.push_back(hi);
    } else if (s.type == Sphere) {
        const int rows = 8;
        for (int i = 0; i < rows; i++) {
            float a = -PI / 2 + PI * i / rows, b = -PI / 2 + PI * (i + 1) / rows;
            bridge(f, ring(std::cos(a), std::sin(a), 14), ring(std::cos(b), std::sin(b), 14));
        }
    } else if (s.type == Cone) {
        auto base = ring(1, -1, 18);
        cap(f, base, {0, 1, 0});
        cap(f, base, {0, -1, 0});
    } else if (s.type == Cylinder) {
        auto lo = ring(1, -1, 18), hi = ring(1, 1, 18);
        bridge(f, lo, hi);
        cap(f, lo, {0, -1, 0});
        cap(f, hi, {0, 1, 0});
    } else if (s.type == Pyramid) {
        auto base = ring(1.3f, -1, 4);
        cap(f, base, {0, 1, 0});
        f.push_back(base);
    } else if (s.type == Torus) {
        const int major = 18, minor = 8;
        auto section = [&](int i) {
            float a = 2 * PI * i / major;
            std::vector<V3> r;
            for (int j = 0; j < minor; j++) {
                float b = 2 * PI * j / minor;
                float d = 1.f + 0.35f * std::cos(b);
                r.push_back({d * std::cos(a), d * std::sin(a), 0.35f * std::sin(b)});
            }
            return r;
        };
        for (int i = 0; i < major; i++) bridge(f, section(i), section(i + 1));
    }
    for (auto& face : f) for (auto& p : face) p = p * BASE;

    if (s.type == Stroke) {  // tubo 3D lungo i punti disegnati
        for (size_t i = 0; i + 1 < s.pts.size(); i++) {
            V3 t = norm(s.pts[i + 1] - s.pts[i]);
            V3 u = cross(t, {0, 0, 1});
            if (std::abs(t.z) > 0.99f) u = {1, 0, 0};
            u = norm(u);
            V3 w = cross(t, u);
            std::vector<V3> a, b;
            for (int j = 0; j < 6; j++) {
                float an = 2 * PI * j / 6;
                V3 off = u * (std::cos(an) * s.thick) + w * (std::sin(an) * s.thick);
                a.push_back(s.pts[i] + off);
                b.push_back(s.pts[i + 1] + off);
            }
            bridge(f, a, b);
        }
    }
    return f;
}

// scala -> rotazione X, Y, Z -> posizione
V3 transform(Shape const& s, V3 p) {
    p = {p.x * s.scale.x, p.y * s.scale.y, p.z * s.scale.z};
    float c = std::cos(s.rot.x), n = std::sin(s.rot.x);
    p = {p.x, p.y * c - p.z * n, p.y * n + p.z * c};
    c = std::cos(s.rot.y); n = std::sin(s.rot.y);
    p = {p.x * c + p.z * n, p.y, -p.x * n + p.z * c};
    c = std::cos(s.rot.z); n = std::sin(s.rot.z);
    p = {p.x * c - p.y * n, p.x * n + p.y * c, p.z};
    return p + s.pos;
}

CCPoint project(Shape const& s, V3 world) {
    float k = CAMERA / std::max(100.f, CAMERA - world.z);
    return ccp(s.pos.x + (world.x - s.pos.x) * k, s.pos.y + (world.y - s.pos.y) * k);
}

void render(CCDrawNode* node, std::vector<Shape> const& shapes, int selected) {
    static const float palette[6][3] = {
        {.65f, .65f, .68f}, {.95f, .25f, .25f}, {.25f, .85f, .35f},
        {.25f, .5f, 1.f}, {1.f, .8f, .15f}, {.75f, .35f, .95f}
    };
    node->clear();

    struct Poly { std::vector<CCPoint> p; ccColor4F fill; float depth; bool sel; };
    std::vector<Poly> polys;
    V3 light = norm({-.4f, .7f, .6f});

    for (int i = 0; i < static_cast<int>(shapes.size()); i++) {
        auto const& s = shapes[i];
        for (auto const& face : mesh(s)) {
            std::vector<V3> w;
            for (auto p : face) w.push_back(transform(s, p));
            // normale con il metodo di Newell (regge anche vertici coincidenti)
            V3 n;
            float depth = 0;
            for (size_t k = 0; k < w.size(); k++) {
                V3 a = w[k], b = w[(k + 1) % w.size()];
                n.x += (a.y - b.y) * (a.z + b.z);
                n.y += (a.z - b.z) * (a.x + b.x);
                n.z += (a.x - b.x) * (a.y + b.y);
                depth += a.z;
            }
            n = norm(n);
            if (n.z < 0) n = n * -1.f;
            float shade = .35f + .65f * std::max(0.f, n.x*light.x + n.y*light.y + n.z*light.z);

            Poly poly;
            float area = 0;
            for (auto const& v : w) poly.p.push_back(project(s, v));
            for (size_t k = 0; k < poly.p.size(); k++) {
                auto a = poly.p[k], b = poly.p[(k + 1) % poly.p.size()];
                area += a.x * b.y - b.x * a.y;
            }
            if (std::abs(area) < 1.f) continue;
            // ordine sempre antiorario
            if (area < 0) std::reverse(poly.p.begin(), poly.p.end());
            auto c = palette[s.color % 6];
            poly.fill = {c[0] * shade, c[1] * shade, c[2] * shade, 1.f};
            poly.depth = depth / w.size();
            poly.sel = i == selected;
            polys.push_back(std::move(poly));
        }
    }
    // algoritmo del pittore: prima le facce lontane
    std::stable_sort(polys.begin(), polys.end(), [](Poly const& a, Poly const& b) {
        return a.depth < b.depth;
    });
    for (auto& p : polys) {
        ccColor4F border = p.sel ? ccColor4F{1.f, .55f, 0.f, 1.f} : p.fill;
        node->drawPolygon(p.p.data(), static_cast<unsigned int>(p.p.size()), p.fill, p.sel ? .5f : .15f, border);
    }
}

std::string saveKey(GJGameLevel* level) {
    return "level-" + std::string(level->m_levelName);
}

std::string serialize(std::vector<Shape> const& shapes) {
    std::ostringstream o;
    o << shapes.size() << ' ';
    for (auto const& s : shapes) {
        o << s.type << ' ' << s.color << ' ' << s.thick << ' ';
        for (V3 v : {s.pos, s.rot, s.scale}) o << v.x << ' ' << v.y << ' ' << v.z << ' ';
        o << s.pts.size() << ' ';
        for (auto v : s.pts) o << v.x << ' ' << v.y << ' ' << v.z << ' ';
    }
    return o.str();
}

std::vector<Shape> load(GJGameLevel* level) {
    std::istringstream in(Mod::get()->getSavedValue<std::string>(saveKey(level), ""));
    std::vector<Shape> out;
    size_t count = 0;
    in >> count;
    for (size_t i = 0; i < count && in; i++) {
        Shape s;
        in >> s.type >> s.color >> s.thick;
        for (V3* v : {&s.pos, &s.rot, &s.scale}) in >> v->x >> v->y >> v->z;
        size_t n = 0;
        in >> n;
        for (size_t j = 0; j < n && in; j++) {
            V3 p;
            in >> p.x >> p.y >> p.z;
            s.pts.push_back(p);
        }
        if (in) out.push_back(std::move(s));
    }
    return out;
}

CCDrawNode* makeCanvas(CCNode* objectLayer) {
    auto node = CCDrawNode::create();
    node->setBlendFunc({GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA});
    node->setID("canvas"_spr);
    objectLayer->addChild(node, 10000);
    return node;
}

}  // namespace m3d

// ---------------------------------------------------------------- editor

enum Action {
    // 0..5 = aggiungi forma (stesso ordine di m3d::Type)
    ToolBrush = 10, ToolSelect, ToolMove, ToolRotate, ToolScale, ToolView,
    AxisAll = 20, AxisX, AxisY, AxisZ,
    ActDuplicate = 30, ActDelete, ActColor, ActThick, ActUndo, ActReset
};

class $modify(My3DEditorUI, EditorUI) {
    struct Fields {
        std::vector<m3d::Shape> shapes;
        std::vector<std::vector<m3d::Shape>> history;
        CCDrawNode* canvas = nullptr;
        CCMenu* panel = nullptr;
        bool active = false;
        bool dragging = false;
        bool passing = false;
        int selected = -1;
        int tool = ToolSelect;
        int axis = AxisAll;
        int color = 0;
        float thick = 5.f;
        CCPoint start;
        m3d::Shape original;
    };

    bool init(LevelEditorLayer* editorLayer) {
        if (!EditorUI::init(editorLayer)) return false;

        auto f = m_fields.self();
        f->shapes = m3d::load(editorLayer->m_level);
        f->canvas = m3d::makeCanvas(editorLayer->m_objectLayer);
        m3d::render(f->canvas, f->shapes, -1);

        auto win = CCDirector::get()->getWinSize();

        auto sprite = ButtonSprite::create("3D");
        sprite->setScale(.6f);
        auto toggle = CCMenuItemSpriteExtra::create(sprite, this, menu_selector(My3DEditorUI::on3D));
        toggle->setID("toggle"_spr);
        if (auto menu = this->getChildByID("undo-menu")) {
            menu->addChild(toggle);
            menu->updateLayout();
        } else {
            auto fallback = CCMenu::create();
            fallback->setPosition({win.width / 2, win.height - 45});
            fallback->addChild(toggle);
            this->addChild(fallback, 100);
        }

        f->panel = CCMenu::create();
        f->panel->setPosition({0, 0});
        f->panel->setVisible(false);
        this->addChild(f->panel, 100);

        const std::vector<std::vector<std::pair<char const*, int>>> rows = {
            {{"Cubo", 0}, {"Sfera", 1}, {"Cono", 2}, {"Cilindro", 3}, {"Toro", 4}, {"Piramide", 5}},
            {{"Pennello", ToolBrush}, {"Scegli", ToolSelect}, {"Muovi", ToolMove},
             {"Ruota", ToolRotate}, {"Scala", ToolScale}, {"Vista", ToolView}},
            {{"XYZ", AxisAll}, {"X", AxisX}, {"Y", AxisY}, {"Z", AxisZ}, {"Colore", ActColor}, {"Spess.", ActThick}},
            {{"Duplica", ActDuplicate}, {"Elimina", ActDelete}, {"Annulla", ActUndo}, {"Reset", ActReset}},
        };
        for (size_t r = 0; r < rows.size(); r++) {
            for (size_t c = 0; c < rows[r].size(); c++) {
                auto spr = ButtonSprite::create(rows[r][c].first);
                spr->setScale(.4f);
                auto item = CCMenuItemSpriteExtra::create(spr, this, menu_selector(My3DEditorUI::onAction));
                item->setTag(rows[r][c].second);
                item->setPosition({win.width / 2 - 140 + c * 56.f, win.height - 70 - r * 19.f});
                f->panel->addChild(item);
            }
        }
        this->highlight();
        return true;
    }

    // in grigio i pulsanti non attivi
    void highlight() {
        auto f = m_fields.self();
        for (auto child : CCArrayExt<CCNode*>(f->panel->getChildren())) {
            int tag = child->getTag();
            bool toolOrAxis = tag >= ToolBrush && tag <= AxisZ;
            bool on = !toolOrAxis || tag == f->tool || tag == f->axis;
            static_cast<CCMenuItemSpriteExtra*>(child)->setColor(on ? ccc3(255, 255, 255) : ccc3(120, 120, 120));
        }
    }

    void on3D(CCObject*) {
        auto f = m_fields.self();
        f->active = !f->active;
        f->dragging = false;
        f->panel->setVisible(f->active);
        if (!f->active) f->selected = -1;
        this->refresh();
    }

    void refresh() {
        auto f = m_fields.self();
        m3d::render(f->canvas, f->shapes, f->selected);
    }

    void save() {
        auto f = m_fields.self();
        Mod::get()->setSavedValue<std::string>(m3d::saveKey(m_editorLayer->m_level), m3d::serialize(f->shapes));
    }

    void remember() {
        auto f = m_fields.self();
        f->history.push_back(f->shapes);
        if (f->history.size() > 30) f->history.erase(f->history.begin());
    }

    bool hasSelection() {
        auto f = m_fields.self();
        return f->selected >= 0 && f->selected < static_cast<int>(f->shapes.size());
    }

    void onAction(CCObject* sender) {
        auto f = m_fields.self();
        if (!f->active || f->dragging) return;
        int tag = static_cast<CCNode*>(sender)->getTag();

        if (tag < m3d::Stroke) {  // nuova forma al centro dello schermo
            this->remember();
            auto win = CCDirector::get()->getWinSize();
            auto p = m_editorLayer->m_objectLayer->convertToNodeSpace({win.width / 2, win.height / 2});
            m3d::Shape s;
            s.type = tag;
            s.color = f->color;
            s.pos = {p.x, p.y, 0};
            s.rot = {.45f, .6f, 0};  // inclinata, cosi si vede che e 3D
            f->shapes.push_back(s);
            f->selected = static_cast<int>(f->shapes.size()) - 1;
            f->tool = ToolMove;
        } else if (tag >= ToolBrush && tag <= ToolView) {
            f->tool = tag;
        } else if (tag >= AxisAll && tag <= AxisZ) {
            f->axis = tag;
        } else if (tag == ActColor) {
            f->color = (f->color + 1) % 6;
            if (this->hasSelection()) {
                this->remember();
                f->shapes[f->selected].color = f->color;
            }
        } else if (tag == ActThick) {
            f->thick = f->thick >= 11.f ? 2.f : f->thick + 3.f;
            if (this->hasSelection() && f->shapes[f->selected].type == m3d::Stroke) {
                this->remember();
                f->shapes[f->selected].thick = f->thick;
            }
        } else if (tag == ActUndo) {
            if (!f->history.empty()) {
                f->shapes = f->history.back();
                f->history.pop_back();
                f->selected = -1;
            }
        } else if (this->hasSelection()) {
            this->remember();
            if (tag == ActDuplicate) {
                auto copy = f->shapes[f->selected];
                copy.pos.x += 30;
                copy.pos.y += 30;
                f->shapes.push_back(copy);
                f->selected = static_cast<int>(f->shapes.size()) - 1;
            } else if (tag == ActDelete) {
                f->shapes.erase(f->shapes.begin() + f->selected);
                f->selected = -1;
            } else if (tag == ActReset) {
                f->shapes[f->selected].rot = {};
                f->shapes[f->selected].scale = {1, 1, 1};
            }
        }
        this->highlight();
        this->refresh();
        this->save();
    }

    // forma sotto il dito (quella piu vicina alla camera)
    int pick(CCPoint at) {
        auto f = m_fields.self();
        int best = -1;
        float bestZ = -1e9f;
        for (int i = 0; i < static_cast<int>(f->shapes.size()); i++) {
            auto const& s = f->shapes[i];
            float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
            for (auto const& face : m3d::mesh(s)) for (auto v : face) {
                auto p = m3d::project(s, m3d::transform(s, v));
                x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
                y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
            }
            if (at.x >= x0 && at.x <= x1 && at.y >= y0 && at.y <= y1 && s.pos.z >= bestZ) {
                best = i;
                bestZ = s.pos.z;
            }
        }
        return best;
    }

    bool ccTouchBegan(CCTouch* touch, CCEvent* event) {
        auto f = m_fields.self();
        // 3D spento, strumento Vista o tocco sulla barra in basso: editor normale
        if (!f->active || f->tool == ToolView || touch->getLocation().y < 90) {
            f->passing = true;
            return EditorUI::ccTouchBegan(touch, event);
        }
        if (f->dragging) return false;  // un dito alla volta
        f->passing = false;
        auto at = m_editorLayer->m_objectLayer->convertToNodeSpace(touch->getLocation());
        f->start = at;
        f->dragging = true;

        if (f->tool == ToolBrush) {
            this->remember();
            m3d::Shape s;
            s.type = m3d::Stroke;
            s.color = f->color;
            s.thick = f->thick;
            s.pos = {at.x, at.y, 0};
            s.pts.push_back({0, 0, 0});
            f->shapes.push_back(s);
            f->selected = static_cast<int>(f->shapes.size()) - 1;
        } else {
            int hit = this->pick(at);
            if (f->tool == ToolSelect || hit >= 0) f->selected = hit;
            if (this->hasSelection() && f->tool != ToolSelect) {
                this->remember();
                f->original = f->shapes[f->selected];
            }
        }
        this->refresh();
        return true;
    }

    void ccTouchMoved(CCTouch* touch, CCEvent* event) {
        auto f = m_fields.self();
        if (f->passing) return EditorUI::ccTouchMoved(touch, event);
        if (!f->dragging || !this->hasSelection()) return;

        auto at = m_editorLayer->m_objectLayer->convertToNodeSpace(touch->getLocation());
        auto& s = f->shapes[f->selected];
        auto const& o = f->original;
        float dx = at.x - f->start.x, dy = at.y - f->start.y;
        int axis = f->axis;

        if (f->tool == ToolBrush) {
            m3d::V3 p{at.x - s.pos.x, at.y - s.pos.y, 0};
            auto last = s.pts.back();
            if (std::hypot(p.x - last.x, p.y - last.y) < 8.f || s.pts.size() >= 150) return;
            s.pts.push_back(p);
        } else if (f->tool == ToolMove) {
            s = o;
            if (axis == AxisAll || axis == AxisX) s.pos.x += dx;
            if (axis == AxisAll || axis == AxisY) s.pos.y += dy;
            if (axis == AxisZ) s.pos.z = std::clamp(o.pos.z + dy, -300.f, 300.f);
        } else if (f->tool == ToolRotate) {
            s = o;
            if (axis == AxisAll || axis == AxisX) s.rot.x -= dy * .02f;
            if (axis == AxisAll || axis == AxisY) s.rot.y += dx * .02f;
            if (axis == AxisZ) s.rot.z += (dx - dy) * .02f;
        } else if (f->tool == ToolScale) {
            s = o;
            float k = std::clamp(1.f + (dx + dy) / 60.f, .1f, 10.f);
            if (axis == AxisAll || axis == AxisX) s.scale.x *= k;
            if (axis == AxisAll || axis == AxisY) s.scale.y *= k;
            if (axis == AxisAll || axis == AxisZ) s.scale.z *= k;
        } else {
            return;
        }
        this->refresh();
    }

    void ccTouchEnded(CCTouch* touch, CCEvent* event) {
        auto f = m_fields.self();
        if (f->passing) return EditorUI::ccTouchEnded(touch, event);
        if (!f->dragging) return;
        f->dragging = false;
        // un tocco singolo col pennello non crea nulla
        if (f->tool == ToolBrush && this->hasSelection() && f->shapes[f->selected].pts.size() < 2) {
            f->shapes.erase(f->shapes.begin() + f->selected);
            f->selected = -1;
        }
        this->refresh();
        this->save();
    }

    void ccTouchCancelled(CCTouch* touch, CCEvent* event) {
        auto f = m_fields.self();
        if (f->passing) return EditorUI::ccTouchCancelled(touch, event);
        f->dragging = false;
        this->refresh();
        this->save();
    }
};

// ---------------------------------------------------------------- gioco

class $modify(PlayLayer) {
    void setupHasCompleted() {
        PlayLayer::setupHasCompleted();
        auto shapes = m3d::load(m_level);
        if (shapes.empty()) return;
        m3d::render(m3d::makeCanvas(m_objectLayer), shapes, -1);
    }
};
