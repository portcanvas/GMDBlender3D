#include <Geode/Geode.hpp>
#include <Geode/modify/EditorUI.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <utility>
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
    int cr = 170, cg = 170, cb = 175;  // colore RGB 0-255
    float thick = 5.f;
    V3 pos, rot;
    V3 scale{1, 1, 1};
    std::vector<V3> pts;  // solo per il pennello (relativi a pos)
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
            poly.fill = {s.cr / 255.f * shade, s.cg / 255.f * shade, s.cb / 255.f * shade, 1.f};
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
        o << s.type << ' ' << s.cr << ' ' << s.cg << ' ' << s.cb << ' ' << s.thick << ' ';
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
        in >> s.type >> s.cr >> s.cg >> s.cb >> s.thick;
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

// numeri dei pulsanti: 0..5 = aggiungi forma (stesso ordine di m3d::Type)
enum Act {
    ToolBrush = 10, ToolSelect, ToolMove, ToolRotate, ToolHand,
    PageShapes = 20, PageEdit, PageColor,
    ActDuplicate = 30, ActDelete, ActUndo,
    // ogni coppia: numero pari = meno, numero dispari = piu
    AdjSize = 100, AdjWidth = 102, AdjHeight = 104, AdjDepth = 106,
    AdjMoveZ = 108, AdjRotY = 110, AdjRotX = 112, AdjRotZ = 114, AdjThick = 116,
    Preset = 200
};

constexpr float PX = 8.f, PY = 88.f, PW = 210.f, PH = 215.f;  // posizione e misura del pannello

static const int PRESETS[12][3] = {
    {255, 60, 60}, {255, 150, 40}, {255, 225, 50}, {150, 230, 50}, {40, 200, 90}, {40, 215, 215},
    {50, 120, 255}, {150, 80, 240}, {240, 90, 200}, {255, 255, 255}, {150, 150, 155}, {25, 25, 30}
};

class $modify(My3DEditorUI, EditorUI) {
    struct Fields {
        std::vector<m3d::Shape> shapes;
        std::vector<std::vector<m3d::Shape>> history;
        CCDrawNode* canvas = nullptr;
        CCNode* panel = nullptr;
        CCNode* pages[3] = {nullptr, nullptr, nullptr};
        ButtonSprite* tabBtn[3] = {nullptr, nullptr, nullptr};
        std::vector<std::pair<int, ButtonSprite*>> toolBtn;
        ButtonSprite* toggleSpr = nullptr;
        Slider* sliders[3] = {nullptr, nullptr, nullptr};
        CCSprite* preview = nullptr;
        CCLabelBMFont* colorInfo = nullptr;
        bool active = false;
        bool dragging = false;
        bool passing = false;
        bool syncing = false;
        int selected = -1;
        int tool = ToolSelect;
        int page = 0;
        int cr = 170, cg = 170, cb = 175;  // colore per le nuove forme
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

        this->buildToggle();
        this->buildPanel();
        return true;
    }

    // il tab "3D" accanto ai tab degli oggetti
    void buildToggle() {
        auto f = m_fields.self();
        auto spr = ButtonSprite::create("3D");
        spr->setScale(.7f);
        f->toggleSpr = spr;
        auto item = CCMenuItemSpriteExtra::create(spr, this, menu_selector(My3DEditorUI::on3D));
        item->setID("toggle"_spr);

        CCMenu* menu = nullptr;
        for (auto id : {"tabs-menu", "undo-menu"}) {
            if (auto node = this->getChildByID(id)) {
                menu = typeinfo_cast<CCMenu*>(node);
                if (menu) break;
            }
        }
        if (menu) {
            menu->addChild(item);
            menu->updateLayout();
        } else {
            auto win = CCDirector::get()->getWinSize();
            auto fallback = CCMenu::create();
            fallback->setPosition({win.width / 2, win.height - 45});
            fallback->addChild(item);
            this->addChild(fallback, 100);
        }
    }

    void buildPanel() {
        auto f = m_fields.self();
        f->panel = CCNode::create();
        f->panel->setPosition({PX, PY});
        f->panel->setVisible(false);
        this->addChild(f->panel, 100);

        auto bg = extension::CCScale9Sprite::create("square02b_001.png", CCRect(0, 0, 80, 80));
        bg->setContentSize({PW, PH});
        bg->setAnchorPoint({0, 0});
        bg->setColor(ccc3(0, 0, 0));
        bg->setOpacity(175);
        f->panel->addChild(bg);

        auto addBtn = [this](CCMenu* menu, char const* text, int tag, float x, float y, float scale) {
            auto spr = ButtonSprite::create(text);
            spr->setScale(scale);
            auto item = CCMenuItemSpriteExtra::create(spr, this, menu_selector(My3DEditorUI::onButton));
            item->setTag(tag);
            item->setPosition({x, y});
            menu->addChild(item);
            return spr;
        };
        auto addLabel = [](CCNode* parent, char const* text, float x, float y, float scale) {
            auto label = CCLabelBMFont::create(text, "bigFont.fnt");
            label->setScale(scale);
            label->setAnchorPoint({0.f, .5f});
            label->setPosition({x, y});
            parent->addChild(label);
            return label;
        };
        auto makePage = [&]() {
            auto root = CCNode::create();
            auto menu = CCMenu::create();
            menu->setPosition({0, 0});
            root->addChild(menu);
            f->panel->addChild(root);
            return std::make_pair(root, menu);
        };

        // barra fissa: pagine in alto, azioni in basso
        auto bar = CCMenu::create();
        bar->setPosition({0, 0});
        f->panel->addChild(bar, 5);
        f->tabBtn[0] = addBtn(bar, "Forme", PageShapes, 38, PH - 14, .45f);
        f->tabBtn[1] = addBtn(bar, "Modifica", PageEdit, 105, PH - 14, .45f);
        f->tabBtn[2] = addBtn(bar, "Colore", PageColor, 172, PH - 14, .45f);
        addBtn(bar, "Annulla", ActUndo, 38, 14, .45f);
        addBtn(bar, "Duplica", ActDuplicate, 105, 14, .45f);
        addBtn(bar, "Elimina", ActDelete, 172, 14, .45f);

        // ---- pagina 1: forme e strumenti
        auto p0 = makePage();
        f->pages[0] = p0.first;
        addLabel(p0.first, "Aggiungi una forma:", 10, PH - 34, .36f);
        char const* names[6] = {"Cubo", "Sfera", "Cono", "Cilindro", "Toro", "Piramide"};
        for (int i = 0; i < 6; i++) {
            addBtn(p0.second, names[i], i, 38 + (i % 3) * 67.f, PH - 52 - (i / 3) * 20.f, .45f);
        }
        addLabel(p0.first, "Strumento:", 10, PH - 94, .36f);
        f->toolBtn.push_back({ToolBrush, addBtn(p0.second, "Pennello", ToolBrush, 38, PH - 112, .45f)});
        f->toolBtn.push_back({ToolSelect, addBtn(p0.second, "Scegli", ToolSelect, 105, PH - 112, .45f)});
        f->toolBtn.push_back({ToolMove, addBtn(p0.second, "Muovi", ToolMove, 172, PH - 112, .45f)});
        f->toolBtn.push_back({ToolRotate, addBtn(p0.second, "Ruota", ToolRotate, 38, PH - 132, .45f)});
        f->toolBtn.push_back({ToolHand, addBtn(p0.second, "Mano", ToolHand, 105, PH - 132, .45f)});
        addLabel(p0.first, "Mano = editor normale", 10, PH - 150, .28f);
        addLabel(p0.first, "Spessore pennello", 10, PH - 168, .32f);
        addBtn(p0.second, "-", AdjThick, 150, PH - 168, .5f);
        addBtn(p0.second, "+", AdjThick + 1, 185, PH - 168, .5f);

        // ---- pagina 2: modifica la forma scelta
        auto p1 = makePage();
        f->pages[1] = p1.first;
        addLabel(p1.first, "Scegli una forma e premi:", 10, PH - 34, .32f);
        struct Row { char const* name; int tag; };
        const Row rows[] = {
            {"Grandezza", AdjSize}, {"Larghezza", AdjWidth}, {"Altezza", AdjHeight},
            {"Profondita", AdjDepth}, {"Avanti/indietro", AdjMoveZ}, {"Gira", AdjRotY},
            {"Ribalta", AdjRotX}, {"Inclina", AdjRotZ},
        };
        for (int i = 0; i < 8; i++) {
            float y = PH - 54 - i * 18.f;
            addLabel(p1.first, rows[i].name, 10, y, .32f);
            addBtn(p1.second, "-", rows[i].tag, 150, y, .5f);
            addBtn(p1.second, "+", rows[i].tag + 1, 185, y, .5f);
        }

        // ---- pagina 3: colori (come il color trigger)
        auto p2 = makePage();
        f->pages[2] = p2.first;
        f->colorInfo = addLabel(p2.first, "", 10, PH - 34, .32f);
        f->preview = CCSprite::createWithSpriteFrameName("whiteSquare60_001.png");
        f->preview->setScale(.65f);
        f->preview->setPosition({34, PH - 80});
        p2.first->addChild(f->preview);
        char const* chans[3] = {"R", "G", "B"};
        for (int i = 0; i < 3; i++) {
            float y = PH - 58 - i * 22.f;
            addLabel(p2.first, chans[i], 70, y, .42f);
            auto slider = Slider::create(this, menu_selector(My3DEditorUI::onSlider), .4f);
            slider->setPosition({140, y});
            p2.first->addChild(slider);
            f->sliders[i] = slider;
        }
        addLabel(p2.first, "Colori rapidi:", 10, PH - 130, .32f);
        for (int i = 0; i < 12; i++) {
            auto swatch = CCSprite::createWithSpriteFrameName("whiteSquare60_001.png");
            swatch->setColor(ccc3(PRESETS[i][0], PRESETS[i][1], PRESETS[i][2]));
            swatch->setScale(.4f);
            auto item = CCMenuItemSpriteExtra::create(swatch, this, menu_selector(My3DEditorUI::onButton));
            item->setTag(Preset + i);
            item->setPosition({24 + (i % 6) * 32.f, PH - 152 - (i / 6) * 30.f});
            p2.second->addChild(item);
        }

        this->showPage(0);
    }

    // ---------------------------------------------------------- stato

    bool hasSelection() {
        auto f = m_fields.self();
        return f->selected >= 0 && f->selected < static_cast<int>(f->shapes.size());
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

    void showPage(int page) {
        auto f = m_fields.self();
        f->page = page;
        for (int i = 0; i < 3; i++) f->pages[i]->setVisible(i == page);
        this->updateUI();
    }

    // evidenzia i pulsanti attivi e allinea il selettore colore
    void updateUI() {
        auto f = m_fields.self();
        for (int i = 0; i < 3; i++) {
            f->tabBtn[i]->setColor(i == f->page ? ccc3(255, 255, 255) : ccc3(110, 110, 110));
        }
        for (auto& [tag, spr] : f->toolBtn) {
            spr->setColor(tag == f->tool ? ccc3(255, 255, 255) : ccc3(110, 110, 110));
        }
        f->toggleSpr->setColor(f->active ? ccc3(255, 200, 60) : ccc3(255, 255, 255));

        f->syncing = true;
        int r = f->cr, g = f->cg, b = f->cb;
        if (this->hasSelection()) {
            auto const& s = f->shapes[f->selected];
            r = s.cr; g = s.cg; b = s.cb;
        }
        f->sliders[0]->setValue(r / 255.f);
        f->sliders[1]->setValue(g / 255.f);
        f->sliders[2]->setValue(b / 255.f);
        f->preview->setColor(ccc3(r, g, b));
        f->colorInfo->setString(this->hasSelection() ? "Cambia: la forma scelta" : "Cambia: le nuove forme");
        f->syncing = false;
    }

    void on3D(CCObject*) {
        auto f = m_fields.self();
        f->active = !f->active;
        f->dragging = false;
        f->panel->setVisible(f->active);
        if (!f->active) f->selected = -1;
        this->updateUI();
        this->refresh();
    }

    void setColorTo(int r, int g, int b) {
        auto f = m_fields.self();
        f->cr = r; f->cg = g; f->cb = b;
        if (this->hasSelection()) {
            auto& s = f->shapes[f->selected];
            s.cr = r; s.cg = g; s.cb = b;
        }
    }

    void onSlider(CCObject*) {
        auto f = m_fields.self();
        if (f->syncing) return;
        int v[3];
        for (int i = 0; i < 3; i++) {
            v[i] = static_cast<int>(std::round(std::clamp(f->sliders[i]->getThumb()->getValue(), 0.f, 1.f) * 255.f));
        }
        this->setColorTo(v[0], v[1], v[2]);
        f->preview->setColor(ccc3(v[0], v[1], v[2]));
        this->refresh();
        this->save();
    }

    void addShape(int type) {
        auto f = m_fields.self();
        this->remember();
        auto win = CCDirector::get()->getWinSize();
        auto p = m_editorLayer->m_objectLayer->convertToNodeSpace({win.width / 2 + 60, win.height / 2});
        m3d::Shape s;
        s.type = type;
        s.cr = f->cr; s.cg = f->cg; s.cb = f->cb;
        s.pos = {p.x, p.y, 0};
        s.rot = {.45f, .6f, 0};  // inclinata, cosi si vede che e 3D
        f->shapes.push_back(s);
        f->selected = static_cast<int>(f->shapes.size()) - 1;
        f->tool = ToolMove;
        this->showPage(1);
    }

    void adjust(int base, bool plus) {
        auto f = m_fields.self();
        if (base == AdjThick) {
            f->thick = std::clamp(f->thick + (plus ? 2.f : -2.f), 2.f, 16.f);
            if (this->hasSelection() && f->shapes[f->selected].type == m3d::Stroke) {
                this->remember();
                f->shapes[f->selected].thick = f->thick;
            }
            return;
        }
        if (!this->hasSelection()) return;
        this->remember();
        auto& s = f->shapes[f->selected];
        float k = plus ? 1.15f : 1.f / 1.15f;
        float step = (plus ? 1.f : -1.f) * m3d::PI / 12.f;  // 15 gradi
        auto lim = [](float v) { return std::clamp(v, .1f, 12.f); };
        switch (base) {
            case AdjSize: s.scale = {lim(s.scale.x * k), lim(s.scale.y * k), lim(s.scale.z * k)}; break;
            case AdjWidth: s.scale.x = lim(s.scale.x * k); break;
            case AdjHeight: s.scale.y = lim(s.scale.y * k); break;
            case AdjDepth: s.scale.z = lim(s.scale.z * k); break;
            case AdjMoveZ: s.pos.z = std::clamp(s.pos.z + (plus ? 20.f : -20.f), -300.f, 300.f); break;
            case AdjRotY: s.rot.y += step; break;
            case AdjRotX: s.rot.x += step; break;
            case AdjRotZ: s.rot.z += step; break;
            default: break;
        }
    }

    void onButton(CCObject* sender) {
        auto f = m_fields.self();
        if (!f->active || f->dragging) return;
        int tag = static_cast<CCNode*>(sender)->getTag();

        if (tag < m3d::Stroke) {
            this->addShape(tag);
        } else if (tag >= ToolBrush && tag <= ToolHand) {
            f->tool = tag;
        } else if (tag >= PageShapes && tag <= PageColor) {
            this->showPage(tag - PageShapes);
        } else if (tag == ActUndo) {
            if (!f->history.empty()) {
                f->shapes = f->history.back();
                f->history.pop_back();
                f->selected = -1;
            }
        } else if (tag == ActDuplicate || tag == ActDelete) {
            if (this->hasSelection()) {
                this->remember();
                if (tag == ActDuplicate) {
                    auto copy = f->shapes[f->selected];
                    copy.pos.x += 30;
                    copy.pos.y += 30;
                    f->shapes.push_back(copy);
                    f->selected = static_cast<int>(f->shapes.size()) - 1;
                } else {
                    f->shapes.erase(f->shapes.begin() + f->selected);
                    f->selected = -1;
                }
            }
        } else if (tag >= AdjSize && tag <= AdjThick + 1) {
            this->adjust(tag - tag % 2, tag % 2 == 1);
        } else if (tag >= Preset && tag < Preset + 12) {
            auto const& c = PRESETS[tag - Preset];
            if (this->hasSelection()) this->remember();
            this->setColorTo(c[0], c[1], c[2]);
        }
        this->updateUI();
        this->refresh();
        this->save();
    }

    // ---------------------------------------------------------- tocco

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
        auto loc = touch->getLocation();
        // tocco sul pannello: lo gestiscono i suoi pulsanti
        if (f->active && loc.x >= PX && loc.x <= PX + PW && loc.y >= PY && loc.y <= PY + PH) {
            f->passing = false;
            return false;
        }
        // 3D spento, strumento Mano o tocco sulla barra in basso: editor normale
        if (!f->active || f->tool == ToolHand || loc.y < 90) {
            f->passing = true;
            return EditorUI::ccTouchBegan(touch, event);
        }
        if (f->dragging) return false;  // un dito alla volta
        f->passing = false;
        auto at = m_editorLayer->m_objectLayer->convertToNodeSpace(loc);
        f->start = at;
        f->dragging = true;

        if (f->tool == ToolBrush) {
            this->remember();
            m3d::Shape s;
            s.type = m3d::Stroke;
            s.cr = f->cr; s.cg = f->cg; s.cb = f->cb;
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
        this->updateUI();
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

        if (f->tool == ToolBrush) {
            m3d::V3 p{at.x - s.pos.x, at.y - s.pos.y, 0};
            auto last = s.pts.back();
            if (std::hypot(p.x - last.x, p.y - last.y) < 8.f || s.pts.size() >= 150) return;
            s.pts.push_back(p);
        } else if (f->tool == ToolMove) {
            s = o;
            s.pos.x += dx;
            s.pos.y += dy;
        } else if (f->tool == ToolRotate) {
            s = o;
            s.rot.y += dx * .02f;
            s.rot.x -= dy * .02f;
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
        this->updateUI();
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
