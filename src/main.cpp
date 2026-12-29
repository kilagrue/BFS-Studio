#include "compile.h"
#include "model.h"
#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QQuaternion>
#include <QSaveFile>
#include <QScrollArea>
#include <QSpinBox>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QUuid>
#include <QtMath>
#include <functional>
using namespace bfs;
class View : public QWidget {
public:
  Project doc;
  Body body;
  int selected = 0, grab = -1, layer = 0, band = 2, axis = -1;
  std::function<void(Bone)> transform;
  QPointF dragStart;
  QPointF direction(int k) const {
    Vec d;
    d[k] = 1;
    auto a = rotation * d;
    return QPointF(a.x(), -a.y());
  }
  void moveEnd(QPointF pos) {
    auto d = direction(axis);
    float shift = QPointF::dotProduct(pos - dragStart, d) /
                  (scale * std::max(.01, QPointF::dotProduct(d, d)));
    if (std::abs(shift) < .02)
      return;
    Bone b = doc.bones[selected];
    Vec local = body.tips[selected] - body.anchors[selected];
    local[axis] += shift;
    if (b.parent >= 0)
      local = body.rotations[b.parent].conjugated() * local;
    if (local.length() < .01)
      return;
    b.length = std::clamp(qRound(local.length() * 10), 10, 60);
    local.normalize();
    // Authoring a tip replaces this bone's relative pose with a new bind
    // direction.
    b.pose = QQuaternion();
    b.bend =
        qRound(qRadiansToDegrees(std::asin(std::clamp(local.y(), -1.f, 1.f))));
    b.twist = qRound(qRadiansToDegrees(std::atan2(-local.z(), local.x())));
    transform(b);
  }
  bool play = true, bones = true, wire = false, skin = true;
  float zoom = 1, yaw = -18, pitch = 16, scale = 1;
  Vec center, goal;
  QQuaternion rotation;
  QPointF last;
  bool drawing = false, drawMode = false;
  std::function<void(int)> selectBone;
  std::function<void(Bone)> append;
  int nearest(QPointF point, bool tipsOnly) {
    double best = 18;
    int hit = -1;
    for (int i = 0; i < int(doc.bones.size()); i++) {
      auto a = screen(body.anchors[i]), d = screen(body.tips[i]) - a;
      double t =
          tipsOnly
              ? 1
              : std::clamp(QPointF::dotProduct(point - a, d) /
                               std::max(.000001, QPointF::dotProduct(d, d)),
                           0., 1.);
      double distance = QLineF(point, a + t * d).length();
      if (distance < best) {
        best = distance;
        hit = i;
      }
    }
    return hit;
  }
  void finish(QPointF end) {
    drawing = false;
    update();
    QPointF d = end - screen(body.tips[selected]);
    if (QLineF(QPointF(), d).length() < 12)
      return;
    Vec dir = body.rotations[selected].conjugated() *
              (rotation.conjugated() * Vec(d.x(), -d.y(), 0));
    Bone child;
    child.parent = selected;
    child.length = std::clamp(qRound(dir.length() * 10 / scale), 10, 60);
    child.radius = std::min(doc.bones[selected].radius, 4);
    dir.normalize();
    child.bend =
        qRound(qRadiansToDegrees(std::asin(std::clamp(dir.y(), -1.f, 1.f))));
    child.twist = qRound(qRadiansToDegrees(std::atan2(-dir.z(), dir.x())));
    append(child);
  }
  void rebuild() {
    drawing = false;
    grab = -1;
    body.build(doc);
    Vec lo, hi;
    for (auto p : body.rest)
      for (int k = 0; k < 3; k++) {
        lo[k] = std::min(lo[k], p[k]);
        hi[k] = std::max(hi[k], p[k]);
      }
    center = (lo + hi) * .5f;
    update();
  }
  QPointF screen(Vec p) const {
    Vec q = rotation * (p - center);
    return {width() * .5 + scale * q.x(), height() * .5 - scale * q.y()};
  }
  void paintEvent(QPaintEvent *) override {
    QPainter g(this);
    g.fillRect(rect(), QColor("#151924"));
    g.setPen(QColor("#242a38"));
    for (int i = 0; i < width(); i += 32)
      g.drawLine(i, 0, i, height());
    for (int i = 0; i < height(); i += 32)
      g.drawLine(0, i, width(), i);
    rotation = QQuaternion::fromEulerAngles(pitch, yaw, 0);
    float radius = .5;
    for (auto p : body.rest)
      radius = std::max(radius, (p - center).length());
    scale = .44f * std::min(width(), height()) * zoom / radius;
    auto &p = body.points;
    auto faces = body.skin;
    auto depth = [&](Face f) {
      return (rotation * (p[f.a] + p[f.b] + p[f.c])).z();
    };
    std::sort(faces.begin(), faces.end(),
              [&](Face a, Face b) { return depth(a) < depth(b); });
    g.setRenderHint(QPainter::Antialiasing);
    if (skin || wire)
      for (auto f : faces) {
        Vec normal =
            rotation * QVector3D::normal(p[f.b] - p[f.a], p[f.c] - p[f.a]);
        if (normal.z() < 0)
          continue;
        QColor col(doc.bones[f.bone].color);
        float light =
            .55 +
            .55 * std::max(0.f, Vec::dotProduct(normal, Vec(-.35, .65, .67)));
        col = col.darker(int((f.dark ? 115 : 95) / light));
        if (!skin)
          col = QColor(31, 105, 108, 100);
        g.setBrush(col);
        g.setPen(QPen(wire ? QColor("#60deca") : col, wire ? 1 : .8));
        g.drawPolygon(
            QPolygonF{screen(p[f.a]), screen(p[f.b]), screen(p[f.c])});
      }
    if (bones || drawMode)
      for (int i = 0; i < int(doc.bones.size()); i++) {
        QPointF a = screen(body.anchors[i]), b = screen(body.tips[i]);
        g.setPen(QPen(QColor("#252433"), 11, Qt::SolidLine, Qt::RoundCap));
        g.drawLine(a, b);
        g.setPen(QPen(i == selected ? QColor("#ffbc60") : QColor("#eee9fa"), 6,
                      Qt::SolidLine, Qt::RoundCap));
        g.drawLine(a, b);
        g.setBrush(QColor("#222637"));
        g.drawEllipse(a, 6, 6);
        g.drawEllipse(b, 6, 6);
      }
    g.setPen(QColor("#abb8d2"));
    g.drawText(20, 30,
               QString("BFS   /   %1 骨      %2 四面体      %3 表面三角形")
                   .arg(doc.bones.size())
                   .arg(body.cells.size())
                   .arg(faces.size()));
    g.drawText(
        20, 52,
        QString("连续关节 %1 / %2").arg(body.welded).arg(doc.bones.size() - 1));
    if (layer == 1) {
      QPolygonF line;
      for (int i = 0; i < int(p.size()); i++)
        if (body.owner[i] == selected && body.section[i] == band && i % (doc.sides + 1) != 0)
          line << screen(p[i]);
      g.setBrush(Qt::NoBrush);
      g.setPen(QPen(QColor("#58ffde"), 3));
      g.drawPolygon(line);
    }
    if (layer == 0 && bones && !drawMode) {
      auto start = screen(body.tips[selected]);
      for (int k = 0; k < 3; k++) {
        QPointF d = direction(k);
        if (QPointF::dotProduct(d, d) < .04)
          continue;
        auto end = start + d * 65;
        QColor col(k == 0 ? "#ff786a" : k == 1 ? "#73ef94" : "#70afff");
        g.setPen(QPen(col, 3));
        g.setBrush(col);
        g.drawLine(start, end);
        g.drawEllipse(end, 5, 5);
        g.drawText(end + QPointF(6, -6), QString("XYZ").mid(k, 1));
      }
      if (axis >= 0) {
        g.setPen(QPen(Qt::white, 1, Qt::DashLine));
        g.drawLine(start, last);
      }
    }
    g.drawText(20, height() - 20,
               drawMode ? "从骨末端拖出子骨 · 单击骨干选择"
                        : "左键拉肉   Ctrl 选骨   Shift 从骨末端建骨   "
                          "右键环视   滚轮缩放");
    if (drawing) {
      g.setPen(QPen(QColor("#ffc369"), 3, Qt::DashLine));
      g.drawLine(screen(body.tips[selected]), last);
      g.drawEllipse(last, 6, 6);
    }
  }
  void mousePressEvent(QMouseEvent *e) override {
    last = e->position();
    if (e->button() != Qt::LeftButton)
      return;
    bool build = drawMode || (e->modifiers() & Qt::ShiftModifier);
    if (build || (e->modifiers() & Qt::ControlModifier)) {
      int hit = nearest(last, build);
      drawing = build && hit >= 0;
      if (hit < 0)
        hit = nearest(last, false);
      if (hit >= 0)
        selectBone(hit);
      update();
      return;
    }
    if (layer == 0 && bones)
      for (int k = 0; k < 3; k++) {
        auto d = direction(k);
        if (QPointF::dotProduct(d, d) >= .04 &&
            QLineF(last, screen(body.tips[selected]) + d * 65).length() < 11) {
          axis = k;
          dragStart = last;
          return;
        }
      }
    float best = 36;
    for (int i = 0; i < int(body.points.size()); i++)
      if (body.weight[i]) {
        Vec q = body.points[i];
        float dist = QLineF(last, screen(q)).length() -
                     (rotation * (q - center)).z() * 2;
        if (dist < best) {
          best = dist;
          grab = i;
          goal = q;
        }
      }
  }
  void mouseMoveEvent(QMouseEvent *e) override {
    auto d = e->position() - last;
    last = e->position();
    if (drawing) {
      update();
      return;
    }
    if (axis >= 0) {
      update();
      return;
    }
    if (grab >= 0) {
      Vec base = body.rest[grab];
      Vec delta =
          goal + rotation.conjugated() * Vec(d.x() / scale, -d.y() / scale, 0) -
          base;
      float limit = .065f * doc.bones[body.owner[grab]].radius;
      goal = base + delta.normalized() * std::min(limit, delta.length());
    } else if (e->buttons() & Qt::RightButton) {
      yaw += d.x() * .5;
      pitch += d.y() * .5;
      update();
    }
  }
  void mouseReleaseEvent(QMouseEvent *e) override {
    if (axis >= 0 && e->button() == Qt::LeftButton) {
      moveEnd(e->position());
      axis = -1;
      update();
      return;
    }
    if (drawing && e->button() == Qt::LeftButton)
      finish(e->position());
    grab = -1;
  }
  void wheelEvent(QWheelEvent *e) override {
    zoom = std::clamp(zoom * float(std::exp(e->angleDelta().y() * .001)), .2f,
                      8.f);
    update();
  }
};
class Editor : public QMainWindow {
public:
  View *v = new View;
  QTreeWidget *tree = new QTreeWidget;
  QSpinBox *band = new QSpinBox, *sizePct = new QSpinBox;
  QCheckBox *pin = new QCheckBox("固定当前截面");
  int revision = 1;
  QByteArray content() const {
    return QJsonDocument(migrate(v->doc)).toJson(QJsonDocument::Compact);
  }
  QByteArray encoded() const {
    return QJsonDocument(O{{"format", "BFS4"},
                           {"model", migrate(v->doc)},
                           {"revision", revision}})
        .toJson();
  }
  void identify() {
    for (auto &b : v->doc.bones)
      if (b.boneId.isEmpty()) {
        auto tag = QUuid::createUuid().toString(QUuid::Id128);
        b.boneId = "b_" + tag;
        b.fleshId = "f_" + tag;
        b.skinId = "s_" + tag;
      }
  }
  std::vector<QSpinBox *> fields;
  std::vector<Project> undo, redo;
  QByteArray saved;
  QString path;
  QTimer timer;
  bool confirm() {
    return saved == content() ||
           QMessageBox::question(this, "未保存", "放弃未保存的修改？",
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No) == QMessageBox::Yes;
  }
  void closeEvent(QCloseEvent *e) override {
    if (!confirm())
      e->ignore();
  }
  void refresh() {
    QSignalBlocker guard(tree);
    tree->clear();
    v->selected = std::clamp(v->selected, 0, int(v->doc.bones.size()) - 1);
    std::vector<QTreeWidgetItem *> rows;
    for (auto &bone : v->doc.bones) {
      auto make = [&](QTreeWidgetItem *parent, QString id, QString type,
                      QString color) {
        auto item = new QTreeWidgetItem(QStringList{type + "   " + id});
        if (parent)
          parent->addChild(item);
        else
          tree->addTopLevelItem(item);
        item->setToolTip(0, id);
        item->setData(0, Qt::UserRole, int(rows.size()));
        item->setForeground(0, QColor(color));
        return item;
      };
      auto root = make(bone.parent < 0 ? nullptr : rows[bone.parent],
                       bone.boneId, "骨", "#ffbe71");
      auto meat = make(root, bone.fleshId, "肉", "#63d9c1");
      auto surface = make(meat, bone.skinId, "皮", "#bba5ff");
      if (rows.size() == size_t(v->selected))
        tree->setCurrentItem(v->layer == 0   ? root
                             : v->layer == 1 ? meat
                                             : surface);
      rows.push_back(root);
    }
    tree->expandAll();
    tree->scrollToItem(tree->currentItem());
    auto b = v->doc.bones[v->selected];
    QSignalBlocker ga(sizePct), gb(pin);
    sizePct->setValue(b.profile[v->band]);
    pin->setChecked(b.pins & (1 << v->band));
    int j = 0;
    for (auto n :
         {b.length, b.radius, b.bend, b.twist, b.stiffness, b.damping}) {
      auto f = fields[j++];
      QSignalBlocker block(f);
      f->setValue(n);
    }
    setWindowTitle(QString("BFS Studio  0.8    /    ") +
                   (path.isEmpty() ? "未命名" : path) +
                   (saved == content() ? "" : " *"));
    v->update();
  }
  void record() {
    revision++;
    undo.push_back(v->doc);
    if (undo.size() > 128)
      undo.erase(undo.begin());
    redo.clear();
  }
  void changed() {
    identify();
    v->rebuild();
    refresh();
  }
  void history(std::vector<Project> &from, std::vector<Project> &to) {
    if (from.empty())
      return;
    revision++;
    to.push_back(v->doc);
    v->doc = from.back();
    from.pop_back();
    changed();
  }
  void write(bool obj) {
    QString name =
        QFileDialog::getSaveFileName(this, "保存",
                                     obj              ? "mesh.obj"
                                     : path.isEmpty() ? "scene.bfs4"
                                                      : path,
                                     obj ? "OBJ (*.obj)" : "BFS (*.bfs4)");
    if (name.isEmpty())
      return;
    QString ext = obj ? ".obj" : ".bfs4";
    if (!name.endsWith(ext, Qt::CaseInsensitive)) {
      name += ext;
      if (QFile::exists(name) &&
          QMessageBox::question(this, "覆盖文件", name + " 已存在，覆盖？") !=
              QMessageBox::Yes)
        return;
    }
    saveAs(name, obj);
  }
  void saveAs(QString name, bool obj = false) {
    QSaveFile file(name);
    auto bytes = obj ? v->body.obj() : encoded();
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() ||
        !file.commit()) {
      QMessageBox::warning(this, "保存失败", file.errorString());
      return;
    }
    if (!obj) {
      saved = content();
      path = name;
      refresh();
    }
  }
  void open(QString name) {
    if (name.isEmpty() || !confirm())
      return;
    QFile f(name);
    try {
      if (!f.open(QIODevice::ReadOnly) || f.size() > 262144)
        throw O{};
      auto data = f.readAll();
      auto root = QJsonDocument::fromJson(data).object();
      Project candidate;
      int rev = 1;
      bool modern = root["format"] == "BFS4";
      if (modern ||
          (root["op"] == "create" && root["apiVersion"].toInt() == 1)) {
        if (modern)
          rev = number(root["revision"], "/revision", 1, 2000000000);
        candidate = compileModel(root["model"].toObject()).project;
      } else {
        if (!candidate.decode(data))
          throw O{};
        candidate = compileModel(migrate(candidate)).project;
      }
      v->doc = std::move(candidate);
      revision = rev;
      path = modern ? name : QString();
    } catch (O error) {
      QMessageBox::warning(this, "打开失败",
                           "无效工程 " + error["path"].toString());
      return;
    }
    saved = content();
    undo.clear();
    redo.clear();
    v->selected = 0;
    changed();
  }
  Editor() {
    resize(1300, 820);
    identify();
    saved = content();
    setCentralWidget(v);
    auto t = addToolBar("工程");
    t->setMovable(false);
    t->addAction("新建", [this] {
      if (confirm()) {
        path.clear();
        v->doc.bones = {{}};
        v->doc.modelId = "scene";
        revision = 1;
        identify();
        undo.clear();
        redo.clear();
        saved = content();
        changed();
      }
    });
    t->addAction("打开", [this] {
       open(QFileDialog::getOpenFileName(this, "打开", {},
                                         "BFS (*.bfs4 *.bfs *.json)"));
     })->setShortcut(QKeySequence::Open);
    t->addAction("保存", [this] {
       write(false);
     })->setShortcut(QKeySequence::Save);
    t->addAction("导出 OBJ", [this] { write(true); });
    t->addSeparator();
    t->addAction("撤销", [this] {
       history(undo, redo);
     })->setShortcut(QKeySequence::Undo);
    t->addAction("重做", [this] {
       history(redo, undo);
     })->setShortcut(QKeySequence::Redo);
    t->addSeparator();
    v->transform = [this](Bone b) {
      record();
      v->doc.bones[v->selected] = b;
      changed();
    };
    v->selectBone = [this](int i) {
      v->selected = i;
      v->layer = 0;
      refresh();
    };
    v->append = [this](Bone b) {
      if (v->doc.bones.size() >= 64) {
        statusBar()->showMessage("已达 64 骨上限", 3000);
        return;
      }
      record();
      v->doc.bones.push_back(b);
      v->selected = v->doc.bones.size() - 1;
      changed();
    };
    auto draw = t->addAction("拖建骨");
    draw->setCheckable(true);
    connect(draw, &QAction::toggled, this, [this](bool on) {
      v->drawMode = on;
      v->update();
    });
    auto camera = [this, t](QString text, float yaw, float pitch) {
      t->addAction(text, [this, yaw, pitch] {
        v->yaw = yaw;
        v->pitch = pitch;
        v->zoom = 1;
        v->update();
      });
    };
    camera("正", 0, 0);
    camera("顶", 0, 90);
    camera("侧", 90, 0);
    camera("立体", -18, 16);
    auto pause = t->addAction("暂停");
    connect(pause, &QAction::triggered, this, [this, pause] {
      v->play = !v->play;
      pause->setText(v->play ? "暂停" : "继续");
    });
    t->addAction("重置模拟", [this] { v->rebuild(); });
    auto dock = new QDockWidget("结构与材料", this);
    dock->setFeatures(QDockWidget::NoDockWidgetFeatures);
    addDockWidget(Qt::RightDockWidgetArea, dock);
    auto pane = new QWidget;
    pane->setMinimumWidth(245);
    auto scroll = new QScrollArea;
    scroll->setWidget(pane);
    scroll->setWidgetResizable(true);
    scroll->setMinimumWidth(275);
    dock->setWidget(scroll);
    auto form = new QFormLayout(pane);
    auto hierarchy = new QDockWidget("对象树", this);
    hierarchy->setFeatures(QDockWidget::NoDockWidgetFeatures);
    hierarchy->setWidget(tree);
    tree->setHeaderHidden(true);
    tree->setMinimumWidth(205);
    tree->setIndentation(14);
    tree->setStyleSheet("QTreeWidget::item{padding:5px} "
                        "QTreeWidget::item:selected{background:#404863}");
    addDockWidget(Qt::LeftDockWidgetArea, hierarchy);
    connect(tree, &QTreeWidget::currentItemChanged, this,
            [this](QTreeWidgetItem *item) {
              if (!item)
                return;
              v->selected = item->data(0, Qt::UserRole).toInt();
              v->layer = item->text(0).startsWith("肉")   ? 1
                         : item->text(0).startsWith("皮") ? 2
                                                          : 0;
              auto b = v->doc.bones[v->selected];
              int j = 0;
              for (auto n : {b.length, b.radius, b.bend, b.twist, b.stiffness,
                             b.damping}) {
                auto f = fields[j++];
                QSignalBlocker guard(f);
                f->setValue(n);
              }
              QSignalBlocker a(sizePct), b2(pin);
              sizePct->setValue(b.profile[v->band]);
              pin->setChecked(b.pins & (1 << v->band));
              v->update();
            });
    auto btn = [&](QString label, auto fn) {
      auto b = new QPushButton(label);
      form->addRow(b);
      connect(b, &QPushButton::clicked, this, fn);
    };
    btn("＋ 添加子骨", [this] {
      auto &a = v->doc.bones;
      if (a.size() >= 64)
        return;
      record();
      a.push_back({v->selected, 22, 4, 30});
      v->selected = a.size() - 1;
      changed();
    });
    btn("删除当前末端骨", [this] {
      int n = v->selected;
      auto &a = v->doc.bones;
      if (!n || std::any_of(a.begin(), a.end(),
                            [=](Bone b) { return b.parent == n; })) {
        statusBar()->showMessage("只能删除非根末端骨", 3000);
        return;
      }
      record();
      v->selected = a[n].parent;
      a.erase(a.begin() + n);
      for (auto &b : a)
        if (b.parent > n)
          b.parent--;
      changed();
    });
    auto field = [&](QString title, int Bone::*key, int lo, int hi) {
      auto f = new QSpinBox;
      fields.push_back(f);
      f->setRange(lo, hi);
      f->setKeyboardTracking(false);
      form->addRow(title, f);
      connect(f, &QSpinBox::valueChanged, this, [this, key](int n) {
        record();
        v->doc.bones[v->selected].*key = n;
        changed();
      });
    };
    field("骨长 × 0.1", &Bone::length, 10, 60);
    field("肉半径 × 0.1", &Bone::radius, 2, 12);
    field("弯曲 °", &Bone::bend, -180, 180);
    field("偏航 °", &Bone::twist, -180, 180);
    field("刚度", &Bone::stiffness, 0, 100);
    field("阻尼", &Bone::damping, 0, 100);
    band->setRange(1, 5);
    band->setValue(3);
    sizePct->setRange(50, 150);
    sizePct->setSuffix("%");
    sizePct->setKeyboardTracking(false);
    form->addRow("肉层截面", band);
    form->addRow("局部粗细", sizePct);
    form->addRow(pin);
    connect(band, &QSpinBox::valueChanged, this, [this](int n) {
      v->band = n - 1;
      v->layer = 1;
      refresh();
    });
    connect(sizePct, &QSpinBox::valueChanged, this, [this](int n) {
      record();
      v->layer = 1;
      v->doc.bones[v->selected].profile[v->band] = n;
      changed();
    });
    connect(pin, &QCheckBox::toggled, this, [this](bool on) {
      record();
      v->layer = 1;
      int &mask = v->doc.bones[v->selected].pins;
      int bit = 1 << v->band;
      mask = on ? mask | bit : mask & ~bit;
      changed();
    });
    btn("皮肤颜色", [this] {
      auto &b = v->doc.bones[v->selected];
      auto col = QColorDialog::getColor(QColor(b.color), this);
      if (col.isValid()) {
        record();
        b.color = col.name();
        refresh();
      }
    });
    auto toggle = [&](QString title, bool *value) {
      auto box = new QCheckBox(title);
      box->setChecked(*value);
      form->addRow(box);
      connect(box, &QCheckBox::toggled, this, [this, value](bool x) {
        *value = x;
        v->update();
      });
    };
    toggle("骨架透视", &v->bones);
    toggle("肉层网格", &v->wire);
    toggle("皮肤", &v->skin);
    changed();
    connect(&timer, &QTimer::timeout, this, [this] {
      if (v->play) {
        for (int i = 0; i < 2; i++)
          v->body.step(v->doc, v->grab, v->goal);
        v->update();
      }
    });
    timer.start(17);
  }
};
int main(int argc, char **argv) {
  QApplication app(argc, argv);
  app.setStyle("Fusion");
  app.setStyleSheet("QWidget{background:#202531;color:#e6ebff;font-size:14px} "
                    "QToolButton,QPushButton,QSpinBox,QComboBox{background:#"
                    "333a4b;padding:7px;border-radius:4px} "
                    "QToolButton:hover,QPushButton:hover{background:#6657b3} "
                    "QToolBar{padding:8px;spacing:6px} QCheckBox{padding:5px}");
  Editor e;
  e.show();
  if (argc == 4 && app.arguments()[1] == "--roundtrip") {
    e.open(app.arguments()[2]);
    e.v->selectBone(1);
    e.grab();
    auto v = e.v;
    int oldLength = v->doc.bones[1].length;
    v->axis = 0;
    v->dragStart = {};
    v->moveEnd(v->direction(0) * v->scale);
    v->axis = -1;
    if (v->doc.bones[1].length == oldLength)
      return 6;
    e.history(e.undo, e.redo);
    e.tree->setCurrentItem(e.tree->topLevelItem(0)->child(1)->child(0));
    if (v->layer != 1)
      return 7;
    e.sizePct->setValue(130);
    e.pin->click();
    e.history(e.undo, e.redo);
    if (e.pin->isChecked())
      return 8;
    e.history(e.redo, e.undo);
    int pinned = 0;
    for (int i = 0; i < int(v->body.points.size()); i++)
      if (v->body.owner[i] == 1 && v->body.section[i] == 2 &&
          !v->body.weight[i])
        pinned++;
    if (pinned != 13)
      return 9;
    if (qEnvironmentVariableIsSet("BFS_STUDIO_CAPTURE"))
      e.grab().save(qEnvironmentVariable("BFS_STUDIO_CAPTURE"));
    e.saveAs(app.arguments()[3]);
    return 0;
  }
  if (argc == 3 && app.arguments()[1] == "--reopen") {
    e.open(app.arguments()[2]);
    auto &bones = e.v->doc.bones;
    return bones.size() != 2 || bones[1].color != "#6688ff" ||
           bones[1].profile[2] != 130 || bones[0].pins != 3;
  }
  if (app.arguments().contains("--smoke")) {
    e.grab();
    auto tip = e.v->screen(e.v->body.tips[1]);
    if (e.v->nearest(tip, true) != 1)
      return 2;
    auto send = [&](QEvent::Type type, QPointF pos) {
      QMouseEvent event(
          type, pos, e.v->mapToGlobal(pos),
          type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton,
          type == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton,
          Qt::ShiftModifier);
      QApplication::sendEvent(e.v, &event);
    };
    send(QEvent::MouseButtonPress, tip);
    if (!e.v->drawing || e.v->selected != 1)
      return 4;
    send(QEvent::MouseMove, tip + QPointF(90, -42));
    send(QEvent::MouseButtonRelease, tip + QPointF(90, -42));
    if (e.v->doc.bones.size() != 3 || e.v->doc.bones.back().parent != 1)
      return 3;
    e.history(e.undo, e.redo);
    e.v->selectBone(0);
    e.fields[0]->setValue(41);
    e.history(e.undo, e.redo);
    return e.v->doc.bones[0].length != 30 || e.grab().isNull();
  }
  if (argc > 1)
    e.open(app.arguments()[1]);
  return app.exec();
}
