#include "model.h"
#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QMainWindow>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QQuaternion>
#include <QSaveFile>
#include <QSpinBox>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
using namespace bfs;
class View : public QWidget {
public:
  Project doc;
  Body body;
  int selected = 0, grab = -1;
  bool play = true, bones = true, wire = false, skin = true;
  float zoom = 1, yaw = -18, pitch = 16, scale = 1;
  Vec center, goal;
  QQuaternion rotation;
  QPointF last;
  void rebuild() {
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
    if (bones)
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
    g.drawText(20, height() - 20, "左键拖动肉层     右键环视     滚轮缩放");
  }
  void mousePressEvent(QMouseEvent *e) override {
    last = e->position();
    if (e->button() != Qt::LeftButton)
      return;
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
  void mouseReleaseEvent(QMouseEvent *) override { grab = -1; }
  void wheelEvent(QWheelEvent *e) override {
    zoom = std::clamp(zoom * float(std::exp(e->angleDelta().y() * .001)), .2f,
                      8.f);
    update();
  }
};
class Editor : public QMainWindow {
public:
  View *v = new View;
  QComboBox *list = new QComboBox;
  std::vector<QSpinBox *> fields;
  std::vector<Project> undo, redo;
  QByteArray saved = v->doc.encode();
  QString path;
  QTimer timer;
  bool confirm() {
    return saved == v->doc.encode() ||
           QMessageBox::question(this, "未保存", "放弃未保存的修改？",
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No) == QMessageBox::Yes;
  }
  void closeEvent(QCloseEvent *e) override {
    if (!confirm())
      e->ignore();
  }
  void refresh() {
    QSignalBlocker guard(list);
    list->clear();
    int i = 0;
    for (auto b : v->doc.bones)
      list->addItem(
          QString("骨 %1   ·   ").arg(++i) +
          (b.parent < 0 ? "根" : QString("父骨 %1").arg(b.parent + 1)));
    v->selected = std::clamp(v->selected, 0, i - 1);
    list->setCurrentIndex(v->selected);
    auto b = v->doc.bones[v->selected];
    int j = 0;
    for (auto n :
         {b.length, b.radius, b.bend, b.twist, b.stiffness, b.damping}) {
      auto f = fields[j++];
      QSignalBlocker block(f);
      f->setValue(n);
    }
    setWindowTitle(QString("BFS Studio  0.2    /    ") +
                   (path.isEmpty() ? "未命名" : path) +
                   (saved == v->doc.encode() ? "" : " *"));
    v->update();
  }
  void record() {
    undo.push_back(v->doc);
    if (undo.size() > 128)
      undo.erase(undo.begin());
    redo.clear();
  }
  void changed() {
    v->rebuild();
    refresh();
  }
  void history(std::vector<Project> &from, std::vector<Project> &to) {
    if (from.empty())
      return;
    to.push_back(v->doc);
    v->doc = from.back();
    from.pop_back();
    changed();
  }
  void write(bool obj) {
    QString name =
        QFileDialog::getSaveFileName(this, "保存",
                                     obj              ? "mesh.obj"
                                     : path.isEmpty() ? "scene.bfs"
                                                      : path,
                                     obj ? "OBJ (*.obj)" : "BFS (*.bfs)");
    if (name.isEmpty())
      return;
    QString ext = obj ? ".obj" : ".bfs";
    if (!name.endsWith(ext, Qt::CaseInsensitive)) {
      name += ext;
      if (QFile::exists(name) &&
          QMessageBox::question(this, "覆盖文件", name + " 已存在，覆盖？") !=
              QMessageBox::Yes)
        return;
    }
    QSaveFile file(name);
    auto bytes = obj ? v->body.obj() : v->doc.encode();
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() ||
        !file.commit()) {
      QMessageBox::warning(this, "保存失败", file.errorString());
      return;
    }
    if (!obj) {
      saved = bytes;
      path = name;
      refresh();
    }
  }
  void open(QString name) {
    if (name.isEmpty() || !confirm())
      return;
    QFile f(name);
    if (!f.open(QIODevice::ReadOnly) || f.size() > 100000 ||
        !v->doc.decode(f.readAll())) {
      QMessageBox::warning(this, "打开失败", "无法读取或格式无效");
      return;
    }
    path = name;
    saved = v->doc.encode();
    undo.clear();
    redo.clear();
    v->selected = 0;
    changed();
  }
  Editor() {
    resize(1120, 740);
    setCentralWidget(v);
    auto t = addToolBar("工程");
    t->setMovable(false);
    t->addAction("新建", [this] {
      if (confirm()) {
        path.clear();
        v->doc.bones = {{}};
        undo.clear();
        redo.clear();
        saved = v->doc.encode();
        changed();
      }
    });
    t->addAction("打开", [this] {
       open(QFileDialog::getOpenFileName(this, "打开", {}, "BFS (*.bfs)"));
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
    dock->setWidget(pane);
    auto form = new QFormLayout(pane);
    form->addRow(list);
    connect(list, &QComboBox::currentIndexChanged, this, [this](int i) {
      v->selected = i;
      refresh();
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
  if (app.arguments().contains("--smoke")) {
    e.fields[0]->setValue(41);
    e.history(e.undo, e.redo);
    return e.v->doc.bones[0].length != 30 || e.grab().isNull();
  }
  if (argc > 1)
    e.open(app.arguments()[1]);
  return app.exec();
}
