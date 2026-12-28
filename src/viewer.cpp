#include "compile.h"
#include "render.h"
#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSpinBox>
#include <QTemporaryDir>
#include <QThread>
#include <QThreadPool>
#include <QTimer>
#include <memory>
using namespace bfs;
class Canvas : public QWidget {
public:
  QImage image;
  QPoint last;
  QRect frame;
  std::function<void(QPoint, bool, int)> change;
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.fillRect(rect(), QColor("#10131a"));
    if (image.isNull())
      return;
    auto size =
        image.size().scaled(this->size() - QSize(48, 48), Qt::KeepAspectRatio);
    frame = QRect(QPoint(), size);
    frame.moveCenter(rect().center());
    p.setClipRect(frame);
    for (int y = frame.top(); y <= frame.bottom(); y += 14)
      for (int x = frame.left(); x <= frame.right(); x += 14)
        p.fillRect(x, y, 14, 14,
                   QColor(((x - frame.left()) / 14 + (y - frame.top()) / 14) % 2
                              ? "#393e48"
                              : "#454b56"));
    p.setRenderHint(QPainter::SmoothPixmapTransform);
    p.drawImage(frame, image);
  }
  void mousePressEvent(QMouseEvent *e) override { last = e->pos(); }
  void mouseMoveEvent(QMouseEvent *e) override {
    change(e->pos() - last, e->buttons() & Qt::RightButton, 0);
    last = e->pos();
  }
  void wheelEvent(QWheelEvent *e) override {
    change({}, false, e->angleDelta().y() / 12);
  }
};
class Viewer : public QMainWindow {
public:
  Canvas *canvas = new Canvas;
  QLabel *name = new QLabel, *status = new QLabel;
  QPushButton *save = new QPushButton("导出 PNG"),
              *cancel = new QPushButton("取消导出");
  QWidget *panel = new QWidget;
  QComboBox *projection = new QComboBox;
  QCheckBox *alpha = new QCheckBox("透明背景");
  QSpinBox *yaw, *pitch, *zoom, *fov, *light, *w, *h;
  Camera camera;
  QColor bg = "#202a40";
  Surface surface;
  QTimer delay;
  QThreadPool pool;
  std::shared_ptr<std::atomic_bool> active;
  bool exporting = false;
  ~Viewer() {
    if (active)
      *active = true;
    pool.waitForDone();
  }
  void refresh() {
    if (exporting)
      return;
    if (active)
      *active = true;
    delay.start(45);
  }
  void preset(int i) {
    yaw->setValue(i == 1 ? 90 : i == 3 ? 30 : 0);
    pitch->setValue(i == 2 ? 90 : i == 3 ? 20 : 0);
    projection->setCurrentIndex(i == 3);
    zoom->setValue(100);
    camera.offsetX = camera.offsetY = 0;
    refresh();
  }
  void lock(bool busy) {
    exporting = busy;
    panel->setEnabled(!busy);
    canvas->setEnabled(!busy);
    save->setEnabled(!busy);
    cancel->setVisible(busy);
  }
  void start(QString path = {}) {
    if (exporting)
      return;
    delay.stop();
    if (active)
      *active = true;
    active = std::make_shared<std::atomic_bool>(false);
    lock(!path.isEmpty());
    camera.width = w->value();
    camera.height = h->value();
    camera.perspective = projection->currentIndex();
    camera.yaw = yaw->value();
    camera.pitch = pitch->value();
    camera.fov = fov->value();
    camera.zoom = zoom->value() * .01f;
    camera.light = light->value();
    camera.background = alpha->isChecked() ? QColor(Qt::transparent) : bg;
    Camera c = camera;
    if (!exporting) {
      auto size = QSize(c.width, c.height);
      if (size.width() > 900 || size.height() > 900)
        size.scale(900, 900, Qt::KeepAspectRatio);
      c.width = size.width();
      c.height = size.height();
    }
    status->setText(exporting ? "正在导出…" : "更新预览…");
    pool.start([this, c, path, s = surface, token = active] {
      if (*token)
        return;
      QImage img = bfs::render(s, c, token.get());
      if (*token)
        return;
      std::shared_ptr<QSaveFile> file;
      bool ok = !img.isNull();
      if (!path.isEmpty() && ok) {
        file = std::make_shared<QSaveFile>(path);
        ok = file->open(QIODevice::WriteOnly) && img.save(file.get(), "PNG");
        file->moveToThread(thread());
      }
      QMetaObject::invokeMethod(
          this,
          [this, token, img, file, path, ok] {
            if (*token)
              return;
            lock(false);
            if (!ok || (file && !file->commit())) {
              status->setText("渲染或写入失败，请检查路径与可用空间");
              return;
            }
            canvas->image = img;
            canvas->update();
            status->setText(file ? "已保存 " + QFileInfo(path).fileName()
                                 : QString("预览   %1 × %2   /   %3 个三角形")
                                       .arg(img.width())
                                       .arg(img.height())
                                       .arg(surface.faces.size()));
          },
          Qt::QueuedConnection);
    });
  }
  bool load(QString path) {
    if (path.isEmpty() || exporting)
      return false;
    QFile file(path);
    Project p;
    try {
      if (!file.open(QIODevice::ReadOnly) || file.size() > 262144)
        throw O{};
      auto data = file.readAll();
      auto root = QJsonDocument::fromJson(data).object();
      if (root["format"] == "BFS4") {
        number(root["revision"], "/revision", 1, 2000000000);
        p = compileModel(root["model"].toObject()).project;
      } else if (root["op"] == "create" && root["apiVersion"].toInt() == 1)
        p = compileModel(root["model"].toObject()).project;
      else if (!p.decode(data))
        throw O{};
    } catch (O error) {
      status->setText("打开失败，请检查模型 " + error["path"].toString());
      return false;
    }
    Body body;
    body.build(p);
    surface = snapshot(p, body);
    name->setText(QFileInfo(path).fileName());
    preset(3);
    return true;
  }
  Viewer() {
    setWindowTitle("BFS Render   /   0.6");
    resize(1120, 740);
    pool.setMaxThreadCount(1);
    delay.setSingleShot(true);
    connect(&delay, &QTimer::timeout, this, [this] { start(); });
    auto center = new QWidget;
    setCentralWidget(center);
    auto layout = new QVBoxLayout(center);
    auto top = new QHBoxLayout;
    layout->addLayout(top);
    auto label = new QLabel("◈   BFS  RENDER");
    label->setStyleSheet("color:#b7a3ff;font-size:18px;font-weight:bold");
    top->addWidget(label);
    top->addSpacing(22);
    name->setTextFormat(Qt::PlainText);
    name->setMaximumWidth(300);
    top->addWidget(name);
    top->addStretch();
    top->addWidget(cancel);
    top->addWidget(save);
    save->setObjectName("primary");
    auto row = new QHBoxLayout;
    layout->addLayout(row, 1);
    auto left = new QVBoxLayout;
    row->addLayout(left, 1);
    canvas->setMinimumSize(290, 220);
    left->addWidget(canvas, 1);
    left->addWidget(
        new QLabel("左键旋转     /     右键平移     /     滚轮缩放"));
    auto scroll = new QScrollArea;
    scroll->setFixedWidth(275);
    scroll->setWidgetResizable(true);
    scroll->setWidget(panel);
    row->addWidget(scroll);
    auto form = new QFormLayout(panel);
    form->setSpacing(10);
    auto open = new QPushButton("打开模型…");
    form->addRow(open);
    open->setShortcut(QKeySequence::Open);
    connect(open, &QPushButton::clicked, this, [this] {
      load(QFileDialog::getOpenFileName(this, "打开模型", {},
                                        "BFS (*.bfs *.bfs4 *.json)"));
    });
    auto heading = [&](QString title) {
      auto l = new QLabel(title);
      l->setStyleSheet("color:#b7a3ff;font-weight:bold;padding-top:7px");
      form->addRow(l);
    };
    heading("01    相机");
    auto bar = new QHBoxLayout;
    form->addRow(bar);
    int index = 0;
    for (auto text : {"正", "侧", "顶", "透视"}) {
      auto b = new QPushButton(text);
      bar->addWidget(b);
      connect(b, &QPushButton::clicked, this,
              [this, i = index++] { preset(i); });
    }
    projection->addItems({"正交", "透视"});
    form->addRow("投影", projection);
    auto spin = [&](QString title, int min, int max, int value,
                    QString suffix = "") {
      auto box = new QSpinBox;
      box->setRange(min, max);
      box->setValue(value);
      box->setSuffix(suffix);
      box->setKeyboardTracking(false);
      form->addRow(title, box);
      connect(box, &QSpinBox::valueChanged, this, [this] { refresh(); });
      return box;
    };
    yaw = spin("水平", -180, 180, 30, "°");
    yaw->setWrapping(true);
    pitch = spin("俯仰", -90, 90, 20, "°");
    fov = spin("视场角", 15, 100, 40, "°");
    zoom = spin("缩放", 20, 400, 100, "%");
    connect(projection, &QComboBox::currentIndexChanged, this, [this](int i) {
      fov->setEnabled(i);
      refresh();
    });
    heading("02    光照与背景");
    light = spin("主光强度", 0, 200, 100, "%");
    auto color = new QPushButton(bg.name());
    form->addRow("背景色", color);
    form->addRow(alpha);
    connect(color, &QPushButton::clicked, this, [this, color] {
      auto chosen = QColorDialog::getColor(bg, this);
      if (chosen.isValid()) {
        bg = chosen;
        color->setText(bg.name());
        alpha->setChecked(false);
        refresh();
      }
    });
    connect(alpha, &QCheckBox::toggled, this, [this] { refresh(); });
    heading("03    输出尺寸");
    w = spin("宽度", 32, 2048, 1600, " px");
    h = spin("高度", 32, 2048, 1000, " px");
    canvas->change = [this](QPoint d, bool pan, int wheel) {
      if (exporting)
        return;
      if (wheel)
        zoom->setValue(zoom->value() + wheel);
      else if (pan) {
        camera.offsetX = std::clamp(
            camera.offsetX + float(d.x()) / std::max(1, canvas->frame.width()),
            -1.f, 1.f);
        camera.offsetY = std::clamp(
            camera.offsetY + float(d.y()) / std::max(1, canvas->frame.height()),
            -1.f, 1.f);
        refresh();
      } else {
        yaw->setValue((yaw->value() + d.x() + 180 + 36000) % 360 - 180);
        pitch->setValue(pitch->value() + d.y());
      }
    };
    layout->addWidget(status);
    save->setShortcut(QKeySequence::Save);
    connect(save, &QPushButton::clicked, this, [this] {
      QFileDialog dialog(this, "导出 PNG", "render.png", "PNG (*.png)");
      dialog.setAcceptMode(QFileDialog::AcceptSave);
      dialog.setDefaultSuffix("png");
      if (dialog.exec())
        start(dialog.selectedFiles().first());
    });
    connect(cancel, &QPushButton::clicked, this, [this] {
      *active = true;
      lock(false);
      status->setText("已取消导出");
    });
    Body b;
    Project p;
    p.bones[1].color = "#5edac9";
    b.build(p);
    surface = snapshot(p, b);
    name->setText("示例模型");
    lock(false);
    preset(3);
  }
};
int main(int argc, char **argv) {
  QApplication app(argc, argv);
  app.setStyle("Fusion");
  app.setStyleSheet(
      "QWidget{background:#1b202c;color:#e0e5f1;font-size:14px} "
      "QScrollArea{border:none} "
      "QPushButton,QSpinBox,QComboBox{background:#2c3446;border:1px solid "
      "#394359;border-radius:5px;padding:6px} "
      "QPushButton:hover{background:#414c66} "
      "QPushButton#primary{background:#baa7ff;color:#16122b;font-weight:bold;"
      "padding:9px 20px} QWidget:disabled{color:#777e91}");
  Viewer v;
  v.show();
  if (argc == 3 && QString(argv[1]) == "--test") {
    QString dir = QString(argv[2]) + "/";
    QTemporaryDir tmp;
    if (!tmp.isValid())
      return 1;
    auto wait = [&] {
      QElapsedTimer t;
      t.start();
      while ((v.exporting || v.delay.isActive() || v.canvas->image.isNull()) &&
             t.elapsed() < 7000) {
        app.processEvents();
        QThread::msleep(5);
      }
      return !v.canvas->image.isNull() && !v.exporting;
    };
    if (!v.load(dir + "branch.bfs") || !v.load(dir + "ai-create.json") ||
        !v.load(dir + "arm.bfs4") || !wait())
      return 2;
    if (qEnvironmentVariableIsSet("BFS_CAPTURE"))
      v.grab().save(qEnvironmentVariable("BFS_CAPTURE"));
    auto old = v.canvas->image;
    if (v.load(dir + "missing") || v.canvas->image != old)
      return 3;
    auto file = tmp.filePath("out.png");
    v.start(file);
    v.cancel->click();
    v.pool.waitForDone();
    app.processEvents();
    if (QFileInfo::exists(file))
      return 4;
    v.alpha->setChecked(true);
    v.w->setValue(480);
    v.h->setValue(320);
    v.zoom->setValue(110);
    v.start(file);
    if (!wait())
      return 5;
    QImage image(file);
    return image.size() != QSize(480, 320) ||
           image.pixelColor(0, 0).alpha() != 0 ||
           image !=
               bfs::render(v.surface, v.camera).convertToFormat(image.format());
  }
  if (argc > 1)
    v.load(app.arguments()[1]);
  return app.exec();
}
