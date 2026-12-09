#include "viewport.h"
#include <QtEndian>
#include <QtWidgets>
#include <cmath>

class Window : public QMainWindow {
    Viewport *view = new Viewport;
    QTreeWidget *scene = new QTreeWidget;
    QWidget *controls = new QWidget;
    QMenu *library = new QMenu(this);
    std::array<QDoubleSpinBox *, 6> joint{}, tcp{};
    std::array<QSlider *, 6> slider{};
    QDir data{QCoreApplication::applicationDirPath() + "/data"};
    int selected = -1;

    void refresh() {
        controls->setEnabled(selected >= 0);
        if (selected < 0)
            return;
        const auto &robot = view->robots.at(selected);
        auto pose = robot.basePose();
        for (int i = 0; i < 6; ++i) {
            QSignalBlocker blockInput(joint[i]), blockSlider(slider[i]);
            joint[i]->setValue(robot.joints[i]);
            slider[i]->setValue(qRound(robot.joints[i] * 100));
            tcp[i]->setValue(pose[i]);
        }
        view->update();
    }
    void applyJoints(Axes values) {
        auto next = view->robots.at(selected);
        next.joints = values;
        try {
            next.updateFrames();
        } catch (const std::exception &e) {
            statusBar()->showMessage(e.what());
            refresh();
            return;
        }
        view->robots[selected] = next;
        refresh();
    }
    void setJoint(int i, double angle) {
        if (selected < 0)
            return;
        auto values = view->robots[selected].joints;
        values[i] = angle;
        applyJoints(values);
    }

  public:
    Window() {
        setWindowTitle("Wi-Sim · 机器人工作站");
        resize(1280, 780);
        auto bar = addToolBar("工作站");
        bar->setMovable(false);
        auto brand = new QLabel("  Wi-Sim   /   仿真工作站   ");
        brand->setObjectName("brand");
        bar->addWidget(brand);
        auto add = new QToolButton;
        add->setText("＋ 机器人库");
        add->setMenu(library);
        add->setPopupMode(QToolButton::InstantPopup);
        bar->addWidget(add);
        for (const auto &file : models()) {
            auto action = library->addAction(QFileInfo(file).completeBaseName().replace('-', ' '));
            if (file.compare("Fanuc-M-710iC-70.robot", Qt::CaseInsensitive)) {
                action->setText(action->text() + "（模型待补充）");
                action->setEnabled(false);
                continue;
            }
            connect(action, &QAction::triggered, this, [this, file] {
                try {
                    addModel(file);
                } catch (const std::exception &e) {
                    QMessageBox::warning(this, "机器人库", QString::fromUtf8(e.what()));
                }
            });
        }
        if (library->isEmpty())
            library->addAction("未找到 data/robot 模型")->setEnabled(false);
        auto split = new QSplitter;
        setCentralWidget(split);
        auto left = new QWidget;
        auto sidebar = new QVBoxLayout(left);
        scene->setHeaderHidden(true);
        sidebar->addWidget(new QLabel("场景机器人"));
        sidebar->addWidget(scene);
        split->addWidget(left);
        auto center = new QWidget;
        auto canvas = new QVBoxLayout(center);
        auto views = new QHBoxLayout;
        views->addWidget(new QLabel("三维视图"));
        views->addStretch();
        for (QString label : {"等轴测", "俯视", "适配"}) {
            auto b = new QPushButton(label);
            views->addWidget(b);
            connect(b, &QPushButton::clicked, this, [this, label] {
                if (label == "适配")
                    view->fit();
                else
                    view->preset(label == "俯视");
            });
        }
        canvas->addLayout(views);
        canvas->addWidget(view, 1);
        canvas->addWidget(new QLabel("左键旋转   ·   中键或右键平移   ·   滚轮缩放"));
        split->addWidget(center);
        auto panel = new QVBoxLayout(controls);
        panel->addWidget(new QLabel("关节角度  /  °"));
        for (int i = 0; i < 6; ++i) {
            auto row = new QHBoxLayout;
            row->addWidget(new QLabel("J" + QString::number(i + 1)));
            slider[i] = new QSlider(Qt::Horizontal);
            slider[i]->setRange(int(jointMin[i] * 100), int(jointMax[i] * 100));
            joint[i] = new QDoubleSpinBox;
            joint[i]->setRange(jointMin[i], jointMax[i]);
            joint[i]->setKeyboardTracking(false);
            joint[i]->setDecimals(2);
            row->addWidget(slider[i], 1);
            row->addWidget(joint[i]);
            panel->addLayout(row);
            connect(slider[i], &QSlider::valueChanged, this,
                    [this, i](int n) { setJoint(i, n / 100.); });
            connect(joint[i], &QDoubleSpinBox::valueChanged, this,
                    [this, i](double d) { setJoint(i, d); });
        }
        auto reset = new QPushButton("恢复初始位姿");
        panel->addWidget(reset);
        connect(reset, &QPushButton::clicked, this, [this] { applyJoints({}); });
        panel->addSpacing(18);
        panel->addWidget(new QLabel("TCP 位姿  /  机器人 Base"));
        auto grid = new QGridLayout;
        QStringList labels = {"X", "Y", "Z", "W", "P", "R"};
        for (int i = 0; i < 6; ++i) {
            tcp[i] = new QDoubleSpinBox;
            tcp[i]->setButtonSymbols(QAbstractSpinBox::NoButtons);
            tcp[i]->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
            tcp[i]->setMinimumWidth(88);
            tcp[i]->setDecimals(2);
            tcp[i]->setRange(-99999, 99999);
            tcp[i]->setSuffix(i < 3 ? " mm" : " °");
            grid->addWidget(new QLabel(labels[i]), (i % 3) * 2, i / 3);
            grid->addWidget(tcp[i], (i % 3) * 2 + 1, i / 3);
        }
        panel->addLayout(grid);
        auto save = new QPushButton("保存 TCP 目标");
        panel->addWidget(save);
        connect(save, &QPushButton::clicked, this, [this] {
            Axes target;
            for (int i = 0; i < 6; ++i)
                target[i] = tcp[i]->value();
            view->robots[selected].target = target;
            statusBar()->showMessage("已保存该机器人的 TCP 目标，等待逆运动学求解");
        });
        auto recall = new QPushButton("读取已存目标");
        panel->addWidget(recall);
        connect(recall, &QPushButton::clicked, this, [this] {
            const auto &target = view->robots[selected].target;
            if (!target) {
                statusBar()->showMessage("当前机器人尚未保存目标");
                return;
            }
            for (int i = 0; i < 6; ++i)
                tcp[i]->setValue((*target)[i]);
            statusBar()->showMessage("正在显示已存目标");
        });
        panel->addStretch();
        auto scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setWidget(controls);
        split->addWidget(scroll);
        split->setStretchFactor(1, 1);
        split->setSizes({225, 720, 330});
        connect(scene, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem *item) {
            selected = item ? item->data(0, Qt::UserRole).toInt() : -1;
            refresh();
        });
        refresh();
        statusBar()->showMessage("从机器人库添加模型");
        setStyleSheet("QMainWindow,QSplitter{background:#edf2f5} QWidget{font-family:'Microsoft "
                      "YaHei UI';font-size:10pt;color:#233947}"
                      "QToolBar{background:#19333d;spacing:10px;padding:8px} "
                      "QLabel#brand{color:white;font-weight:bold;font-size:13pt}"
                      "QPushButton,QToolButton,QDoubleSpinBox{background:white;border:1px solid "
                      "#bccdd1;border-radius:4px;padding:4px}"
                      "QPushButton:hover,QToolButton:hover{border-color:#14887e} "
                      "QListWidget{background:white;border:0}"
                      "QListWidget::item:selected{background:#c1e6df;color:#14493e} "
                      "QSplitter::handle{background:#d5e0e3}");
    }
    QStringList models() const {
        return QDir(data.filePath("robot")).entryList({"*.robot"}, QDir::Files, QDir::Name);
    }
    void addModel(const QString &file) {
        if (file.compare("Fanuc-M-710iC-70.robot", Qt::CaseInsensitive))
            throw std::runtime_error("该型号尚未配置关节参数和可视化网格");
        QFile def(data.filePath("robot/" + file));
        if (!def.open(QIODevice::ReadOnly))
            throw std::runtime_error("无法打开机器人文件");
        auto bytes = def.readAll();
        const auto expected = bytes.size() < 4 ? 0U : qFromBigEndian<quint32>(bytes.constData());
        if (!expected || expected > 100000000 || qUncompress(bytes).size() != expected)
            throw std::runtime_error("机器人文件损坏");
        view->loadMeshes(data.filePath("cad/FANUC-M-710iC-70/visual_stl"));
        Robot r;
        r.origin = {-3.6f * float(view->robots.size()), 0, 0};
        r.updateFrames();
        view->robots.push_back(r);
        int index = int(view->robots.size()) - 1;
        auto node = new QTreeWidgetItem(scene, {QString("FANUC M-710iC/70  ·  %1").arg(index + 1)});
        node->setData(0, Qt::UserRole, index);
        for (int i = 1; i <= 6; ++i) {
            auto child = new QTreeWidgetItem(node, {"J" + QString::number(i)});
            child->setData(0, Qt::UserRole, index);
        }
        node->setExpanded(true);
        scene->setCurrentItem(node);
        view->fit();
        statusBar()->showMessage("已载入 FANUC M-710iC/70");
    }
    void initialize(const QString &name, const QString &angles) {
        if (name.isEmpty() && angles.isEmpty())
            return;
        QString file;
        for (auto entry : models()) {
            if (entry.contains(name, Qt::CaseInsensitive) ||
                QString(entry).replace('-', ' ').contains(name, Qt::CaseInsensitive)) {
                file = entry;
                break;
            }
        }
        if (file.isEmpty())
            throw std::runtime_error("找不到指定的机器人");
        addModel(file);
        if (!angles.isEmpty()) {
            auto fields = angles.split(',');
            Axes values;
            if (fields.size() != 6)
                throw std::runtime_error("--joints requires six angles");
            for (int i = 0; i < 6; ++i) {
                bool ok;
                auto d = fields[i].toDouble(&ok);
                if (!ok || !std::isfinite(d))
                    throw std::runtime_error("invalid angle");
                values[i] = std::clamp(d, jointMin[i], jointMax[i]);
            }
            applyJoints(values);
        }
    }
    bool saveShot(const QString &path) {
        return view->isValid() && view->renderError.isEmpty() &&
               QDir().mkpath(QFileInfo(path).absolutePath()) && grab().save(path);
    }
};

int main(int argc, char **argv) {
    QSurfaceFormat format;
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    QCommandLineParser cli;
    cli.addHelpOption();
    for (QString name : {"robot", "joints", "screenshot"})
        cli.addOption({name, name, "value"});
    cli.process(app);
    Window w;
    try {
        w.initialize(cli.value("robot"), cli.value("joints"));
    } catch (const std::exception &e) {
        qCritical("%s", e.what());
        return 2;
    }
    w.show();
    if (cli.isSet("screenshot"))
        QTimer::singleShot(900, &w, [&] { app.exit(w.saveShot(cli.value("screenshot")) ? 0 : 3); });
    return app.exec();
}
