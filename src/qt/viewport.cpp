#include "viewport.h"
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <QtEndian>
#include <QtMath>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <map>
#include <stdexcept>

Viewport::Viewport(QWidget *parent) : QOpenGLWidget(parent) {
    setMinimumSize(320, 280);
    const QVector3D up(0, 0, 1);
    for (QVector3D p :
         {QVector3D(-1, -1, 0), {1, -1, 0}, {1, 1, 0}, {-1, -1, 0}, {1, 1, 0}, {-1, 1, 0}})
        vertices.push_back({p, up});
    floorEnd = int(vertices.size());
    for (int i = -40; i <= 40; ++i) {
        float v = i * .25f;
        for (QVector3D p :
             {QVector3D(v, -10, .001f), {v, 10, .001f}, {-10, v, .001f}, {10, v, .001f}})
            vertices.push_back({p, up});
    }
    gridEnd = int(vertices.size());
    auto tri = [&](QVector3D a, QVector3D b, QVector3D c) {
        auto n = QVector3D::normal(b - a, c - a);
        for (auto p : {a, b, c})
            vertices.push_back({p, n});
    };
    for (int i = 0; i < 20; ++i) {
        auto ring = [](int i, float r, float z) {
            double t = qDegreesToRadians(18. * i);
            return QVector3D(r * std::cos(t), r * std::sin(t), z);
        };
        auto a = ring(i, .008f, 0), b = ring(i + 1, .008f, 0);
        auto c = ring(i, .008f, .23f), d = ring(i + 1, .008f, .23f);
        tri(a, b, c);
        tri(b, d, c);
        tri(ring(i, .024f, .23f), ring(i + 1, .024f, .23f), {0, 0, .30f});
    }
    arrowEnd = int(vertices.size());
}

Viewport::~Viewport() {
    if (context()) {
        makeCurrent();
        buffer.destroy();
        shader.removeAllShaders();
        doneCurrent();
    }
}

void Viewport::loadMeshes(const QString &directory) {
    if (!parts.empty())
        return;
    QDir folder(directory);
    QFile manifest(folder.filePath("manifest.json"));
    if (!manifest.open(QIODevice::ReadOnly))
        throw std::runtime_error("无法读取 FANUC 模型清单");
    auto rows = QJsonDocument::fromJson(manifest.readAll()).array();
    std::vector<Vertex> loaded;
    std::vector<Part> ranges;
    std::array<bool, 7> links{};
    for (auto row : rows) {
        auto obj = row.toObject();
        auto linkName = obj["link"].toString();
        int link = linkName == "base" ? 0 : linkName.mid(1).toInt();
        if (linkName != "base" && (link < 1 || link > 6 || linkName != "j" + QString::number(link)))
            throw std::runtime_error("模型清单关节编号无效");
        QFile file(folder.filePath(obj["file"].toString()));
        if (!file.open(QIODevice::ReadOnly))
            throw std::runtime_error("无法读取 STL");
        auto bytes = file.readAll();
        if (bytes.size() < 84)
            throw std::runtime_error("STL 文件不完整");
        auto count = qFromLittleEndian<quint32>(bytes.constData() + 80);
        if (!count || 84 + 50LL * count != bytes.size())
            throw std::runtime_error("STL 三角面数据不完整");
        auto rgb = obj["rgb"].toArray();
        if (rgb.size() != 3)
            throw std::runtime_error("模型材质无效");
        ranges.push_back(
            {link,
             int(vertices.size() + loaded.size()),
             int(count * 3),
             {float(rgb[0].toDouble()), float(rgb[1].toDouble()), float(rgb[2].toDouble())}});
        // Average adjacent faces on curved surfaces, retaining machined edges.
        const auto start = loaded.size();
        using Point = std::array<float, 3>;
        std::map<Point, std::vector<QVector3D>> facesAt;
        for (quint32 i = 0; i < count; ++i) {
            float coords[12]; // Windows x64 and binary STL both use little-endian IEEE floats.
            std::memcpy(coords, bytes.constData() + 84 + 50LL * i, sizeof coords);
            QVector3D n(coords[0], coords[1], coords[2]);
            for (int j = 3; j < 12; j += 3) {
                Point key{coords[j], coords[j + 1], coords[j + 2]};
                loaded.push_back({{key[0], key[1], key[2]}, n});
                facesAt[key].push_back(n);
            }
        }
        for (size_t i = start; i < loaded.size(); ++i) {
            auto &vertex = loaded[i];
            QVector3D sum;
            for (const auto &face : facesAt.at({vertex.p.x(), vertex.p.y(), vertex.p.z()}))
                if (QVector3D::dotProduct(face, vertex.n) >= .642788f)
                    sum += face;
            if (!sum.isNull())
                vertex.n = sum.normalized();
        }
        links[link] = true;
    }
    if (!std::all_of(links.begin(), links.end(), [](bool ok) { return ok; }))
        throw std::runtime_error("模型缺少连杆");
    vertices.insert(vertices.end(), loaded.begin(), loaded.end());
    parts.swap(ranges);
    dirty = true;
}

void Viewport::initializeGL() {
    initializeOpenGLFunctions();
    const char *vs = R"(attribute vec3 position, normal;
uniform mat4 model, vp;
varying vec3 N;
void main(){N=mat3(model)*normal;gl_Position=vp*model*vec4(position,1.0);})";
    const char *fs = R"(uniform vec3 color;
varying vec3 N;
void main(){vec3 n=normalize(N);float light=.57+.41*max(dot(n,normalize(vec3(.4,-.6,1.))),0.);
gl_FragColor=vec4(color*light+vec3(.025),1.);})";
    if (!shader.addShaderFromSourceCode(QOpenGLShader::Vertex, vs) ||
        !shader.addShaderFromSourceCode(QOpenGLShader::Fragment, fs) || !shader.link() ||
        !buffer.create())
        renderError = tr("OpenGL 初始化失败 ") + shader.log();
    dirty = true;
    glEnable(GL_DEPTH_TEST);
}

QVector3D Viewport::eyeDirection() const {
    float a = qDegreesToRadians(yaw), e = qDegreesToRadians(elevation);
    return {std::cos(a) * std::cos(e), std::sin(a) * std::cos(e), std::sin(e)};
}

void Viewport::paintGL() {
    glClearColor(.105f, .145f, .19f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!renderError.isEmpty()) {
        QPainter p(this);
        p.setPen(Qt::white);
        p.drawText(rect(), Qt::AlignCenter, renderError);
        return;
    }
    QMatrix4x4 projection, view;
    projection.perspective(40, float(width()) / std::max(1, height()), .02f,
                           std::max(160.f, distance + 100.f));
    view.lookAt(center + distance * eyeDirection(), center, {0, 0, 1});
    shader.bind();
    buffer.bind();
    if (dirty) {
        buffer.allocate(vertices.data(), int(vertices.size() * sizeof(Vertex)));
        dirty = false;
    }
    shader.enableAttributeArray("position");
    shader.enableAttributeArray("normal");
    shader.setAttributeBuffer("position", GL_FLOAT, offsetof(Vertex, p), 3, sizeof(Vertex));
    shader.setAttributeBuffer("normal", GL_FLOAT, offsetof(Vertex, n), 3, sizeof(Vertex));
    shader.setUniformValue("vp", projection * view);
    auto draw = [&](const QMatrix4x4 &m, QVector3D color, int first, int count,
                    GLenum mode = GL_TRIANGLES) {
        shader.setUniformValue("model", m);
        shader.setUniformValue("color", color);
        glDrawArrays(mode, first, count);
    };
    QMatrix4x4 ground;
    ground.scale(10, 10, 1);
    draw(ground, {.21f, .27f, .32f}, 0, floorEnd);
    draw({}, {.32f, .40f, .44f}, floorEnd, gridEnd - floorEnd, GL_LINES);
    auto axes = [&](QMatrix4x4 m) {
        QMatrix4x4 x = m, y = m;
        x.rotate(90, 0, 1, 0);
        y.rotate(-90, 1, 0, 0);
        draw(x, {1, .18f, .18f}, gridEnd, arrowEnd - gridEnd);
        draw(y, {.18f, 1, .35f}, gridEnd, arrowEnd - gridEnd);
        draw(m, {.23f, .50f, 1}, gridEnd, arrowEnd - gridEnd);
    };
    axes({});
    for (const auto &robot : robots) {
        for (const auto &part : parts)
            draw(robot.meshTransform(part.link), part.color, part.first, part.count);
        QMatrix4x4 world;
        world.translate(robot.origin);
        axes(world * robot.frames.back());
    }
    shader.disableAttributeArray("position");
    shader.disableAttributeArray("normal");
    buffer.release();
    shader.release();
}

void Viewport::fit() {
    float span = robots.empty() ? 0 : std::abs(robots.back().origin.x());
    center = {-span / 2, 0, 1};
    distance = (4.8f + span * 1.5f) / std::min(1.f, float(width()) / std::max(1, height()));
    update();
}
void Viewport::preset(bool top) {
    yaw = top ? -90 : -55;
    elevation = top ? 89.99f : 24;
    update();
}
void Viewport::mousePressEvent(QMouseEvent *e) { last = e->position().toPoint(); }
void Viewport::mouseMoveEvent(QMouseEvent *e) {
    auto pt = e->position().toPoint(), delta = pt - last;
    last = pt;
    if (e->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
        auto right = QVector3D::crossProduct({0, 0, 1}, eyeDirection()).normalized();
        auto up = QVector3D::crossProduct(eyeDirection(), right);
        center += (-delta.x() * right + delta.y() * up) * distance * .73f / std::max(1, height());
    } else if (e->buttons() & Qt::LeftButton) {
        yaw -= delta.x() * .45f;
        elevation = std::clamp(elevation + delta.y() * .4f, -89.f, 89.f);
    }
    update();
}
void Viewport::wheelEvent(QWheelEvent *e) {
    distance = std::clamp(distance * std::pow(.85f, e->angleDelta().y() / 120.f), .15f,
                          std::max(150.f, 5.f * float(robots.size())));
    update();
    e->accept();
}
