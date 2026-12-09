#pragma once
#include "robot.h"
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <vector>

class Viewport : public QOpenGLWidget, protected QOpenGLFunctions {
  public:
    explicit Viewport(QWidget *parent = nullptr);
    ~Viewport() override;
    std::vector<Robot> robots;
    void loadMeshes(const QString &directory);
    void fit();
    void preset(bool top);
    QString renderError;

  protected:
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseMoveEvent(QMouseEvent *) override;
    void wheelEvent(QWheelEvent *) override;

  private:
    struct Vertex {
        QVector3D p, n;
    };
    struct Part {
        int link, first, count;
        QVector3D color;
    };
    std::vector<Vertex> vertices;
    std::vector<Part> parts;
    int floorEnd = 0, gridEnd = 0, arrowEnd = 0;
    bool dirty = true;
    QOpenGLBuffer buffer;
    QOpenGLShaderProgram shader;
    QPoint last;
    QVector3D center{0, 0, 1};
    float yaw = -55, elevation = 24, distance = 5;
    QVector3D eyeDirection() const;
};
