#pragma once
#include <QMatrix4x4>
#include <array>
#include <optional>

using Axes = std::array<double, 6>;
inline constexpr Axes jointMin{-185, -90, -160, -360, -125, -360};
inline constexpr Axes jointMax{185, 135, 280, 360, 125, 360};

struct Robot {
    Axes joints{};
    std::optional<Axes> target;
    QVector3D origin;
    std::array<QMatrix4x4, 7> frames;
    void updateFrames();
    QMatrix4x4 meshTransform(int link) const;
    Axes basePose() const;
};
