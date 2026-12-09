#include "robot.h"
#include "robot_kinematics.h"
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <stdexcept>

void Robot::updateFrames() {
    static constexpr DhParameter dh[] = {{0, 0, .570, 0}, {.150, -90, 0, -90},
                                         {.870, 0, 0, 0}, {.170, -90, 1.016, 0},
                                         {0, 90, 0, 0},   {0, -90, .175, 0}};
    static constexpr double directions[] = {1, 1, -1, -1, -1, -1, -1};
    double output[7 * 16];
    if (rk_forward(joints.data(), dh, directions, output) != RK_SUCCESS)
        throw std::runtime_error("rk_forward failed");
    for (int i = 0; i < 7; ++i)
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
                frames[i](row, col) = float(output[i * 16 + 4 * row + col]);
}

QMatrix4x4 Robot::meshTransform(int link) const {
    QMatrix4x4 correction;
    if (link == 1)
        correction.translate(0, 0, -.005f);
    if (link == 2 || link == 3 || link == 5)
        correction = QMatrix4x4(0, 0, 1, -.005f, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1);
    if (link == 4 || link == 6)
        correction = QMatrix4x4(0, 0, 1, -.005f, 0, -1, 0, 0, 1, 0, 0, link == 4 ? -1.016f : -.175f,
                                0, 0, 0, 1);
    QMatrix4x4 placement;
    placement.translate(origin);
    return placement * frames[link] * correction;
}

Axes Robot::basePose() const {
    const auto &m = frames.back();
    const double pitch = std::asin(std::clamp(-double(m(2, 0)), -1., 1.));
    const bool singular = std::abs(std::cos(pitch)) < 1e-6;
    const double roll = singular ? 0. : std::atan2(m(2, 1), m(2, 2));
    const double yaw = singular ? std::atan2(-m(0, 1), m(1, 1)) : std::atan2(m(1, 0), m(0, 0));
    // Public FANUC Base is 570 mm above the DH mounting origin.
    return {1000. * m(0, 3),         1000. * m(1, 3),          1000. * m(2, 3) - 570.,
            qRadiansToDegrees(roll), qRadiansToDegrees(pitch), qRadiansToDegrees(yaw)};
}
