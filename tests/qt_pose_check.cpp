#include "robot.h"
#include <cmath>
#include <cstdio>

int main() {
    Robot robot;
    robot.origin = {-3.6f, 0, 0};
    // RoboDK SolveFK references in millimetres with identity tool and reference.
    auto check = [&](Axes joints, double x, double y, double z) {
        robot.joints = joints;
        robot.updateFrames();
        const auto pose = robot.basePose();
        std::printf("XYZ: %.3f %.3f %.3f mm\n", pose[0], pose[1], pose[2]);
        return std::abs(pose[0] - x) < .01 && std::abs(pose[1] - y) < .01 &&
               std::abs(pose[2] - z) < .01;
    };
    if (!check({}, 1341, 0, 1040))
        return 1;
    if (!check({30, -20, 40, 10, -25, 50}, 603.792275, 333.770153, 1646.986401))
        return 1;
    return 0;
}
