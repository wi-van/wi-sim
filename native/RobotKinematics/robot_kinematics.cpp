#include "robot_kinematics.h"

#include <algorithm>
#include <exception>
#include <Eigen/Dense>
#include <cmath>
#include <cstring>


constexpr double Pi = 3.14159265358979323846;

constexpr double deg2rad(double deg) {
    return deg * Pi / 180.0;
}

constexpr double rad2deg(double rad) {
    return rad * 180.0 / Pi;
}


namespace
{
    void SetIdentity(double* matrix)
    {
        std::fill(matrix, matrix + 16, 0.0);
        matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.0;
    }
    }

    int __cdecl rk_api_version()
    {
        return 1;
    }

    int __cdecl rk_forward(const double* joint,
                           const DhParameter* dh,
                           const double* direction,
                           double* pose)
    {
        if (joint == nullptr || pose == nullptr)
            return RK_INVALID_ARGUMENT;

        try
        {
            // Keep deterministic identity output while the algorithm is unfinished.
            // Replace this loop with your forward kinematics implementation.
            using M44 = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;
            M44 T = M44::Identity();
            std::memcpy(pose, T.data(), sizeof(double) * 16);

            for (int link = 0; link < 6; ++link)
            {
                double sin_alpha = std::sin(deg2rad(dh[link].alpha));
                double cos_alpha = std::cos(deg2rad(dh[link].alpha));
                double sin_theta = link != 2 
                                 ? std::sin(deg2rad(dh[link].theta + direction[link] * joint[link]))
                                 : std::sin(deg2rad(dh[link].theta + direction[link] * joint[link] + direction[6] * joint[1]));
                double cos_theta = link != 2
                                 ? std::cos(deg2rad(dh[link].theta + direction[link] * joint[link]))
                                 : std::cos(deg2rad(dh[link].theta + direction[link] * joint[link] + direction[6] * joint[1]));

                M44 T_link;
                T_link << cos_theta, -sin_theta, 0.0, dh[link].a,
                    cos_alpha* sin_theta, cos_alpha* cos_theta, -sin_alpha, -dh[link].d * sin_alpha,
                    sin_alpha* sin_theta, sin_alpha* cos_theta, cos_alpha, dh[link].d* cos_alpha,
                    0.0, 0.0, 0.0, 1.0;

                T = T * T_link;
                std::memcpy(pose + (link + 1) * 16, T.data(), sizeof(double) * 16);
            }

            return RK_SUCCESS;
        }
        catch (...)
        {
            return RK_INTERNAL_ERROR;
        }
    }

    int __cdecl rk_inverse(const double* target16,
                           const double* seed6,
                           double* solution6)
    {
        if (target16 == nullptr || seed6 == nullptr || solution6 == nullptr)
            return RK_INVALID_ARGUMENT;

        try
        {
            // Preserve the seed as a safe output until inverse kinematics is added.
            std::copy(seed6, seed6 + 6, solution6);
            return RK_NOT_IMPLEMENTED;
        }
        catch (...)
        {
            return RK_INTERNAL_ERROR;
        }

}
