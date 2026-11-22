#include "robot_kinematics.h"

#include <algorithm>
#include <exception>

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

int __cdecl rk_forward(const double* q6, double* poses7x16)
{
    if (q6 == nullptr || poses7x16 == nullptr)
        return RK_INVALID_ARGUMENT;

    try
    {
        // Keep deterministic identity output while the algorithm is unfinished.
        // Replace this loop with your forward kinematics implementation.
        for (int link = 0; link < 7; ++link)
            SetIdentity(poses7x16 + link * 16);
        return RK_NOT_IMPLEMENTED;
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
