#pragma once

#ifdef ROBOT_KINEMATICS_EXPORTS
#define RK_API extern "C" __declspec(dllexport)
#else
#define RK_API extern "C" __declspec(dllimport)
#endif

// Stable C ABI for desktop clients. FK angles are degrees, lengths are metres.
// Matrices are row-major 4x4 transforms relative to the robot base.
enum RkResult
{
    RK_SUCCESS = 0,
    RK_NOT_IMPLEMENTED = 1,
    RK_INVALID_ARGUMENT = 2,
    RK_NO_SOLUTION = 3,
    RK_JOINT_LIMIT = 4,
    RK_NOT_CONVERGED = 5,
    RK_INTERNAL_ERROR = 100
};

typedef struct {
    double a;
    double alpha;
    double d;
    double theta;
} DhParameter;

RK_API int __cdecl rk_api_version();

// q6: six joint angles. poses7x16: base and J1..J6 absolute poses.
RK_API int __cdecl rk_forward(const double* joint, 
                              const DhParameter* dh, 
                              const double* direction, 
                              double* pose);

// target16: flange target pose. seed6 selects the preferred nearby solution.
RK_API int __cdecl rk_inverse(const double* target16,
                              const double* seed6,
                              double* solution6);
