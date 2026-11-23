// RoboSimNative.h - C API of the native OCCT rendering module.
#pragma once

#ifdef ROBO_SIM_NATIVE_EXPORTS
#define RS_API extern "C" __declspec(dllexport)
#else
#define RS_API extern "C" __declspec(dllimport)
#endif

/// 创建场景（hwnd：子窗口句柄；w/h：像素尺寸）。返回场景句柄，失败返回 0。
RS_API unsigned long long rs_create(void* hwnd, int w, int h);

/// 窗口尺寸变化时调用。
RS_API void rs_resize(unsigned long long h, int w, int hh);

/// Install native mouse handling on the hosted render window.
RS_API void rs_enable_mouse_navigation(unsigned long long h);

/// 等轴测视图 / 俯视图 / 适合全部。
RS_API void rs_view_iso(unsigned long long h);
RS_API void rs_view_top(unsigned long long h);
RS_API void rs_fit_all(unsigned long long h);

/// Mouse camera controls in physical client pixels. Zoom factor > 1 moves closer.
RS_API void rs_camera_start_rotation(unsigned long long h, int x, int y);
RS_API void rs_camera_rotate(unsigned long long h, int x, int y);
RS_API void rs_camera_pan(unsigned long long h, int dx, int dy);
RS_API void rs_camera_zoom(unsigned long long h, double factor);

/// 添加底座盒体（中心 + 尺寸 + RGB），返回形状 id。
RS_API int rs_add_base(unsigned long long h, double cx, double cy, double cz,
                       double sx, double sy, double sz,
                       double r, double g, double b);

/// 添加连杆：从原点沿 (px,py,pz) 的梁 + 原点处关节球，返回形状 id。
RS_API int rs_add_link(unsigned long long h,
                       double px, double py, double pz, double jointR,
                       double r, double g, double b);

/// 添加障碍物：kind 0=Box 1=Sphere 2=Cylinder；pose16=行主序4x4；size3 依 kind。
RS_API int rs_add_obstacle(unsigned long long h, int kind,
                           const double* pose16, const double* size3,
                           double r, double g, double b);

/// Add a colored arrow at the local origin, pointing along direction xyz.
RS_API int rs_add_arrow(unsigned long long h, const double* direction3,
                        double length, double shaftRadius,
                        double r, double g, double b);

/// Load a binary STL mesh and place it with a row-major transform.
RS_API int rs_add_stl(unsigned long long h, const char* path, const double* pose16,
                      double r, double g, double b);

/// 设置形状的局部变换（行主序 4x4）。
RS_API void rs_set_link_transform(unsigned long long h, int id, const double* trsf16);

/// 设置形状颜色。
RS_API void rs_set_color(unsigned long long h, int id, double r, double g, double b);

/// 重绘。
RS_API void rs_redraw(unsigned long long h);

/// 离屏截图到 PNG，成功返回 1。
RS_API int rs_dump(unsigned long long h, const char* path);

/// 销毁场景。
RS_API void rs_delete(unsigned long long h);
