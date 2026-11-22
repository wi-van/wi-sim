// RoboSimNative.cpp - native Open CASCADE (OCCT 7.8) scene rendering module.
// Classic OCCT usage: V3d_Viewer + WNT_Window + AIS_InteractiveContext + BRepPrimAPI.
//
// IMPORTANT (OCCT handle convention): every Standard_Transient-derived object
// (views, viewers, AIS objects, windows, drivers...) MUST be created directly
// into an opencascade::handle. Creating one into a raw pointer leaves the
// reference count at 0, so the first temporary handle deletes the object.
#define _USE_MATH_DEFINES
#include <windows.h>

#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <AIS_Triangulation.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <Aspect_Grid.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Quantity_Color.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_HArray1OfInteger.hxx>
#include <TopoDS_Compound.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>
#include <WNT_Window.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <algorithm>
#include <cstdint>
#include <fstream>
#include <vector>

#include "robo_sim.h"

namespace
{
// C# passes 4x4 row-major (System.Numerics row-vector matrix M: v' = v*M).
// gp_Trsf is column convention (p' = T*p); the two are transposes: T = M^T.
gp_Trsf TrsfFromRowMajor(const double* m)
{
  gp_Trsf t;
  t.SetValues(m[0], m[4], m[8],  m[12],
              m[1], m[5], m[9],  m[13],
              m[2], m[6], m[10], m[14]);
  return t;
}

// Rotation about origin aligning +X to dir.
gp_Trsf AlignXTo(const gp_Vec& dir)
{
  gp_Vec d = dir;
  if (d.SquareMagnitude() < 1e-12) return gp_Trsf();
  d.Normalize();
  double c = d.X();
  gp_Trsf t;
  if (c > 0.9999) return t;
  if (c < -0.9999)
  {
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), M_PI);
    return t;
  }
  gp_Vec axis = gp_Vec(1, 0, 0) ^ d;
  axis.Normalize();
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(axis)), std::acos(c));
  return t;
}

struct Scene
{
  opencascade::handle<V3d_Viewer> Viewer;
  opencascade::handle<V3d_View> View;
  opencascade::handle<WNT_Window> Window;
  opencascade::handle<AIS_InteractiveContext> Ctx;
  std::vector<opencascade::handle<AIS_InteractiveObject>> Shapes;
};

opencascade::handle<AIS_Shape> MakeAis(const TopoDS_Shape& shape,
                                       double r, double g, double b, Scene* s)
{
  opencascade::handle<AIS_Shape> ais = new AIS_Shape(shape);
  ais->SetColor(Quantity_Color(r, g, b, Quantity_TOC_RGB));
  s->Ctx->SetDisplayMode(ais, 1, false);
  s->Ctx->Display(ais, true);
  return ais;
}
} // namespace

RS_API unsigned long long rs_create(void* hwnd, int w, int h)
{
  try
  {
    auto s = new Scene;
    s->Window = new WNT_Window(reinterpret_cast<HWND>(hwnd));
    opencascade::handle<OpenGl_GraphicDriver> driver =
      new OpenGl_GraphicDriver(new Aspect_DisplayConnection());
    s->Viewer = new V3d_Viewer(driver);
    s->Viewer->SetDefaultLights();
    s->Viewer->SetLightOn();
    s->View = s->Viewer->CreateView();
    s->View->SetWindow(s->Window);
    s->Ctx = new AIS_InteractiveContext(s->Viewer);

    s->View->SetBackgroundColor(Quantity_Color(0.94, 0.96, 0.98, Quantity_TOC_RGB));
    // Note: TriedronDisplay 需要 freetype 字体（本项目以空桩替代），暂不启用。
    s->View->SetProj(V3d_XposYnegZpos);
    s->View->MustBeResized();
    s->View->Redraw();
    return reinterpret_cast<unsigned long long>(s);
  }
  catch (Standard_Failure const& ex)
  {
    FILE* f = nullptr;
    fopen_s(&f, "E:\\wi-sim\\shots\\rscreate.log", "a");
    if (f) { fprintf(f, "rs_create Standard_Failure: %s\n", ex.GetMessageString()); fclose(f); }
    return 0;
  }
  catch (...)
  {
    FILE* f = nullptr;
    fopen_s(&f, "E:\\wi-sim\\shots\\rscreate.log", "a");
    if (f) { fprintf(f, "rs_create unknown exception\n"); fclose(f); }
    return 0;
  }
}

RS_API void rs_resize(unsigned long long h, int w, int hh)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->MustBeResized();
  s->View->Redraw();
}

RS_API void rs_view_iso(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->SetProj(V3d_XposYnegZpos);
  s->View->FitAll();
  s->View->ZFitAll();
  if (s->Shapes.size() == 4) s->View->SetZoom(0.35);
}

RS_API void rs_view_top(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->SetProj(V3d_Zpos);
  s->View->FitAll();
  s->View->ZFitAll();
  if (s->Shapes.size() == 4) s->View->SetZoom(0.35);
}

RS_API void rs_fit_all(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->FitAll();
  s->View->ZFitAll();
  if (s->Shapes.size() == 4) s->View->SetZoom(0.35);
  s->View->Redraw();
}

RS_API void rs_camera_start_rotation(unsigned long long h, int x, int y)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (s) s->View->StartRotation(x, y);
}

RS_API void rs_camera_rotate(unsigned long long h, int x, int y)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->Rotation(x, y);
  s->View->Redraw();
}

RS_API void rs_camera_pan(unsigned long long h, int dx, int dy)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->View->Pan(dx, dy);
  s->View->Redraw();
}

RS_API void rs_camera_zoom(unsigned long long h, double factor)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || !std::isfinite(factor) || factor <= 0) return;
  const double scale = s->View->Camera()->Scale();
  s->View->Camera()->SetScale(std::clamp(scale / factor, 0.02, 1000.0));
  s->View->Redraw();
}

RS_API int rs_add_base(unsigned long long h, double cx, double cy, double cz,
                       double sx, double sy, double sz,
                       double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return -1;
  try
  {
    BRepPrimAPI_MakeBox box(gp_Pnt(cx - sx / 2, cy - sy / 2, cz - sz / 2),
                            gp_Pnt(cx + sx / 2, cy + sy / 2, cz + sz / 2));
    auto ais = MakeAis(box.Shape(), r, g, b, s);
    s->Shapes.push_back(ais);
    return static_cast<int>(s->Shapes.size()) - 1;
  }
  catch (...) { return -1; }
}

RS_API int rs_add_link(unsigned long long h,
                       double px, double py, double pz, double jointR,
                       double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return -1;
  try
  {
    BRep_Builder builder;
    TopoDS_Compound comp;
    builder.MakeCompound(comp);

    gp_Vec p1(px, py, pz);
    double len = p1.Magnitude();
    if (len < 1e-3)
    {
      BRepPrimAPI_MakeBox box(gp_Pnt(-0.09, -0.09, -0.09), gp_Pnt(0.09, 0.09, 0.09));
      builder.Add(comp, box.Shape());
    }
    else
    {
      BRepPrimAPI_MakeBox box(gp_Pnt(0.0, -0.075, -0.075), gp_Pnt(len + 0.08, 0.075, 0.075));
      BRepBuilderAPI_Transform xform(box.Shape(), AlignXTo(p1), true);
      builder.Add(comp, xform.Shape());
    }
    BRepPrimAPI_MakeSphere sph(gp_Pnt(0, 0, 0), jointR);
    builder.Add(comp, sph.Shape());

    auto ais = MakeAis(comp, r, g, b, s);
    s->Shapes.push_back(ais);
    return static_cast<int>(s->Shapes.size()) - 1;
  }
  catch (...) { return -1; }
}

RS_API int rs_add_obstacle(unsigned long long h, int kind,
                           const double* pose16, const double* size3,
                           double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return -1;
  try
  {
    TopoDS_Shape shape;
    if (kind == 1)
      shape = BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), size3[0]).Shape();
    else if (kind == 2)
      shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
                                       size3[0], size3[1]).Shape();
    else
      shape = BRepPrimAPI_MakeBox(gp_Pnt(-size3[0] / 2, -size3[1] / 2, -size3[2] / 2),
                                  gp_Pnt(+size3[0] / 2, +size3[1] / 2, +size3[2] / 2)).Shape();
    BRepBuilderAPI_Transform xform(shape, TrsfFromRowMajor(pose16), true);
    auto ais = MakeAis(xform.Shape(), r, g, b, s);
    s->Shapes.push_back(ais);
    return static_cast<int>(s->Shapes.size()) - 1;
  }
  catch (...) { return -1; }
}

RS_API int rs_add_stl(unsigned long long h, const char* path, const double* pose16,
                      double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || !path || !pose16) return -1;
  try
  {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) return -1;
    const auto length = file.tellg();
    if (length < 84) return -1;
    file.seekg(80);
    std::uint32_t count = 0;
    file.read(reinterpret_cast<char*>(&count), 4);
    if (!file || count == 0 || count > 1000000 ||
        static_cast<std::streamoff>(84) + static_cast<std::streamoff>(count) * 50 != length)
      return -1;
    opencascade::handle<Poly_Triangulation> mesh =
      new Poly_Triangulation(static_cast<int>(count) * 3, static_cast<int>(count), false);
    for (std::uint32_t i = 0; i < count; ++i)
    {
      float values[12];
      char attributes[2];
      file.read(reinterpret_cast<char*>(values), sizeof(values));
      file.read(attributes, sizeof(attributes));
      if (!file) return -1;
      for (int j = 0; j < 3; ++j)
        mesh->SetNode(static_cast<int>(i) * 3 + j + 1,
                      gp_Pnt(values[3 + j * 3], values[4 + j * 3], values[5 + j * 3]));
      mesh->SetTriangle(static_cast<int>(i) + 1,
                        Poly_Triangle(static_cast<int>(i) * 3 + 1,
                                      static_cast<int>(i) * 3 + 2,
                                      static_cast<int>(i) * 3 + 3));
    }
    opencascade::handle<AIS_Triangulation> ais = new AIS_Triangulation(mesh);
    auto channel = [](double value) -> std::uint32_t {
      return static_cast<std::uint32_t>(std::lround(std::fmax(0.0, std::fmin(1.0, value)) * 255.0));
    };
    const std::uint32_t packed = 0xff000000u | (channel(b) << 16) |
                                 (channel(g) << 8) | channel(r);
    opencascade::handle<TColStd_HArray1OfInteger> colors =
      new TColStd_HArray1OfInteger(1, static_cast<int>(count) * 3);
    for (int node = colors->Lower(); node <= colors->Upper(); ++node)
      colors->SetValue(node, static_cast<Standard_Integer>(packed));
    ais->SetColors(colors);
    ais->SetLocalTransformation(TrsfFromRowMajor(pose16));
    s->Ctx->Display(ais, false);
    s->Shapes.push_back(ais);
    return static_cast<int>(s->Shapes.size()) - 1;
  }
  catch (...) { return -1; }
}

RS_API void rs_set_link_transform(unsigned long long h, int id, const double* trsf16)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || id < 0 || id >= static_cast<int>(s->Shapes.size())) return;
  s->Shapes[id]->SetLocalTransformation(TrsfFromRowMajor(trsf16));
  s->Ctx->Redisplay(s->Shapes[id], false);
}

RS_API void rs_set_color(unsigned long long h, int id, double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || id < 0 || id >= static_cast<int>(s->Shapes.size())) return;
  s->Ctx->SetColor(s->Shapes[id], Quantity_Color(r, g, b, Quantity_TOC_RGB), false);
  s->Ctx->Redisplay(s->Shapes[id], false);
}

RS_API void rs_redraw(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  s->Ctx->UpdateCurrentViewer();
  s->View->Redraw();
}

RS_API int rs_dump(unsigned long long h, const char* path)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return 0;
  try
  {
    return s->View->Dump(path) ? 1 : 0;
  }
  catch (...)
  {
    return 0;
  }
}

RS_API void rs_delete(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s) return;
  try
  {
    s->Ctx->RemoveAll(false);
    s->View->Remove();
    s->Viewer->Remove();
  }
  catch (...) {}
  delete s;
}
