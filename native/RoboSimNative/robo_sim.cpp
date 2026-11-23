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
#include <Aspect_GradientFillMethod.hxx>
#include <Aspect_Grid.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Graphic3d_RenderingParams.hxx>
#include <Graphic3d_TypeOfShadingModel.hxx>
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
#include <array>
#include <cstdint>
#include <fstream>
#include <unordered_map>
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

// Rotation about origin aligning +Z to dir.
gp_Trsf AlignZTo(const gp_Vec& dir)
{
  gp_Vec d = dir;
  if (d.SquareMagnitude() < 1e-12) return gp_Trsf();
  d.Normalize();
  const double c = d.Z();
  gp_Trsf t;
  if (c > 0.9999) return t;
  if (c < -0.9999)
  {
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI);
    return t;
  }
  gp_Vec axis = gp_Vec(0, 0, 1) ^ d;
  axis.Normalize();
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(axis)), std::acos(c));
  return t;
}

struct Scene
{
  HWND Host = nullptr;
  WNDPROC PreviousWndProc = nullptr;
  int DragMode = 0; // 0 none, 1 rotate, 2 pan
  int LastX = 0;
  int LastY = 0;
  opencascade::handle<V3d_Viewer> Viewer;
  opencascade::handle<V3d_View> View;
  opencascade::handle<WNT_Window> Window;
  opencascade::handle<AIS_InteractiveContext> Ctx;
  std::vector<opencascade::handle<AIS_InteractiveObject>> Shapes;
};

constexpr wchar_t SceneProperty[] = L"RoboSim.Scene";

struct VertexKey
{
  std::int64_t X;
  std::int64_t Y;
  std::int64_t Z;

  bool operator==(const VertexKey& other) const
  {
    return X == other.X && Y == other.Y && Z == other.Z;
  }
};

struct VertexKeyHash
{
  std::size_t operator()(const VertexKey& value) const noexcept
  {
    std::size_t hash = std::hash<std::int64_t>{}(value.X);
    hash ^= std::hash<std::int64_t>{}(value.Y) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    hash ^= std::hash<std::int64_t>{}(value.Z) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    return hash;
  }
};

VertexKey MakeVertexKey(const gp_Pnt& point)
{
  // STL coordinates are stored as float. A micrometre-sized bucket is small
  // enough for robot meshes while reliably joining duplicated triangle corners.
  constexpr double scale = 1000000.0;
  return { static_cast<std::int64_t>(std::llround(point.X() * scale)),
           static_cast<std::int64_t>(std::llround(point.Y() * scale)),
           static_cast<std::int64_t>(std::llround(point.Z() * scale)) };
}

struct SmoothVertex
{
  gp_Pnt Point;
  gp_Vec NormalSum;
};

int MouseX(LPARAM value) { return static_cast<short>(LOWORD(value)); }
int MouseY(LPARAM value) { return static_cast<short>(HIWORD(value)); }

LRESULT CALLBACK RenderWindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
  auto* scene = reinterpret_cast<Scene*>(GetPropW(hwnd, SceneProperty));
  if (!scene || scene->View.IsNull())
    return DefWindowProcW(hwnd, message, wParam, lParam);

  const int x = MouseX(lParam);
  const int y = MouseY(lParam);
  switch (message)
  {
    case WM_LBUTTONDOWN:
      scene->DragMode = 1;
      scene->LastX = x; scene->LastY = y;
      SetFocus(hwnd); SetCapture(hwnd);
      scene->View->StartRotation(x, y);
      return 0;
    case WM_MBUTTONDOWN:
    case WM_RBUTTONDOWN:
      scene->DragMode = 2;
      scene->LastX = x; scene->LastY = y;
      SetFocus(hwnd); SetCapture(hwnd);
      return 0;
    case WM_MOUSEMOVE:
      if (scene->DragMode == 1)
      {
        scene->View->Rotation(x, y);
        scene->View->Redraw();
        return 0;
      }
      if (scene->DragMode == 2)
      {
        scene->View->Pan(x - scene->LastX, scene->LastY - y, 1.0, false);
        scene->LastX = x; scene->LastY = y;
        scene->View->Redraw();
        return 0;
      }
      break;
    case WM_LBUTTONUP:
      if (scene->DragMode == 1) { scene->DragMode = 0; ReleaseCapture(); return 0; }
      break;
    case WM_MBUTTONUP:
    case WM_RBUTTONUP:
      if (scene->DragMode == 2) { scene->DragMode = 0; ReleaseCapture(); return 0; }
      break;
    case WM_MOUSEWHEEL:
    {
      const int delta = GET_WHEEL_DELTA_WPARAM(wParam);
      if (delta != 0)
      {
        const double factor = std::pow(1.16, static_cast<double>(delta) / WHEEL_DELTA);
        const double scale = scene->View->Camera()->Scale();
        scene->View->Camera()->SetScale(std::clamp(scale / factor, 0.02, 1000.0));
        scene->View->Redraw();
      }
      return 0;
    }
    case WM_CAPTURECHANGED:
      scene->DragMode = 0;
      break;
  }
  return CallWindowProcW(scene->PreviousWndProc, hwnd, message, wParam, lParam);
}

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
    s->Host = reinterpret_cast<HWND>(hwnd);
    s->Window = new WNT_Window(reinterpret_cast<HWND>(hwnd));
    opencascade::handle<OpenGl_GraphicDriver> driver =
      new OpenGl_GraphicDriver(new Aspect_DisplayConnection());
    s->Viewer = new V3d_Viewer(driver);
    s->Viewer->SetDefaultLights();
    s->Viewer->SetLightOn();
    s->View = s->Viewer->CreateView();
    s->View->SetWindow(s->Window);
    s->Ctx = new AIS_InteractiveContext(s->Viewer);

    Graphic3d_RenderingParams& rendering = s->View->ChangeRenderingParams();
    rendering.NbMsaaSamples = 4;
    rendering.IsAntialiasingEnabled = Standard_True;
    rendering.ShadingModel = Graphic3d_TypeOfShadingModel_Phong;

    s->View->SetBgGradientColors(
      Quantity_Color(0.69, 0.76, 0.83, Quantity_TOC_RGB),
      Quantity_Color(0.92, 0.95, 0.97, Quantity_TOC_RGB),
      Aspect_GradientFillMethod_Vertical, false);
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

RS_API void rs_enable_mouse_navigation(unsigned long long h)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || !s->Host || s->PreviousWndProc) return;
  SetPropW(s->Host, SceneProperty, s);
  SetLastError(0);
  s->PreviousWndProc = reinterpret_cast<WNDPROC>(
    SetWindowLongPtrW(s->Host, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(RenderWindowProc)));
  if (!s->PreviousWndProc && GetLastError() != 0)
    RemovePropW(s->Host, SceneProperty);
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
  s->View->Pan(dx, dy, 1.0, false);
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

RS_API int rs_add_arrow(unsigned long long h, const double* direction3,
                        double length, double shaftRadius,
                        double r, double g, double b)
{
  auto* s = reinterpret_cast<Scene*>(h);
  if (!s || !direction3 || length <= 0 || shaftRadius <= 0) return -1;
  try
  {
    const double headLength = (std::min)(length * 0.28, shaftRadius * 6.0);
    const double shaftLength = length - headLength;
    const double headRadius = shaftRadius * 2.6;

    BRep_Builder builder;
    TopoDS_Compound arrow;
    builder.MakeCompound(arrow);
    builder.Add(arrow, BRepPrimAPI_MakeCylinder(
      gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), shaftRadius, shaftLength).Shape());
    builder.Add(arrow, BRepPrimAPI_MakeCone(
      gp_Ax2(gp_Pnt(0, 0, shaftLength), gp_Dir(0, 0, 1)),
      headRadius, 0.0, headLength).Shape());
    builder.Add(arrow, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), shaftRadius * 1.35).Shape());

    gp_Vec direction(direction3[0], direction3[1], direction3[2]);
    BRepBuilderAPI_Transform orient(arrow, AlignZTo(direction), true);
    auto ais = MakeAis(orient.Shape(), r, g, b, s);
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
    std::vector<SmoothVertex> vertices;
    vertices.reserve(static_cast<std::size_t>(count) * 2);
    std::vector<std::array<int, 3>> triangles;
    triangles.reserve(count);
    std::unordered_map<VertexKey, std::vector<int>, VertexKeyHash> positionNodes;
    positionNodes.reserve(static_cast<std::size_t>(count) * 2);

    // Vertices meeting at less than this angle share an averaged normal.
    // Larger angles remain crisp, which preserves machined edges and flanges.
    constexpr double smoothNormalDot = 0.6427876097; // cos(50 degrees)
    for (std::uint32_t i = 0; i < count; ++i)
    {
      float values[12];
      char attributes[2];
      file.read(reinterpret_cast<char*>(values), sizeof(values));
      file.read(attributes, sizeof(attributes));
      if (!file) return -1;

      const std::array<gp_Pnt, 3> points = {
        gp_Pnt(values[3], values[4], values[5]),
        gp_Pnt(values[6], values[7], values[8]),
        gp_Pnt(values[9], values[10], values[11])
      };
      gp_Vec faceNormal = gp_Vec(points[0], points[1]) ^ gp_Vec(points[0], points[2]);
      if (faceNormal.SquareMagnitude() < 1e-18)
      {
        faceNormal = gp_Vec(values[0], values[1], values[2]);
        if (faceNormal.SquareMagnitude() < 1e-18)
          faceNormal = gp_Vec(0.0, 0.0, 1.0);
      }
      const gp_Vec unitNormal = faceNormal.Normalized();

      std::array<int, 3> triangle{};
      for (int corner = 0; corner < 3; ++corner)
      {
        const VertexKey key = MakeVertexKey(points[corner]);
        auto& candidates = positionNodes[key];
        int vertexIndex = -1;
        for (const int candidateIndex : candidates)
        {
          gp_Vec candidateNormal = vertices[candidateIndex].NormalSum;
          if (candidateNormal.SquareMagnitude() > 1e-18)
          {
            candidateNormal.Normalize();
            if (candidateNormal.Dot(unitNormal) >= smoothNormalDot)
            {
              vertexIndex = candidateIndex;
              break;
            }
          }
        }
        if (vertexIndex < 0)
        {
          vertexIndex = static_cast<int>(vertices.size());
          vertices.push_back({ points[corner], gp_Vec(0.0, 0.0, 0.0) });
          candidates.push_back(vertexIndex);
        }
        // The unnormalised cross product weights the average by face area.
        vertices[vertexIndex].NormalSum += faceNormal;
        triangle[corner] = vertexIndex + 1;
      }
      triangles.push_back(triangle);
    }

    opencascade::handle<Poly_Triangulation> mesh =
      new Poly_Triangulation(static_cast<int>(vertices.size()),
                             static_cast<int>(triangles.size()), false, true);
    for (std::size_t i = 0; i < vertices.size(); ++i)
    {
      mesh->SetNode(static_cast<int>(i) + 1, vertices[i].Point);
      gp_Vec normal = vertices[i].NormalSum;
      if (normal.SquareMagnitude() < 1e-18)
        normal = gp_Vec(0.0, 0.0, 1.0);
      mesh->SetNormal(static_cast<int>(i) + 1, gp_Dir(normal));
    }
    for (std::size_t i = 0; i < triangles.size(); ++i)
      mesh->SetTriangle(static_cast<int>(i) + 1,
                        Poly_Triangle(triangles[i][0], triangles[i][1], triangles[i][2]));

    opencascade::handle<AIS_Triangulation> ais = new AIS_Triangulation(mesh);
    auto channel = [](double value) -> std::uint32_t {
      return static_cast<std::uint32_t>(std::lround(std::fmax(0.0, std::fmin(1.0, value)) * 255.0));
    };
    const std::uint32_t packed = 0xff000000u | (channel(b) << 16) |
                                 (channel(g) << 8) | channel(r);
    opencascade::handle<TColStd_HArray1OfInteger> colors =
      new TColStd_HArray1OfInteger(1, static_cast<int>(vertices.size()));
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
    if (s->Host && s->PreviousWndProc)
    {
      SetWindowLongPtrW(s->Host, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(s->PreviousWndProc));
      RemovePropW(s->Host, SceneProperty);
      s->PreviousWndProc = nullptr;
    }
    s->Ctx->RemoveAll(false);
    s->View->Remove();
    s->Viewer->Remove();
  }
  catch (...) {}
  delete s;
}
