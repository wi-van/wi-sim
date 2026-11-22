// StdPrs_FontStub.cxx —— StdPrs_BRepFont / StdPrs_BRepTextBuilder 的 no-op 实现。
// 本项目无文字渲染需求，跳过 3D 文字的字体三角化。
#include <StdPrs_BRepFont.hxx>
#include <StdPrs_BRepTextBuilder.hxx>

#include <Font_FontAspect.hxx>
#include <Font_StrictLevel.hxx>
#include <Graphic3d_HorizontalTextAlignment.hxx>
#include <Graphic3d_VerticalTextAlignment.hxx>
#include <NCollection_String.hxx>
#include <TopoDS_Compound.hxx>

IMPLEMENT_STANDARD_RTTIEXT(StdPrs_BRepFont, Standard_Transient)

StdPrs_BRepFont::StdPrs_BRepFont() {}

StdPrs_BRepFont::StdPrs_BRepFont(const NCollection_String& theFontPath,
                                 const Standard_Real theSize,
                                 const Standard_Integer theFaceId) {}

StdPrs_BRepFont::StdPrs_BRepFont(const NCollection_String& theFontName,
                                 const Font_FontAspect theFontAspect,
                                 const Standard_Real theSize,
                                 const Font_StrictLevel theStrictLevel) {}

bool StdPrs_BRepFont::FindAndInit(const TCollection_AsciiString& theFontName,
                                  const Font_FontAspect theFontAspect,
                                  const Standard_Real theSize,
                                  const Font_StrictLevel theStrictLevel)
{
  return false;
}

void StdPrs_BRepFont::Release() {}

TopoDS_Shape StdPrs_BRepTextBuilder::Perform(StdPrs_BRepFont& theFont,
                                             const NCollection_String& theString,
                                             const gp_Ax3& thePenLoc,
                                             const Graphic3d_HorizontalTextAlignment theHAlign,
                                             const Graphic3d_VerticalTextAlignment theVAlign)
{
  return TopoDS_Compound();
}

TopoDS_Shape StdPrs_BRepTextBuilder::Perform(StdPrs_BRepFont& theFont,
                                             const Handle(Font_TextFormatter)& theFormatter,
                                             const gp_Ax3& thePenLoc)
{
  return TopoDS_Compound();
}
