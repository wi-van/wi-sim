// Font_FTFontStub.cxx —— Font_FTFont 的 no-op 实现（本项目无文字渲染需求，跳过 freetype）。
// 仅实现被 AIS_TextLabel / PrsDim_Dimension 引用的成员，FindAndCreate 返回空句柄。
#include <Font_FTFont.hxx>

#include <Font_FTLibrary.hxx>
#include <Font_FontAspect.hxx>
#include <Font_StrictLevel.hxx>
#include <Font_Rect.hxx>
#include <Graphic3d_HorizontalTextAlignment.hxx>
#include <Graphic3d_VerticalTextAlignment.hxx>
#include <NCollection_String.hxx>

IMPLEMENT_STANDARD_RTTIEXT(Font_FTFont, Standard_Transient)

Font_FTFont::Font_FTFont(const Handle(Font_FTLibrary)& theFTLib) {}

Font_FTFont::~Font_FTFont() {}

Handle(Font_FTFont) Font_FTFont::FindAndCreate(const TCollection_AsciiString&,
                                               const Font_FontAspect,
                                               const Font_FTFontParams&,
                                               const Font_StrictLevel)
{
  return Handle(Font_FTFont)();
}

Font_Rect Font_FTFont::BoundingBox(const NCollection_String&,
                                   const Graphic3d_HorizontalTextAlignment,
                                   const Graphic3d_VerticalTextAlignment)
{
  return Font_Rect();
}

float Font_FTFont::AdvanceX(Standard_Utf32Char, Standard_Utf32Char) { return 0.0f; }

void Font_FTFont::Release() {}

float Font_FTFont::Ascender() const { return 0.0f; }

float Font_FTFont::Descender() const { return 0.0f; }

float Font_FTFont::LineSpacing() const { return 0.0f; }
