// OpenGl_TextStub.cxx —— OpenGl_Text 的 no-op 实现（本项目无文字渲染需求）。
// 原实现依赖 freetype（Font_FTFont），而 OCCT.WIN64 的 TKService 未编入 freetype；
// 因此以空实现替代，保证 TKOpenGl 模块可独立补编。
#include <OpenGl_Text.hxx>

#include <OpenGl_Aspects.hxx>
#include <OpenGl_Context.hxx>
#include <OpenGl_Workspace.hxx>
#include <Standard_OStream.hxx>

OpenGl_Text::OpenGl_Text() : myIs2d(false) {}

OpenGl_Text::OpenGl_Text(const Handle(Graphic3d_Text)& theTextParams)
    : myText(theTextParams), myIs2d(false) {}

OpenGl_Text::~OpenGl_Text() {}

void OpenGl_Text::Reset(const Handle(OpenGl_Context)& theCtx) {}

void OpenGl_Text::SetFontSize(const Handle(OpenGl_Context)& theContext,
                              const Standard_Integer theFontSize) {}

void OpenGl_Text::Render(const Handle(OpenGl_Workspace)& theWorkspace) const {}

void OpenGl_Text::Release(OpenGl_Context* theContext) {}

Standard_Size OpenGl_Text::EstimatedDataSize() const { return 0; }

void OpenGl_Text::UpdateDrawStats(Graphic3d_FrameStatsDataTmp& theStats,
                                  bool theIsDetailed) const {}

TCollection_AsciiString OpenGl_Text::FontKey(const OpenGl_Aspects&,
                                             Standard_Integer,
                                             unsigned int,
                                             Font_Hinting)
{
  return TCollection_AsciiString();
}

Handle(OpenGl_Font) OpenGl_Text::FindFont(const Handle(OpenGl_Context)&,
                                          const OpenGl_Aspects&,
                                          Standard_Integer,
                                          unsigned int,
                                          Font_Hinting,
                                          const TCollection_AsciiString&)
{
  return Handle(OpenGl_Font)();
}

void OpenGl_Text::StringSize(const Handle(OpenGl_Context)&,
                             const NCollection_String&,
                             const OpenGl_Aspects&,
                             const Standard_ShortReal,
                             const unsigned int,
                             const Font_Hinting,
                             Standard_ShortReal& theWidth,
                             Standard_ShortReal& theAscent,
                             Standard_ShortReal& theDescent)
{
  theWidth = theAscent = theDescent = 0.0f;
}

void OpenGl_Text::Render(const Handle(OpenGl_Context)&,
                         const OpenGl_Aspects&,
                         unsigned int,
                         Font_Hinting) const {}

void OpenGl_Text::DumpJson(Standard_OStream& theOStream, Standard_Integer theDepth) const {}

void OpenGl_Text::Init(const Handle(OpenGl_Context)&,
                       const Standard_Utf8Char*,
                       const OpenGl_Vec3&) {}

void OpenGl_Text::SetPosition(const OpenGl_Vec3&) {}

void OpenGl_Text::releaseVbos(OpenGl_Context*) {}
