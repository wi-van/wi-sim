// Media_TimerStub.cxx —— Media_Timer 的 no-op 实现（无 ffmpeg，动画计时器不可用）。
#include <Media_Timer.hxx>

IMPLEMENT_STANDARD_RTTIEXT(Media_Timer, Standard_Transient)

void Media_Timer::SetPlaybackSpeed(const Standard_Real theSpeed) {}

void Media_Timer::Pause() {}

void Media_Timer::Stop() {}

void Media_Timer::Seek(const Standard_Real theTime) {}
