#pragma once

// Quanta/Profiling/Profiler.h
#pragma once

#if defined(QT_PROFILE)
#include <tracy/Tracy.hpp>

// A timed zone: from here to the end of the enclosing scope.
#define QT_PROFILE_SCOPE(name)   ZoneScopedN(name)
#define QT_PROFILE_FUNCTION()    ZoneScoped
// Marks the end of a frame (call once per TimeStep), for Tracy's per-frame view.
#define QT_PROFILE_FRAME(name)   FrameMarkNamed(name)

#define QT_PROFILE_MESSAGE(text)  TracyMessageL(text)

#else
#define QT_PROFILE_SCOPE(name)
#define QT_PROFILE_FUNCTION()
#define QT_PROFILE_FRAME(name)
#define QT_PROFILE_MESSAGE(text)
#endif