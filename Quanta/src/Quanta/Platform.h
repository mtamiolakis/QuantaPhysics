#if defined(_M_X64) || defined(__x86_64__)
	#include <immintrin.h>
	#define QT_CPU_PAUSE() _mm_pause()
#elif defined(_M_ARM64)
	#include <intrin.h>
	#define QT_CPU_PAUSE() __yield()
#elif defined(__aarch64__)
	#define QT_CPU_PAUSE() __asm__ __volatile__("yield")
#else
	#define QT_CPU_PAUSE() ((void)0)
#endif