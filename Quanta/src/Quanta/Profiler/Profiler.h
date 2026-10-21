#pragma once

#if defined(QT_PROFILE)

#include <QUANTA_API.h>

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>

namespace Quanta
{
	// Time samples for one name: the last one, the maximum, and a moving average.
	struct PerformanceTimer
	{
		// Weight of each new sample in the average. 2 / (N + 1) behaves like an average over the last N samples.
		double smoothing = 2.0 / 11.0;

		double currTime = 0.0;      // the last sample
		double avgTime = 0.0;       // exponential moving average: recent samples count most, old ones fade out
		bool hasSamples = false;    // the first sample starts the average, instead of pulling it up from 0
		double maxTime = 0.0;       // since start-up

		explicit PerformanceTimer(uint32_t averageWindow = 10)
			: smoothing(2.0 / ((double)averageWindow + 1.0))
		{}

		void SubmitTimeSample(double time)
		{
			currTime = time;
			if (time > maxTime)
				maxTime = time;

			if (!hasSamples)
			{
				avgTime = time;
				hasSamples = true;
			}
			else
			{
				// Moves the average a fraction of the way towards the new sample.
				avgTime += smoothing * (time - avgTime);
			}
		}

		double GetAvgTime() const { return avgTime; }
	};

	// One mutex for the whole profiler: it guards the map and every timer in it.
	struct Profiler
	{
		// Each timer's average behaves like one over roughly this many recent samples.
		static constexpr uint32_t kAverageWindow = 10;

		std::unordered_map<std::string, PerformanceTimer> timers;
		std::mutex mutex;

		void SubmitSample(const char* sampleName, double timeSample)
		{
			std::lock_guard<std::mutex> lock(mutex);
			timers.try_emplace(sampleName, kAverageWindow).first->second.SubmitTimeSample(timeSample);
		}
	};

	// The one profiler, inside Quanta.dll (defined in Profiler.cpp), so the renderer sees the same data.
	QUANTA_API Profiler& GetProfiler();

	// Measures from its creation to the end of the enclosing scope, and submits the time under its name.
	struct ScopeTimer
	{
		const char* name;   // a string literal: lives for the whole program
		std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();

		explicit ScopeTimer(const char* name) : name(name) {}

		~ScopeTimer()
		{
			GetProfiler().SubmitSample(name, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
		}
	};
}

#define QT_CONCAT_INNER(a, b) a##b
#define QT_CONCAT(a, b) QT_CONCAT_INNER(a, b)

// A timed zone: from here to the end of the enclosing scope. Named, so it lives until then.
#define QT_PROFILE_SCOPE(name)    ::Quanta::ScopeTimer QT_CONCAT(qtScopeTimer, __LINE__)(name)
//#define QT_PROFILE_FUNCTION()     QT_PROFILE_SCOPE(__FUNCTION__)

#else

#define QT_PROFILE_SCOPE(name)
#define QT_PROFILE_FUNCTION()

#endif