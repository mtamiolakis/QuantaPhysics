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
	struct PerformanceTimer
	{
		double smoothing = 2.0 / 11.0;

		double currTime = 0.0;     
		double avgTime = 0.0;      
		bool hasSamples = false;   
		double maxTime = 0.0;      

		uint32_t lastCalls = 0;    

		double stepTime = 0.0;
		uint32_t stepCalls = 0;

		explicit PerformanceTimer(uint32_t averageWindow = 10)
			: smoothing(2.0 / ((double)averageWindow + 1.0))
		{}

		void SubmitTimeSample(double time, uint32_t calls = 1)
		{
			currTime = time;
			lastCalls = calls;

			if (time > maxTime)
				maxTime = time;

			if (!hasSamples)
			{
				avgTime = time;
				hasSamples = true;
			}
			else
			{
				avgTime += smoothing * (time - avgTime);
			}
		}

		double GetAvgTime() const { return avgTime; }

		// The last sample split over its calls; 0 if it had none.
		double GetTimePerCall() const { return lastCalls > 0 ? currTime / lastCalls : 0.0; }
	};

	// Between QT_STEP_START() and QT_STEP_END(), timers don't record each call: they add up their calls,
	// and at the end of the step each one records its total for the step (0 if it didn't run), with how many
	// calls made it up. Outside a step, timers record each call on its own, in a separate map.
	struct Profiler
	{
		// Each timer's average behaves like one over roughly this many recent samples.
		static constexpr uint32_t kAverageWindow = 20;

		// The whole step, from QT_STEP_START() to QT_STEP_END().
		PerformanceTimer step = PerformanceTimer(kAverageWindow);

		std::unordered_map<std::string, PerformanceTimer> stepTimers;   // timers that ran inside a step ("hot")
		std::unordered_map<std::string, PerformanceTimer> timers;       // timers that ran outside a step ("cold")

		std::mutex mutex;

		void BeginStep()
		{
			std::lock_guard<std::mutex> lock(mutex);

			// A step inside a step isn't supported: the outer one keeps going.
			if (inStep)
				return;

			inStep = true;
			stepStart = std::chrono::steady_clock::now();
		}

		void EndStep()
		{
			const auto stepEnd = std::chrono::steady_clock::now();
			std::lock_guard<std::mutex> lock(mutex);

			if (!inStep)
				return;

			inStep = false;
			step.SubmitTimeSample(std::chrono::duration<double, std::milli>(stepEnd - stepStart).count());

			// Every timer that has ever run in a step records this step: its total, or 0 if it didn't run.
			for (auto& [name, timer] : stepTimers)
			{
				timer.SubmitTimeSample(timer.stepTime, timer.stepCalls);
				timer.stepTime = 0.0;
				timer.stepCalls = 0;
			}
		}

		void SubmitSample(const char* sampleName, double timeSample)
		{
			std::lock_guard<std::mutex> lock(mutex);

			if (inStep)
			{
				// Gathered until the step ends.
				PerformanceTimer& timer = stepTimers.try_emplace(sampleName, kAverageWindow).first->second;
				timer.stepTime += timeSample;
				timer.stepCalls++;
			}
			else
			{
				timers.try_emplace(sampleName, kAverageWindow).first->second.SubmitTimeSample(timeSample);
			}
		}

	private:
		bool inStep = false;
		std::chrono::steady_clock::time_point stepStart;
	};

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
#define QT_PROFILE_FUNCTION()     QT_PROFILE_SCOPE(__FUNCTION__)

// The physics step. Timers between these add up their calls and record one total per step.
// Every path out of the step must reach QT_STEP_END(), or the profiler stays in the step.
#define QT_STEP_START()           ::Quanta::GetProfiler().BeginStep()
#define QT_STEP_END()             ::Quanta::GetProfiler().EndStep()

#else

#define QT_PROFILE_SCOPE(name)
#define QT_PROFILE_FUNCTION()
#define QT_STEP_START()
#define QT_STEP_END()

#endif
