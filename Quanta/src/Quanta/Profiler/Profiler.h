#pragma once

#if defined(QT_PROFILE)

#include <QUANTA_API.h>

#include <atomic>
#include <Quanta/Diagnostics/Assert.h>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace Quanta
{
	// ----- Timeline: every zone of the last steps, per thread -----

	// One timed zone on one thread: [start, end] in nanoseconds, nested 'depth' zones deep.
	struct ProfileZone
	{
		const char* name;   // A string literal: lives for the whole program
		int64_t start;
		int64_t end;
		uint16_t depth;
	};

	// The zones one thread recorded during a step. Worker threads only record "Work": when they run a task.
	struct ProfileLane
	{
		int thread;         // The thread's lane index: the same thread keeps the same index across steps
		std::vector<ProfileZone> zones;
	};

	// One recorded step. Lane 0 is the thread that ran the step.
	struct ProfileCapture
	{
		uint32_t stepIndex = 0;
		int64_t start = 0;
		int64_t end = 0;
		std::vector<ProfileLane> lanes;
	};

	// The calling thread's lane, registered on first use. In the DLL, so every module shares the same lanes.
	QUANTA_API int GetThreadLane();

	// Now, in nanoseconds.
	QUANTA_API int64_t ProfileNow();

	// A zone in progress: where it is in its lane, and which step it started in.
	struct ZoneHandle
	{
		int index = -1;
		uint32_t step = 0;
	};

	// Records every zone of the last steps, per thread, for the timeline view.
	// Each thread writes only its own lane. The lanes are read at the end of a step, when the workers are idle.
	// Only zones inside a step are recorded.
	class TimelineRecorder
	{
	public:
		static constexpr int kMaxLanes = 64;
		static constexpr int kHistory = 240;    // Steps kept

		// Starts a zone on the calling thread. Outside a step, nothing is recorded.
		ZoneHandle BeginZone(const char* name)
		{
			if (!recording.load(std::memory_order_acquire))
				return {};

			LiveLane& lane = lanes[GetThreadLane()];
			lane.zones.push_back({ name, ProfileNow(), 0, lane.depth++ });
			return { (int)lane.zones.size() - 1, stepIndex };
		}

		void EndZone(const ZoneHandle& zone)
		{
			// Not recorded, or the step ended before the zone did: its lane was already taken.
			if (zone.index < 0 || zone.step != stepIndex || !recording.load(std::memory_order_acquire))
				return;

			LiveLane& lane = lanes[GetThreadLane()];
			lane.zones[zone.index].end = ProfileNow();
			lane.depth--;
		}

		void BeginStep(int64_t now)
		{
			stepStart = now;
			mainLane = GetThreadLane();
			recording.store(true, std::memory_order_release);
		}

		// Moves this step's zones into the history. The workers must be idle.
		void EndStep(int64_t now)
		{
			recording.store(false, std::memory_order_release);

			newest = (newest + 1) % kHistory;
			if (count < kHistory)
				count++;

			ProfileCapture& capture = history[newest];
			capture.stepIndex = stepIndex;
			capture.start = stepStart;
			capture.end = now;
			capture.lanes.clear();

			// The step's own thread first, then every thread that did something.
			auto take = [&](int laneIndex)
				{
					LiveLane& lane = lanes[laneIndex];

					// A zone still open at the end of the step ends with it.
					for (ProfileZone& zone : lane.zones)
					{
						if (zone.end == 0)
							zone.end = now;
					}

					capture.lanes.push_back({ laneIndex, lane.zones });
					lane.zones.clear();
					lane.depth = 0;
				};

			take(mainLane);

			const int laneTotal = laneCount.load(std::memory_order_acquire);
			for (int i = 0; i < laneTotal; i++)
			{
				if (i != mainLane && alive[i].load(std::memory_order_acquire) && !lanes[i].zones.empty())
					take(i);
			}

			stepIndex++;
		}

		// How many steps are in the history.
		int GetCaptureCount() const { return count; }

		// 0 is the newest step, 1 the one before, and so on, up to GetCaptureCount() - 1.
		const ProfileCapture& GetCapture(int age) const { return history[(newest - age + kHistory) % kHistory]; }

		// Lanes [0, GetLaneCount()) have been used; check IsLaneAlive, since lanes of exited threads are freed for reuse.
		int GetLaneCount() const { return laneCount.load(std::memory_order_acquire); }

		// Whether the lane belongs to a thread that is still running.
		bool IsLaneAlive(int lane) const { return alive[lane].load(std::memory_order_acquire); }

		// For GetThreadLane only: a free lane of an exited thread, or a new one.
		int RegisterLane()
		{
			std::lock_guard<std::mutex> lock(laneMutex);

			const int used = laneCount.load(std::memory_order_relaxed);
			for (int i = 0; i < used; i++)
			{
				if (!alive[i].load(std::memory_order_relaxed))
				{
					alive[i].store(true, std::memory_order_release);
					return i;
				}
			}

			QT_ASSERT(used < kMaxLanes, "More threads than profiler lanes");
			alive[used].store(true, std::memory_order_release);
			laneCount.store(used + 1, std::memory_order_release);
			return used;
		}

		// For the thread's exit only: its lane is freed for the next new thread.
		void ReleaseLane(int lane)
		{
			std::lock_guard<std::mutex> lock(laneMutex);

			lanes[lane].zones.clear();
			lanes[lane].depth = 0;
			alive[lane].store(false, std::memory_order_release);
		}

	private:
		struct LiveLane
		{
			std::vector<ProfileZone> zones;
			uint16_t depth = 0;
		};

		LiveLane lanes[kMaxLanes];
		std::atomic<bool> alive[kMaxLanes] = {};
		std::atomic<int> laneCount{ 0 };
		std::mutex laneMutex;           // Registering and releasing lanes: rare, when threads start and exit
		std::atomic<bool> recording{ false };

		int64_t stepStart = 0;
		int mainLane = 0;
		uint32_t stepIndex = 0;

		ProfileCapture history[kHistory];
		int newest = -1;
		int count = 0;
	};

	// ----- Timers: averages per name -----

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

		// Every zone of the last steps, per thread. Read it between steps, from the thread that runs them.
		TimelineRecorder timeline;

		void BeginStep()
		{
			std::lock_guard<std::mutex> lock(mutex);

			// A step inside a step isn't supported: the outer one keeps going.
			if (inStep)
				return;

			inStep = true;
			stepStart = std::chrono::steady_clock::now();
			timeline.BeginStep(ProfileNow());
		}

		void EndStep()
		{
			const auto stepEnd = std::chrono::steady_clock::now();
			std::lock_guard<std::mutex> lock(mutex);

			if (!inStep)
				return;

			inStep = false;
			timeline.EndStep(ProfileNow());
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

	// Measures from its creation to the end of the enclosing scope: submits the time under its name, and records it on the timeline.
	struct ScopeTimer
	{
		const char* name;   // a string literal: lives for the whole program
		ZoneHandle zone;
		std::chrono::steady_clock::time_point start;

		explicit ScopeTimer(const char* name)
			: name(name), zone(GetProfiler().timeline.BeginZone(name)), start(std::chrono::steady_clock::now())
		{}

		~ScopeTimer()
		{
			const double time = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
			GetProfiler().timeline.EndZone(zone);
			GetProfiler().SubmitSample(name, time);
		}
	};

	// A zone on the timeline only: no averaged timer, so no lock. For worker threads.
	struct TimelineZone
	{
		ZoneHandle zone;

		explicit TimelineZone(const char* name) : zone(GetProfiler().timeline.BeginZone(name)) {}
		~TimelineZone() { GetProfiler().timeline.EndZone(zone); }
	};
}

#define QT_CONCAT_INNER(a, b) a##b
#define QT_CONCAT(a, b) QT_CONCAT_INNER(a, b)

// A timed zone: from here to the end of the enclosing scope. Averaged per name, and drawn on the timeline.
#define QT_PROFILE_SCOPE(name)    ::Quanta::ScopeTimer QT_CONCAT(qtScopeTimer, __LINE__)(name)
#define QT_PROFILE_FUNCTION()     QT_PROFILE_SCOPE(__FUNCTION__)

// A zone on the timeline only: cheap, no lock. For code that runs on worker threads.
#define QT_PROFILE_ZONE(name)     ::Quanta::TimelineZone QT_CONCAT(qtZone, __LINE__)(name)

// The physics step. Timers between these add up their calls and record one total per step.
// Every path out of the step must reach QT_STEP_END(), or the profiler stays in the step.
#define QT_STEP_START()           ::Quanta::GetProfiler().BeginStep()
#define QT_STEP_END()             ::Quanta::GetProfiler().EndStep()

#else

#define QT_PROFILE_SCOPE(name)
#define QT_PROFILE_FUNCTION()
#define QT_PROFILE_ZONE(name)
#define QT_STEP_START()
#define QT_STEP_END()

#endif
