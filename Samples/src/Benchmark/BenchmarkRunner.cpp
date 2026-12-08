#include "BenchmarkRunner.h"

#include <Demo/Demo.h>
#include <Demo/DemoRegistry.h>

#if defined(QT_PROFILE)
#include <Quanta/Profiler/Profiler.h>
#endif

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>

namespace QuantaRenderer
{
	namespace
	{
		const char* kBenchmarkCategory = "Benchmark";
		const char* kResultsFolder = "Benchmarks";

		const char* BuildConfiguration()
		{
#if defined(QT_PROFILE)
			return "Profile";
#elif defined(QT_RELEASE)
			return "Release";
#elif defined(QT_DEBUG)
			return "Debug";
#else
			return "Unknown";
#endif
		}

		// The value below which the given share of the sorted samples lies.
		double Percentile(const std::vector<double>& sorted, double share)
		{
			if (sorted.empty())
				return 0.0;

			const size_t index = std::min(sorted.size() - 1, (size_t)std::ceil(share * (double)sorted.size()) - (share > 0.0 ? 1 : 0));
			return sorted[index];
		}

		// Letters and digits only, for a file name.
		std::string FileSafe(const std::string& text)
		{
			std::string safe;
			for (const char c : text)
				safe += (std::isalnum((unsigned char)c) || c == '-') ? c : '_';
			return safe;
		}

		// A CSV field: quoted, with quotes doubled.
		std::string Quoted(const std::string& text)
		{
			std::string quoted = "\"";
			for (const char c : text)
			{
				if (c == '"')
					quoted += '"';
				quoted += c;
			}
			return quoted + "\"";
		}

		std::string Timestamp(const char* format)
		{
			const std::time_t now = std::time(nullptr);
			std::tm local = {};
			localtime_s(&local, &now);

			char buffer[64];
			std::strftime(buffer, sizeof(buffer), format, &local);
			return buffer;
		}
	}

	void BenchmarkRunner::Start(const std::string& runLabel, int demoToRestore, float dt)
	{
		scenes.clear();
		results.clear();

		int count = 0;
		const Demos::DemoInfo* demos = Demos::GetDemos(count);
		for (int i = 0; i < count; i++)
		{
			if (std::strcmp(demos[i].category, kBenchmarkCategory) == 0)
				scenes.push_back(i);
		}

		if (scenes.empty())
		{
			lastResult = "No demos in the \"Benchmark\" category.";
			return;
		}

		label = runLabel;
		fixedDt = std::max(dt, 0.001f);
		settleSteps = (int)std::lround(kSettleSeconds / fixedDt);
		stepsPerScene = (int)std::lround(kSimulatedSeconds / fixedDt);
		restoreIndex = demoToRestore;
		pendingRestore = -1;
		sceneCursor = 0;
		state = State::Load;
	}

	void BenchmarkRunner::Cancel()
	{
		if (!IsRunning())
			return;

		state = State::Idle;
		pendingRestore = restoreIndex;
		lastResult = "Cancelled.";
	}

	int BenchmarkRunner::TakeDemoToLoad()
	{
		if (state != State::Load)
			return -1;

		return scenes[sceneCursor];
	}

	void BenchmarkRunner::OnDemoLoaded(Demos::Demo& demo, Quanta::PhysicsWorld* world)
	{
		// The benchmark scenes start themselves, but never rely on it.
		demo.SetSimulating(true);

		// Measure the scene's full work: with sleeping, settled bodies would drop out and the result would depend on
		// when they happened to fall asleep. The world is the demo's own, so this ends with the demo.
		if (world != nullptr)
		{
			Quanta::PhysicsWorldOptions options = world->GetWorldOptions();
			options.enableSleeping = false;
			world->SetWorldOptions(options);
		}

		stepsDone = 0;
		stepTimes.clear();
		stepTimes.reserve(stepsPerScene);
		contactSum = 0.0;
		maxContacts = 0;
		colourSum = colouredItemSum = serialItemSum = largestColourSum = 0.0;
		maxColours = 0;
		rigidbodyCount = softbodyCount = particleCount = jointCount = 0;
		stageSums.clear();

		substeps = world != nullptr ? world->GetWorldOptions().solverSubsteps : 0;
		// The pool runs at least one worker (the calling thread).
		workers = world != nullptr ? (world->GetConfiguration().workerCount > 1 ? world->GetConfiguration().workerCount : 1) : 0;

		state = State::Run;
	}

	void BenchmarkRunner::Step(Demos::Demo& demo, Quanta::PhysicsWorld* world)
	{
		if (state != State::Run)
			return;

		// The demo's fixed update: the physics step, plus whatever the scene does each step (e.g. spawning).
		const auto start = std::chrono::steady_clock::now();
		demo.FixedUpdate();
		const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

		stepsDone++;

		// Settling: spawning, first impacts, caches. Run, but not measured.
		if (stepsDone > settleSteps)
		{
			stepTimes.push_back(ms);

			if (world != nullptr)
			{
				const int contacts = world->GetContactCacheStats().contacts;
				contactSum += contacts;
				maxContacts = std::max(maxContacts, contacts);

				// The colours of the step's last build.
				const Quanta::SolverColourStats& graph = world->GetSolverColourStats();
				colourSum += graph.colours;
				colouredItemSum += (double)graph.items;
				serialItemSum += (double)graph.serialItems;
				largestColourSum += (double)graph.largestColour;
				maxColours = std::max(maxColours, graph.colours);

				// Scenes may still change while measured (spawning), so keep the last step's counts.
				rigidbodyCount = world->GetRigidbodyCount();
				softbodyCount = world->GetSoftbodyCount();
				jointCount = world->GetJointCount();

				particleCount = 0;
				world->ForEachSoftbody([&](Quanta::SoftbodyHandle h)
					{
						particleCount += world->GetSoftbodyRef(h).GetParticleCount();
					});
			}

#if defined(QT_PROFILE)
			// Every timer inside the step: its total in the step that just ended.
			Quanta::Profiler& profiler = Quanta::GetProfiler();
			std::lock_guard<std::mutex> lock(profiler.mutex);

			for (const auto& [name, timer] : profiler.stepTimers)
			{
				auto it = std::find_if(stageSums.begin(), stageSums.end(), [&](const auto& stage) { return stage.first == name; });
				if (it == stageSums.end())
					stageSums.emplace_back(name, timer.currTime);
				else
					it->second += timer.currTime;
			}
#endif
		}

		if (stepsDone >= settleSteps + stepsPerScene)
			FinishScene();
	}

	void BenchmarkRunner::FinishScene()
	{
		int count = 0;
		const Demos::DemoInfo* demos = Demos::GetDemos(count);

		SceneResult result;
		result.name = demos[scenes[sceneCursor]].name;
		result.substeps = substeps;
		result.workers = workers;

		const size_t n = stepTimes.size();
		if (n > 0)
		{
			std::vector<double> sorted = stepTimes;
			std::sort(sorted.begin(), sorted.end());

			double sum = 0.0;
			for (const double t : sorted)
				sum += t;

			const double average = sum / (double)n;

			double variance = 0.0;
			for (const double t : sorted)
				variance += (t - average) * (t - average);

			result.averageMs = average;
			result.minMs = sorted.front();
			result.maxMs = sorted.back();
			result.medianMs = Percentile(sorted, 0.5);
			result.p95Ms = Percentile(sorted, 0.95);
			result.p99Ms = Percentile(sorted, 0.99);
			result.stdDevMs = std::sqrt(variance / (double)n);
			result.totalMs = sum;
			result.averageContacts = contactSum / (double)n;
			result.maxContacts = maxContacts;

			result.rigidbodies = rigidbodyCount;
			result.softbodies = softbodyCount;
			result.particles = particleCount;
			result.joints = jointCount;

			result.averageColours = colourSum / (double)n;
			result.averageColouredItems = colouredItemSum / (double)n;
			result.averageSerialItems = serialItemSum / (double)n;
			result.averageLargestColour = largestColourSum / (double)n;
			result.maxColours = maxColours;

			for (const auto& [name, total] : stageSums)
				result.stages.emplace_back(name, total / (double)n);

			std::sort(result.stages.begin(), result.stages.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
		}

		results.push_back(std::move(result));

		sceneCursor++;
		if (sceneCursor < (int)scenes.size())
			state = State::Load;
		else
			FinishRun();
	}

	void BenchmarkRunner::FinishRun()
	{
		state = State::Idle;
		pendingRestore = restoreIndex;

		std::string path;
		lastResult = WriteCsv(path) ? path : "Couldn't write the results to " + path;
	}

	int BenchmarkRunner::TakeDemoToRestore()
	{
		const int index = pendingRestore;
		pendingRestore = -1;
		return index;
	}

	std::string BenchmarkRunner::GetStatus() const
	{
		if (state == State::Idle || scenes.empty())
			return "";

		int count = 0;
		const Demos::DemoInfo* demos = Demos::GetDemos(count);

		const int total = settleSteps + stepsPerScene;
		const int percent = state == State::Run ? (100 * stepsDone) / std::max(total, 1) : 0;
		const char* phase = state == State::Run && stepsDone <= settleSteps ? "settling" : "measuring";

		char status[160];
		snprintf(status, sizeof(status), "Benchmark %d/%d: %s %d%% (%s)", sceneCursor + 1, (int)scenes.size(), demos[scenes[sceneCursor]].name, percent, phase);
		return status;
	}

	bool BenchmarkRunner::WriteCsv(std::string& path) const
	{
		std::error_code error;
		std::filesystem::create_directories(kResultsFolder, error);

		std::string name = "benchmark_" + Timestamp("%Y%m%d_%H%M%S");
		if (!label.empty())
			name += "_" + FileSafe(label);

		const std::filesystem::path file = std::filesystem::absolute(std::filesystem::path(kResultsFolder) / (name + ".csv"));
		path = file.string();

		std::ofstream out(file);
		if (!out)
			return false;

		const std::string date = Timestamp("%Y-%m-%d %H:%M:%S");

		// One row per scene. The step times are per fixed step, in ms.
		out << "label,date,configuration,scene,settle_steps,steps,fixed_dt_ms,substeps,workers,"
			"avg_ms,min_ms,max_ms,median_ms,p95_ms,p99_ms,stddev_ms,total_ms,avg_contacts,max_contacts\n";

		char row[512];
		for (const SceneResult& r : results)
		{
			snprintf(row, sizeof(row), ",%d,%d,%.3f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.1f,%d\n",
				settleSteps, stepsPerScene, 1000.0 * fixedDt, r.substeps, r.workers,
				r.averageMs, r.minMs, r.maxMs, r.medianMs, r.p95Ms, r.p99Ms, r.stdDevMs, r.totalMs, r.averageContacts, r.maxContacts);

			out << Quoted(label) << ',' << Quoted(date) << ',' << BuildConfiguration() << ',' << Quoted(r.name) << row;
		}

		// What each scene holds, and how its rigid joints and contacts were coloured. Items: every coloured joint and contact, serial included.
		out << "\nlabel,scene,rigidbodies,softbodies,particles,joints,"
			"avg_colours,max_colours,avg_items,avg_serial_items,serial_share,avg_largest_colour\n";

		for (const SceneResult& r : results)
		{
			const double serialShare = r.averageColouredItems > 0.0 ? r.averageSerialItems / r.averageColouredItems : 0.0;

			snprintf(row, sizeof(row), ",%d,%d,%d,%d,%.2f,%d,%.1f,%.1f,%.4f,%.1f\n",
				r.rigidbodies, r.softbodies, r.particles, r.joints,
				r.averageColours, r.maxColours, r.averageColouredItems, r.averageSerialItems, serialShare, r.averageLargestColour);

			out << Quoted(label) << ',' << Quoted(r.name) << row;
		}

		// Profile builds: where each scene's step time goes, slowest stage first.
		bool hasStages = false;
		for (const SceneResult& r : results)
			hasStages |= !r.stages.empty();

		if (hasStages)
		{
			out << "\nlabel,scene,stage,avg_ms_per_step\n";
			for (const SceneResult& r : results)
			{
				for (const auto& [stage, ms] : r.stages)
				{
					snprintf(row, sizeof(row), ",%.4f\n", ms);
					out << Quoted(label) << ',' << Quoted(r.name) << ',' << Quoted(stage) << row;
				}
			}
		}

		return (bool)out;
	}
}
