#pragma once

// Only in builds with the engine's profiler (the Profile configuration).
#if defined(QT_PROFILE)

#include "Panel.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace QuantaRenderer::UI
{
	// Performance from the engine's profiler:
	// - the whole step, against the fixed time step, with a history graph;
	// - the timers inside the step ("hot"): their total per step, how it splits the step, and how many calls;
	// - the timers outside any step ("cold"), e.g. queries between steps: per call.
	class ProfilerPanel : public Panel
	{
	public:
		ProfilerPanel()
			: Panel("Profiler", true)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;

	private:
		// Graphs show this many of the most recent samples.
		static constexpr int kHistorySize = 240;

		// One timer's values, copied out of the profiler under its lock.
		struct Entry
		{
			std::string name;
			double last;        // inside a step: the total over the last step; outside: one call
			double average;
			double max;
			unsigned calls;     // calls that made up 'last'
			bool hasSamples;    // false until the timer has recorded anything
		};

		// Everything the panel shows, copied at once so it's consistent.
		struct Snapshot
		{
			Entry step;
			std::vector<Entry> hot;    // slowest first
			std::vector<Entry> cold;   // slowest first
		};

		// The recent samples of one timer, as a ring buffer.
		struct History
		{
			std::vector<float> values = std::vector<float>(kHistorySize, 0.0f);
			int next = 0;               // where the next sample goes; also the oldest sample once full
			double lastSample = -1.0;   // the value seen last frame, to notice new samples

			void Push(float value);
			float Max() const;
		};

		History stepHistory;
		std::unordered_map<std::string, History> hotHistories;
		std::unordered_map<std::string, History> coldHistories;

		bool frozen = false;            // stop adding samples to the graphs, to look at them

		Snapshot TakeSnapshot() const;
		void UpdateHistories(const Snapshot& snapshot);

		// Everything the panel shows, inside its scrolling area.
		void DrawSections(const Snapshot& snapshot, const ApplicationContext& context);

		void DrawStep(const Entry& step, float fixedDtMs);
		void DrawBreakdown(const Entry& step, const std::vector<Entry>& hot);
		void DrawTable(const char* id, const std::vector<Entry>& entries, const std::unordered_map<std::string, History>& histories, bool perStep);

		void PlotHistory(const char* id, const History& history, float width, float height, const char* overlay) const;
	};
}

#endif
