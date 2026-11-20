#include "ProfilerPanel.h"

#if defined(QT_PROFILE)

#include <Application/ApplicationContext.h>
#include <Quanta/Profiler/Profiler.h>

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <mutex>

namespace QuantaRenderer::UI
{
	namespace
	{
		// Above this share of the fixed time step, the step bar turns orange, then red at 100%.
		constexpr float kWarningBudget = 0.75f;

		const ImVec4 kOkColor(0.30f, 0.65f, 0.35f, 1.0f);
		const ImVec4 kWarningColor(0.90f, 0.60f, 0.15f, 1.0f);
		const ImVec4 kOverColor(0.85f, 0.25f, 0.20f, 1.0f);
		const ImVec4 kOtherColor(0.45f, 0.45f, 0.45f, 1.0f);

		// A map of timers as entries, slowest first.
		std::vector<std::pair<std::string, const Quanta::PerformanceTimer*>> Sorted(const std::unordered_map<std::string, Quanta::PerformanceTimer>& timers)
		{
			std::vector<std::pair<std::string, const Quanta::PerformanceTimer*>> sorted;
			sorted.reserve(timers.size());
			for (const auto& [name, timer] : timers)
				sorted.emplace_back(name, &timer);

			std::sort(sorted.begin(), sorted.end(),
				[](const auto& a, const auto& b) { return a.second->GetAvgTime() > b.second->GetAvgTime(); });
			return sorted;
		}
	}

	// ------ History ------

	void ProfilerPanel::History::Push(float value)
	{
		values[next] = value;
		next = (next + 1) % kHistorySize;
	}

	float ProfilerPanel::History::Max() const
	{
		return *std::max_element(values.begin(), values.end());
	}

	// ------ Data ------

	ProfilerPanel::Snapshot ProfilerPanel::TakeSnapshot() const
	{
		// Copy everything out under the profiler's lock, so drawing doesn't hold it.
		Quanta::Profiler& profiler = Quanta::GetProfiler();
		std::lock_guard<std::mutex> lock(profiler.mutex);

		auto toEntry = [](const std::string& name, const Quanta::PerformanceTimer& timer) -> Entry
		{
			return { name, timer.currTime, timer.GetAvgTime(), timer.maxTime, timer.lastCalls, timer.hasSamples };
		};

		Snapshot snapshot;
		snapshot.step = toEntry("Step", profiler.step);

		for (const auto& [name, timer] : Sorted(profiler.stepTimers))
			snapshot.hot.push_back(toEntry(name, *timer));

		for (const auto& [name, timer] : Sorted(profiler.timers))
			snapshot.cold.push_back(toEntry(name, *timer));

		return snapshot;
	}

	void ProfilerPanel::UpdateHistories(const Snapshot& snapshot)
	{
		if (frozen)
			return;

		// The profiler keeps only the last value, not a count: a step time that changed since the last
		// frame means a new step. Then the step and every hot timer get a point (hot timers record every
		// step, 0 when they didn't run, so their values may repeat).
		if (snapshot.step.last != stepHistory.lastSample)
		{
			stepHistory.Push((float)snapshot.step.last);
			stepHistory.lastSample = snapshot.step.last;

			for (const Entry& entry : snapshot.hot)
				hotHistories[entry.name].Push((float)entry.last);
		}

		// Cold timers record each call on their own: a changed value means a new call.
		for (const Entry& entry : snapshot.cold)
		{
			History& history = coldHistories[entry.name];
			if (entry.last == history.lastSample)
				continue;

			history.Push((float)entry.last);
			history.lastSample = entry.last;
		}
	}

	// ------ Drawing ------

	void ProfilerPanel::PlotHistory(const char* id, const History& history, float width, float height, const char* overlay) const
	{
		// A little headroom above the highest sample, so the peak isn't drawn on the top edge.
		const float scaleMax = std::max(history.Max() * 1.1f, 0.001f);

		// The offset makes ImGui start from the oldest sample, so the newest is on the right.
		ImGui::PlotLines(id, history.values.data(), kHistorySize, history.next, overlay, 0.0f, scaleMax, ImVec2(width, height));
	}

	void ProfilerPanel::DrawStep(const Entry& step, float fixedDtMs)
	{
		ImGui::SeparatorText("Step");

		ImGui::Text("Last %.3f ms    Avg %.3f ms    Max %.3f ms", step.last, step.average, step.max);

		// The average step against the fixed time step: past 100%, the simulation can't keep up with real time.
		const float budget = fixedDtMs > 0.0f ? (float)(step.average / fixedDtMs) : 0.0f;
		const ImVec4 color = budget >= 1.0f ? kOverColor : (budget >= kWarningBudget ? kWarningColor : kOkColor);

		char overlay[64];
		snprintf(overlay, sizeof(overlay), "%.0f%% of the %.1f ms time step", 100.0f * budget, fixedDtMs);

		ImGui::PushStyleColor(ImGuiCol_PlotHistogram, color);
		ImGui::ProgressBar(std::min(budget, 1.0f), ImVec2(-1.0f, 0.0f), overlay);
		ImGui::PopStyleColor();
		ImGui::SetItemTooltip("The average step time, as a share of the fixed time step.\nAbove 100%%, each step takes longer to compute than the time it simulates.");

		char graphOverlay[64];
		snprintf(graphOverlay, sizeof(graphOverlay), "last %d steps, peak %.3f ms", kHistorySize, stepHistory.Max());
		PlotHistory("##StepHistory", stepHistory, -1.0f, 90.0f, graphOverlay);

		ImGui::Checkbox("Freeze graphs", &frozen);
		ImGui::SameLine();

		if (ImGui::Button("Reset max"))
		{
			Quanta::Profiler& profiler = Quanta::GetProfiler();
			std::lock_guard<std::mutex> lock(profiler.mutex);

			profiler.step.maxTime = 0.0;
			for (auto& [name, timer] : profiler.stepTimers)
				timer.maxTime = 0.0;
			for (auto& [name, timer] : profiler.timers)
				timer.maxTime = 0.0;
		}
	}

	void ProfilerPanel::DrawBreakdown(const Entry& step, const std::vector<Entry>& hot)
	{
		ImGui::SeparatorText("Breakdown of the average step");

		if (step.average <= 0.0)
			return;

		// The values sit in their own columns, not on the bars: ImGui draws a bar's text just past its filled
		// part, so on a bar that jitters, the text would jitter with it.
		const ImGuiTableFlags flags = ImGuiTableFlags_SizingFixedFit;
		if (!ImGui::BeginTable("Breakdown", 4, flags))
			return;

		ImGui::TableSetupColumn("Name");
		ImGui::TableSetupColumn("ms", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("000.000 ms").x);
		ImGui::TableSetupColumn("%", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("100%").x);
		ImGui::TableSetupColumn("Bar", ImGuiTableColumnFlags_WidthStretch);

		// One row: name, time and share in fixed places, then the bar with no text on it.
		auto row = [](const char* name, double time, float share, const ImVec4* color)
		{
			ImGui::TableNextRow();

			ImGui::TableSetColumnIndex(0);
			ImGui::TextUnformatted(name);

			ImGui::TableSetColumnIndex(1);
			ImGui::Text("%7.3f ms", time);

			ImGui::TableSetColumnIndex(2);
			ImGui::Text("%3.0f%%", 100.0f * share);

			ImGui::TableSetColumnIndex(3);
			if (color != nullptr)
				ImGui::PushStyleColor(ImGuiCol_PlotHistogram, *color);
			ImGui::ProgressBar(std::min(share, 1.0f), ImVec2(-1.0f, ImGui::GetTextLineHeight()), "");   // "" = no text
			if (color != nullptr)
				ImGui::PopStyleColor();
		};

		double measured = 0.0;

		// One row per timer inside the step, slowest first: its total per step, as a share of the step.
		for (const Entry& entry : hot)
		{
			measured += entry.average;
			row(entry.name.c_str(), entry.average, (float)(entry.average / step.average), nullptr);
		}

		// Whatever the timers don't cover: the step's own code between them.
		const double other = step.average - measured;
		if (other > 0.0)
			row("Not measured", other, (float)(other / step.average), &kOtherColor);

		ImGui::EndTable();

		// Timers nested inside each other (e.g. a scope inside "Solve") are counted twice in this sum.
		if (measured > step.average * 1.01)
			ImGui::TextDisabled("The timers add up to more than the step: some are timed inside others.");
	}

	void ProfilerPanel::DrawTable(const char* id, const std::vector<Entry>& entries, const std::unordered_map<std::string, History>& histories, bool perStep)
	{
		const ImGuiTableFlags flags =
			ImGuiTableFlags_RowBg |
			ImGuiTableFlags_BordersInnerV |
			ImGuiTableFlags_SizingFixedFit;

		// Inside a step, a value is the total over the step, made of several calls; outside, one call.
		const int columns = perStep ? 7 : 5;
		if (!ImGui::BeginTable(id, columns, flags))
			return;

		ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch);
		ImGui::TableSetupColumn(perStep ? "Last step (ms)" : "Last (ms)");
		ImGui::TableSetupColumn("Avg (ms)");
		ImGui::TableSetupColumn("Max (ms)");
		if (perStep)
		{
			ImGui::TableSetupColumn("Calls");
			ImGui::TableSetupColumn("Per call (ms)");
		}
		ImGui::TableSetupColumn("History", ImGuiTableColumnFlags_WidthFixed, 120.0f);
		ImGui::TableHeadersRow();

		const float rowHeight = ImGui::GetTextLineHeight();

		for (const Entry& entry : entries)
		{
			ImGui::TableNextRow();
			int column = 0;

			ImGui::TableSetColumnIndex(column++);
			ImGui::TextUnformatted(entry.name.c_str());

			ImGui::TableSetColumnIndex(column++);
			ImGui::Text("%.3f", entry.last);

			ImGui::TableSetColumnIndex(column++);
			ImGui::Text("%.3f", entry.average);

			ImGui::TableSetColumnIndex(column++);
			ImGui::Text("%.3f", entry.max);

			if (perStep)
			{
				ImGui::TableSetColumnIndex(column++);
				ImGui::Text("%u", entry.calls);

				ImGui::TableSetColumnIndex(column++);
				if (entry.calls > 0)
					ImGui::Text("%.4f", entry.last / entry.calls);
				else
					ImGui::TextDisabled("-");
			}

			ImGui::TableSetColumnIndex(column++);
			const auto it = histories.find(entry.name);
			if (it != histories.end())
			{
				ImGui::PushID(entry.name.c_str());
				PlotHistory("##History", it->second, -1.0f, rowHeight, nullptr);
				ImGui::PopID();
			}
		}

		ImGui::EndTable();
	}

	void ProfilerPanel::DrawContent(ApplicationContext& context)
	{
		const Snapshot snapshot = TakeSnapshot();
		UpdateHistories(snapshot);

		// Scrolls both ways. The content is laid out at least this wide, so a narrow panel scrolls
		// sideways instead of squeezing the tables and bars.
		constexpr float kMinContentWidth = 560.0f;

		ImGui::BeginChild("ProfilerScroll", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);

		const float width = std::max(ImGui::GetContentRegionAvail().x, kMinContentWidth);
		ImGui::BeginChild("ProfilerContent", ImVec2(width, 0.0f), ImGuiChildFlags_AutoResizeY);

		DrawSections(snapshot, context);

		ImGui::EndChild();
		ImGui::EndChild();
	}

	void ProfilerPanel::DrawSections(const Snapshot& snapshot, const ApplicationContext& context)
	{
		if (!snapshot.step.hasSamples)
			ImGui::TextDisabled("No steps yet: start the simulation of a demo.");
		else
		{
			DrawStep(snapshot.step, 1000.0f * context.fixedDt);
			DrawBreakdown(snapshot.step, snapshot.hot);

			ImGui::SeparatorText("Inside the step (per step)");
			if (snapshot.hot.empty())
				ImGui::TextDisabled("No timers ran inside the step.");
			else
				DrawTable("HotTimers", snapshot.hot, hotHistories, true);
		}

		ImGui::SeparatorText("Outside the step (per call)");
		if (snapshot.cold.empty())
			ImGui::TextDisabled("No timers ran outside the step.");
		else
			DrawTable("ColdTimers", snapshot.cold, coldHistories, false);
	}
}

#endif
