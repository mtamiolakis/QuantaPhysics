#include "TimelinePanel.h"

#if defined(QT_PROFILE)

#include <Application/ApplicationContext.h>

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace QuantaRenderer::UI
{
	namespace
	{
		constexpr float kLabelWidth = 110.0f;
		constexpr float kRulerHeight = 18.0f;
		constexpr float kSectionGap = 8.0f;

		const ImU32 kWorkColor = IM_COL32(90, 170, 95, 255);
		const ImU32 kIdleColor = IM_COL32(40, 40, 44, 255);
		const ImU32 kGridColor = IM_COL32(255, 255, 255, 30);
		const ImU32 kTextColor = IM_COL32(230, 230, 230, 255);
		const ImU32 kBarTextColor = IM_COL32(20, 20, 20, 255);
		const ImU32 kBudgetColor = IM_COL32(220, 70, 60, 200);

		// A steady colour per zone name, so the same zone looks the same in every step.
		ImU32 ColorOf(const char* name)
		{
			if (std::strcmp(name, "Work") == 0)
				return kWorkColor;

			uint32_t hash = 2166136261u;
			for (const char* c = name; *c != '\0'; c++)
				hash = (hash ^ (uint8_t)*c) * 16777619u;

			float r, g, b;
			ImGui::ColorConvertHSVtoRGB((float)(hash % 360) / 360.0f, 0.45f, 0.85f, r, g, b);
			return ImGui::ColorConvertFloat4ToU32(ImVec4(r, g, b, 1.0f));
		}

		// A round tick spacing in ms: 1, 2 or 5 times a power of ten, giving about 'target' ticks over the span.
		double TickSpacing(double spanMs, int target)
		{
			const double raw = spanMs / target;
			const double power = std::pow(10.0, std::floor(std::log10(raw)));
			const double normalized = raw / power;
			return power * (normalized < 1.5 ? 1.0 : (normalized < 3.5 ? 2.0 : (normalized < 7.5 ? 5.0 : 10.0)));
		}

		// The share of the step a lane spent in its outermost zones.
		double BusyShare(const Quanta::ProfileLane& lane, double duration)
		{
			double busy = 0.0;
			for (const Quanta::ProfileZone& zone : lane.zones)
			{
				if (zone.depth == 0)
					busy += (double)(zone.end - zone.start);
			}
			return duration > 0.0 ? busy / duration : 0.0;
		}
	}

	void TimelinePanel::DrawContent(ApplicationContext& context)
	{
		const Quanta::TimelineRecorder& timeline = Quanta::GetProfiler().timeline;

		if (timeline.GetCaptureCount() == 0)
		{
			ImGui::TextDisabled("No steps yet: start the simulation of a demo.");
			return;
		}

		DrawControls(timeline);

		// The threads still running: lanes of exited threads (an earlier thread pool) are skipped.
		std::vector<int> liveThreads;
		for (int t = 0; t < timeline.GetLaneCount(); t++)
		{
			if (timeline.IsLaneAlive(t))
				liveThreads.push_back(t);
		}

		const Quanta::ProfileCapture& capture = paused ? frozen : timeline.GetCapture(0);
		DrawTimeline(capture, liveThreads, 1000.0f * context.fixedDt);
	}

	void TimelinePanel::DrawControls(const Quanta::TimelineRecorder& timeline)
	{
		const int count = timeline.GetCaptureCount();

		if (ImGui::Checkbox("Pause", &paused) && paused)
		{
			age = 0;
			frozen = timeline.GetCapture(0);
		}

		ImGui::SameLine();
		if (ImGui::Button("Slowest step"))
		{
			int slowest = 0;
			for (int i = 1; i < count; i++)
			{
				const Quanta::ProfileCapture& c = timeline.GetCapture(i);
				const Quanta::ProfileCapture& best = timeline.GetCapture(slowest);
				if (c.end - c.start > best.end - best.start)
					slowest = i;
			}

			paused = true;
			age = slowest;
			frozen = timeline.GetCapture(age);
		}
		ImGui::SetItemTooltip("Pauses on the slowest of the last %d steps.", count);

		ImGui::SameLine();
		if (ImGui::Button("Fit step"))
			FitStep();
		ImGui::SetItemTooltip("Zooms out so the whole step fits the width exactly. Double-click the timeline does the same.");

		if (paused)
		{
			ImGui::SameLine();
			ImGui::SetNextItemWidth(200.0f);
			if (ImGui::SliderInt("Steps back", &age, 0, count - 1))
				frozen = timeline.GetCapture(age);
			ImGui::SetItemTooltip("0 is the newest step. The steps keep moving while paused: this picks again from the current history.");
		}

		const Quanta::ProfileCapture& shown = paused ? frozen : timeline.GetCapture(0);
		ImGui::Text("Step %u: %.3f ms", shown.stepIndex, (double)(shown.end - shown.start) / 1.0e6);
	}

	void TimelinePanel::DrawTimeline(const Quanta::ProfileCapture& capture, const std::vector<int>& liveThreads, float fixedDtMs)
	{
		if (capture.lanes.empty())
			return;

		ImGuiIO& io = ImGui::GetIO();
		ImDrawList* draw = ImGui::GetWindowDrawList();

		const double duration = std::max<double>(1.0, (double)(capture.end - capture.start));
		const float rowHeight = ImGui::GetTextLineHeight() + 4.0f;

		// The step's thread: one row per nesting depth.
		const Quanta::ProfileLane& mainLane = capture.lanes[0];
		int mainRows = 1;
		for (const Quanta::ProfileZone& zone : mainLane.zones)
			mainRows = std::max(mainRows, zone.depth + 1);

		// Every other running thread gets a row, idle or not, so a thread that never woke shows up empty.
		std::vector<int> workerThreads;
		for (const int t : liveThreads)
		{
			if (t != mainLane.thread)
				workerThreads.push_back(t);
		}

		const float height = kRulerHeight + mainRows * rowHeight + kSectionGap + (float)workerThreads.size() * rowHeight;

		const ImVec2 origin = ImGui::GetCursorScreenPos();
		const float width = std::max(ImGui::GetContentRegionAvail().x, kLabelWidth + 100.0f);
		ImGui::InvisibleButton("TimelineCanvas", ImVec2(width, height));

		const bool hovered = ImGui::IsItemHovered();
		const float plotX = origin.x + kLabelWidth;
		const float plotWidth = width - kLabelWidth;

		// ----- Zoom around the cursor, pan by dragging, double-click to fit the step -----
		if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
			FitStep();

		{
			const double span = viewMax - viewMin;

			if (hovered && io.MouseWheel != 0.0f)
			{
				const double cursor = viewMin + std::clamp((double)(io.MousePos.x - plotX) / plotWidth, 0.0, 1.0) * span;
				const double newSpan = std::clamp(span * (io.MouseWheel > 0.0f ? 0.8 : 1.25), 1.0e-5, 1.0);

				viewMin = cursor - (cursor - viewMin) * (newSpan / span);
				viewMax = viewMin + newSpan;
			}

			if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left))
			{
				const double shift = -(double)io.MouseDelta.x / plotWidth * (viewMax - viewMin);
				viewMin += shift;
				viewMax += shift;
			}

			// Keep the view inside the step.
			const double clampedSpan = viewMax - viewMin;
			if (viewMin < 0.0) { viewMin = 0.0; viewMax = clampedSpan; }
			if (viewMax > 1.0) { viewMax = 1.0; viewMin = 1.0 - clampedSpan; }
		}

		auto toX = [&](int64_t t)
			{
				const double fraction = (double)(t - capture.start) / duration;
				return plotX + (float)((fraction - viewMin) / (viewMax - viewMin)) * plotWidth;
			};

		draw->PushClipRect(origin, ImVec2(origin.x + width, origin.y + height), true);

		// ----- Ruler and grid, in ms from the start of the step -----
		{
			const double startMs = viewMin * duration / 1.0e6;
			const double endMs = viewMax * duration / 1.0e6;
			const double spacing = TickSpacing(endMs - startMs, 8);

			for (double ms = std::ceil(startMs / spacing) * spacing; ms <= endMs; ms += spacing)
			{
				const float x = toX(capture.start + (int64_t)(ms * 1.0e6));
				draw->AddLine(ImVec2(x, origin.y + kRulerHeight - 4.0f), ImVec2(x, origin.y + height), kGridColor);

				char label[32];
				snprintf(label, sizeof(label), "%.3g ms", ms);
				draw->AddText(ImVec2(x + 2.0f, origin.y), kTextColor, label);
			}

			// The fixed time step: past this line, the step took longer than the time it simulates.
			const int64_t budgetEnd = capture.start + (int64_t)(fixedDtMs * 1.0e6);
			if (budgetEnd <= capture.end)
			{
				const float x = toX(budgetEnd);
				draw->AddLine(ImVec2(x, origin.y), ImVec2(x, origin.y + height), kBudgetColor, 2.0f);
			}
		}

		const Quanta::ProfileZone* hoveredZone = nullptr;

		// One zone as a bar, labelled when there's room, remembered for the tooltip when under the cursor.
		auto drawZone = [&](const Quanta::ProfileZone& zone, float top)
			{
				float x0 = toX(zone.start);
				float x1 = toX(zone.end);
				if (x1 < plotX || x0 > plotX + plotWidth)
					return;

				x0 = std::max(x0, plotX);
				x1 = std::max(std::min(x1, plotX + plotWidth), x0 + 1.0f);   // At least a pixel: short zones stay visible

				const ImVec2 min(x0, top + 1.0f);
				const ImVec2 max(x1, top + rowHeight - 1.0f);
				draw->AddRectFilled(min, max, ColorOf(zone.name));

				const float textWidth = ImGui::CalcTextSize(zone.name).x;
				if (x1 - x0 > textWidth + 6.0f)
				{
					draw->PushClipRect(min, max, true);
					draw->AddText(ImVec2(x0 + 3.0f, top + 2.0f), kBarTextColor, zone.name);
					draw->PopClipRect();
				}

				if (hovered && io.MousePos.x >= min.x && io.MousePos.x <= max.x && io.MousePos.y >= min.y && io.MousePos.y <= max.y)
					hoveredZone = &zone;
			};

		// ----- The step's thread -----
		float top = origin.y + kRulerHeight;
		draw->AddText(ImVec2(origin.x, top + 2.0f), kTextColor, "Step thread");

		for (int row = 0; row < mainRows; row++)
			draw->AddRectFilled(ImVec2(plotX, top + row * rowHeight + 1.0f), ImVec2(plotX + plotWidth, top + (row + 1) * rowHeight - 1.0f), kIdleColor);

		for (const Quanta::ProfileZone& zone : mainLane.zones)
			drawZone(zone, top + zone.depth * rowHeight);

		// ----- Worker threads: one row each, filled where they worked -----
		top += mainRows * rowHeight + kSectionGap;

		for (size_t w = 0; w < workerThreads.size(); w++)
		{
			const float rowTop = top + (float)w * rowHeight;
			draw->AddRectFilled(ImVec2(plotX, rowTop + 1.0f), ImVec2(plotX + plotWidth, rowTop + rowHeight - 1.0f), kIdleColor);

			const Quanta::ProfileLane* lane = nullptr;
			for (const Quanta::ProfileLane& l : capture.lanes)
			{
				if (l.thread == workerThreads[w])
					lane = &l;
			}

			char label[48];
			snprintf(label, sizeof(label), "Thread %d  %3.0f%%", workerThreads[w], lane != nullptr ? 100.0 * BusyShare(*lane, duration) : 0.0);
			draw->AddText(ImVec2(origin.x, rowTop + 2.0f), kTextColor, label);

			if (lane == nullptr)
				continue;

			for (const Quanta::ProfileZone& zone : lane->zones)
				drawZone(zone, rowTop);
		}

		draw->PopClipRect();

		if (hoveredZone != nullptr)
		{
			ImGui::BeginTooltip();
			ImGui::TextUnformatted(hoveredZone->name);
			ImGui::Text("%.3f ms", (double)(hoveredZone->end - hoveredZone->start) / 1.0e6);
			ImGui::TextDisabled("from %.3f to %.3f ms", (double)(hoveredZone->start - capture.start) / 1.0e6, (double)(hoveredZone->end - capture.start) / 1.0e6);
			ImGui::EndTooltip();
		}
	}
}

#endif
