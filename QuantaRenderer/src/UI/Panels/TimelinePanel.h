#pragma once

// Only in builds with the engine's profiler (the Profile configuration).
#if defined(QT_PROFILE)

#include "Panel.h"

#include <Quanta/Profiler/Profiler.h>

#include <cstdint>
#include <vector>

namespace QuantaRenderer::UI
{
	// One recorded step on a timeline:
	// - on top, the thread that ran the step, with its zones nested by depth;
	// - below, one row per worker thread, filled where it was working, with its share of the step.
	// Wheel to zoom around the cursor, drag to pan. Pause to look at one step, or jump to the slowest one kept.
	class TimelinePanel : public Panel
	{
	public:
		TimelinePanel()
			: Panel("Timeline", true)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;

	private:
		bool paused = false;
		int age = 0;                            // While paused: which step, 0 = the newest when paused
		Quanta::ProfileCapture frozen;          // While paused: a copy, since the history keeps moving

		// The visible part of the step, as fractions of its duration: stays put while steps vary in length.
		double viewMin = 0.0;
		double viewMax = 1.0;

		// The whole step fits the visible width: the view runs from its start to its end.
		void FitStep() { viewMin = 0.0; viewMax = 1.0; }

		void DrawControls(const Quanta::TimelineRecorder& timeline);
		void DrawTimeline(const Quanta::ProfileCapture& capture, const std::vector<int>& liveThreads, float fixedDtMs);
	};
}

#endif
