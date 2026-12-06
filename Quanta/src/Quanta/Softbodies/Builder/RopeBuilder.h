#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	enum class RopeResult : uint8_t
	{
		Success,
		TooFewPoints,           // Fewer than 2 points, or 3 for a closed rope
		ZeroLength,             // Two consecutive points are at the same position
		MaterialCountMismatch   // segmentMaterials isn't empty and doesn't have one entry per input segment
	};

	struct RopeOptions
	{
		float mass = 1.0f;                                          // kg, the whole rope
		MassDistribution distribution = MassDistribution::Uniform;
		float segmentLength = 0.0f;                                 // > 0 resamples into equal segments of about this length, 0 keeps the points
		bool closed = false;                                        // The last point joins the first
		bool bendConstraints = true;                                // A segment bend constraint at every particle between two segments
		Collections::Span<int> segmentMaterials;                    // One per input segment, empty for material 0
	};

	// Builds a rope: particles along a polyline, a distance constraint per segment.
	class QUANTA_API RopeBuilder
	{
	public:
		// Replaces outDesc's particles and constraints. 'output' gets each input point's particle and the segments (2 indices each).
		static RopeResult Build(Collections::Span<Math::Vector3> points, const RopeOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		// A straight rope from 'start' to 'end' with 'segmentCount' equal segments. options.segmentLength and options.closed are ignored.
		static RopeResult BuildStraight(const Math::Vector3& start, const Math::Vector3& end, int segmentCount, const RopeOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}