#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	/**
	 * @brief The result of building a rope.
	 * @ingroup Softbodies
	 */
	enum class RopeResult : uint8_t
	{
		Success,				///< The rope was built.
		TooFewPoints,           ///< Fewer than 2 points, or 3 for a closed rope.
		ZeroLength,             ///< Two consecutive points are at the same position.
		MaterialCountMismatch   ///< `segmentMaterials` isn't empty and doesn't have one entry per input segment.
	};

	/**
	 * @brief Options for RopeBuilder.
	 * @ingroup Softbodies
	 */
	struct RopeOptions
	{
		float mass = 1.0f;                                          ///< The whole rope's mass.
		MassDistribution distribution = MassDistribution::Uniform;	///< How the mass is spread over the particles.
		float segmentLength = 0.0f;                                 ///< Above 0, resamples the rope into equal segments of about this length. 0 keeps the points.
		bool closed = false;                                        ///< Whether the last point joins the first, making a loop.
		bool bendConstraints = true;                                ///< Whether to add a segment bend constraint at every particle between two segments, at its current bend.
		Collections::Span<int> segmentMaterials;                    ///< A material per input segment. Empty uses material 0.
	};

	/**
	 * @brief Builds ropes: particles along a polyline, joined by a distance constraint per segment.
	 *
	 * On success the description's particles, constraints and groups are replaced, on failure it's left unchanged.
	 * Use SoftbodyBuildOutput::shapeIndices for a SoftbodySegmentsShapeDescription.
	 * @ingroup Softbodies
	 */
	class QUANTA_API RopeBuilder
	{
	public:
		/**
		 * @brief Builds a rope along the points.
		 * @param points The polyline, relative to the body's spawn pose.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each input point's particle and the segments.
		 * @return The result.
		 */
		static RopeResult Build(Collections::Span<Math::Vector3> points, const RopeOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		/**
		 * @brief Builds a straight rope of equal segments. Ignores `options.segmentLength` and `options.closed`.
		 * @param start The first end, relative to the body's spawn pose.
		 * @param end The second end, relative to the body's spawn pose.
		 * @param segmentCount The number of segments. At least 1.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each point's particle and the segments.
		 * @return The result.
		 */
		static RopeResult BuildStraight(const Math::Vector3& start, const Math::Vector3& end, int segmentCount, const RopeOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}