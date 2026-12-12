#include "qtpch.h"
#include "RopeBuilder.h"

#include <algorithm>
#include <cmath>

namespace Quanta
{
	using Math::Vector3;

	RopeResult RopeBuilder::Build(Collections::Span<Vector3> points, const RopeOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		const int pointCount = points.Size();
		if (pointCount < (options.closed ? 3 : 2))
			return RopeResult::TooFewPoints;

		const int inputSegmentCount = options.closed ? pointCount : pointCount - 1;
		if (options.segmentMaterials.Size() != 0 && options.segmentMaterials.Size() != inputSegmentCount)
			return RopeResult::MaterialCountMismatch;

		// ---- Distance along the polyline at each input point ----
		std::vector<float> arc(inputSegmentCount + 1, 0.0f);
		for (int s = 0; s < inputSegmentCount; s++)
		{
			const float length = (points[(s + 1) % pointCount] - points[s]).Length();
			if (length <= 0.0f)
				return RopeResult::ZeroLength;

			arc[s + 1] = arc[s] + length;
		}

		const float totalLength = arc[inputSegmentCount];

		// ---- Particle positions: the points, or equal steps along them ----
		std::vector<Vector3> positions;
		std::vector<int> sourceSegment;    // Per rope segment, the input segment holding its midpoint
		float step = 0.0f;

		if (options.segmentLength <= 0.0f)
		{
			positions.assign(points.begin(), points.end());
			for (int s = 0; s < inputSegmentCount; s++)
				sourceSegment.push_back(s);
		}
		else
		{
			const int segmentCount = std::max(options.closed ? 3 : 1, (int)std::lround(totalLength / options.segmentLength));
			const int particleCount = options.closed ? segmentCount : segmentCount + 1;
			step = totalLength / (float)segmentCount;

			int s = 0;
			for (int i = 0; i < particleCount; i++)
			{
				const float d = std::min((float)i * step, totalLength);
				while (s < inputSegmentCount - 1 && arc[s + 1] < d)
					s++;

				const float t = (d - arc[s]) / (arc[s + 1] - arc[s]);
				const Vector3& a = points[s];
				const Vector3& b = points[(s + 1) % pointCount];
				positions.push_back(a + (b - a) * t);
			}

			for (int i = 0; i < segmentCount; i++)
			{
				const float middle = ((float)i + 0.5f) * step;
				const int source = (int)(std::upper_bound(arc.begin(), arc.end(), middle) - arc.begin()) - 1;
				sourceSegment.push_back(std::clamp(source, 0, inputSegmentCount - 1));
			}
		}

		const int particleCount = (int)positions.size();
		const int segmentCount = (int)sourceSegment.size();
		const auto next = [particleCount](int i) { return (i + 1) % particleCount; };
		const auto material = [&](int segment) { return options.segmentMaterials.Size() != 0 ? options.segmentMaterials[sourceSegment[segment]] : 0; };

		// ---- Mass ----
		std::vector<float> particleMass(particleCount, options.mass / (float)particleCount);
		if (options.distribution == MassDistribution::Uniform)
		{
			std::fill(particleMass.begin(), particleMass.end(), 0.0f);

			float ropeLength = 0.0f;
			for (int s = 0; s < segmentCount; s++)
			{
				const float length = (positions[next(s)] - positions[s]).Length();
				particleMass[s] += 0.5f * length;
				particleMass[next(s)] += 0.5f * length;
				ropeLength += length;
			}

			for (float& m : particleMass)
				m *= options.mass / ropeLength;
		}

		// ---- Description ----
		outDesc.ClearGeometry();

		for (int i = 0; i < particleCount; i++)
			outDesc.particles.push_back(ParticleDescription{ positions[i], particleMass[i] });

		for (int s = 0; s < segmentCount; s++)
		{
			DistanceConstraintDescription c;
			c.particleAIndex = s;
			c.particleBIndex = next(s);
			c.restDistance = (positions[next(s)] - positions[s]).Length();
			c.physicsMaterialIndex = material(s);
			outDesc.distanceConstraints.push_back(c);
		}

		if (options.bendConstraints)
		{
			// Every particle between two segments: all of them in a loop, all but the ends otherwise
			const int first = options.closed ? 0 : 1;
			const int last = options.closed ? particleCount - 1 : particleCount - 2;

			for (int b = first; b <= last; b++)
			{
				const int a = (b + particleCount - 1) % particleCount;
				const int c = next(b);
				const Vector3 centroid = (positions[a] + positions[b] + positions[c]) * (1.0f / 3.0f);

				SegmentBendConstraintDescription bend;
				bend.particleAIndex = a;
				bend.particleBIndex = b;
				bend.particleCIndex = c;
				bend.restHeight = (positions[b] - centroid).Length();
				bend.physicsMaterialIndex = std::min(material(a), material(b));   // Segments (a-b) and (b-c)
				outDesc.segmentBendConstraints.push_back(bend);
			}
		}

		// ---- Output ----
		if (output != nullptr)
		{
			output->particleOfVertex.resize(pointCount);
			for (int v = 0; v < pointCount; v++)
				output->particleOfVertex[v] = step > 0.0f ? (uint32_t)(std::lround(arc[v] / step) % particleCount) : (uint32_t)v;

			output->shapeIndices.clear();
			output->surfaceParticles.clear();
			for (int s = 0; s < segmentCount; s++)
			{
				output->shapeIndices.push_back((uint32_t)s);
				output->shapeIndices.push_back((uint32_t)next(s));
			}
		}

		return RopeResult::Success;
	}

	RopeResult RopeBuilder::BuildStraight(const Vector3& start, const Vector3& end, int segmentCount, const RopeOptions& options,
		SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		if (segmentCount < 1)
			return RopeResult::TooFewPoints;

		std::vector<Vector3> points(segmentCount + 1);
		for (int i = 0; i <= segmentCount; i++)
			points[i] = start + (end - start) * ((float)i / (float)segmentCount);

		RopeOptions straight = options;
		straight.segmentLength = 0.0f;
		straight.closed = false;
		return Build(points, straight, outDesc, output);
	}
}