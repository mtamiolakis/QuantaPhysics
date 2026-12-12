#pragma once

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Diagnostics/Log.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace Quanta::Utilities
{
	// One cubic piece of a curve, from its start (u = 0) to its end (u = 1): P(u) = a + b u + c u^2 + d u^3.
	struct CatmullRomSegment
	{
		Math::Vector3 a, b, c, d;

		Math::Vector3 Point(float u) const { return a + u * (b + u * (c + u * d)); }
		Math::Vector3 Derivative(float u) const { return b + u * (2.0f * c + 3.0f * u * d); }

		// The centripetal Catmull-Rom piece from p1 to p2, with p0 and p3 their neighbours: no cusps or loops within a piece.
		static CatmullRomSegment Centripetal(const Math::Vector3& p0, const Math::Vector3& p1, const Math::Vector3& p2, const Math::Vector3& p3)
		{
			using Math::Vector3;

			// Knot intervals: the square roots of the distances.
			float d1 = std::pow((p2 - p1).LengthSqr(), 0.25f);
			float d0 = std::pow((p1 - p0).LengthSqr(), 0.25f);
			float d2 = std::pow((p3 - p2).LengthSqr(), 0.25f);
			if (d1 < 1e-4f) d1 = 1.0f;
			if (d0 < 1e-4f) d0 = d1;
			if (d2 < 1e-4f) d2 = d1;

			// The tangents at p1 and p2, scaled for u in [0, 1], then the Hermite cubic between them.
			const Vector3 m1 = ((p1 - p0) / d0 - (p2 - p0) / (d0 + d1) + (p2 - p1) / d1) * d1;
			const Vector3 m2 = ((p2 - p1) / d1 - (p3 - p1) / (d1 + d2) + (p3 - p2) / d2) * d1;

			CatmullRomSegment segment;
			segment.a = p1;
			segment.b = m1;
			segment.c = 3.0f * (p2 - p1) - 2.0f * m1 - m2;
			segment.d = 2.0f * (p1 - p2) + m1 + m2;
			return segment;
		}
	};

	// A centripetal Catmull-Rom curve through 'count' points, 'point(i)' giving each: one segment per pair of neighbours.
	// A closed curve repeats its first point at the end. An open curve's ends get a phantom point mirroring their neighbour.
	template <typename PointOf>
	inline void BuildCatmullRomCurve(PointOf&& point, size_t count, bool closed, std::vector<CatmullRomSegment>& out)
	{
		using Math::Vector3;

		out.resize(count > 1 ? count - 1 : 0);
		for (size_t s = 0; s + 1 < count; s++)
		{
			const Vector3 p1 = point(s);
			const Vector3 p2 = point(s + 1);
			const Vector3 p0 = s > 0 ? Vector3(point(s - 1)) : (closed ? Vector3(point(count - 2)) : 2.0f * p1 - p2);
			const Vector3 p3 = s + 2 < count ? Vector3(point(s + 2)) : (closed ? Vector3(point(1)) : 2.0f * p2 - p1);
			out[s] = CatmullRomSegment::Centripetal(p0, p1, p2, p3);
		}
	}

	// A vertex embedded around a softbody segment: a point on the chain's curve plus an offset in the chain's frame there.
	struct SegmentEmbeddedVertex
	{
		int segment;             // Between chain points 'segment' and 'segment + 1'
		float u;                 // 0 at the segment's start, 1 at its end
		Math::Vector3 offset;    // In the frame at u: (tangent, normal, binormal)
	};

	/**
	 * @brief Moves a render mesh with a rope, so a tube or chain mesh bends smoothly along it.
	 *
	 * The rope is smoothed into a curve through its particles, and each vertex keeps its offset from the closest point on it.
	 * The mesh twists only as much as the rope's path does.
	 * @ingroup Softbodies
	 */
	class SegmentMeshEmbedding
	{
	private:
		std::vector<SegmentEmbeddedVertex> bindings;
		std::vector<uint32_t> chain;                  // Particle indices along the softbody; a closed loop repeats the first at the end
		std::vector<CatmullRomSegment> curve;         // Scratch: per segment
		std::vector<Math::Vector3> tangents;          // Scratch: per chain point
		std::vector<Math::Vector3> normals;           // Scratch: per chain point
		Math::Vector3 firstNormal = Math::Vector3::Zero();
		Math::Vector3 firstTangent = Math::Vector3::Zero();

		// Rotates v by the smallest rotation taking the unit vector 'from' to the unit vector 'to'.
		static Math::Vector3 Transport(const Math::Vector3& v, const Math::Vector3& from, const Math::Vector3& to)
		{
			using Math::Vector3;

			const float c = Vector3::Dot(from, to);
			if (c < -0.9999f)
				return v;   // Folded back on itself: any half turn will do, and v is already perpendicular to 'to'

			const Vector3 axis = Vector3::Cross(from, to);
			return v * c + Vector3::Cross(axis, v) + axis * (Vector3::Dot(axis, v) / (1.0f + c));
		}

		static Math::Vector3 AnyPerpendicular(const Math::Vector3& t)
		{
			const Math::Vector3 pick = std::abs(t.x) < 0.9f ? Math::Vector3(1.0f, 0.0f, 0.0f) : Math::Vector3(0.0f, 1.0f, 0.0f);
			return Math::Vector3::Cross(t, pick).Normalized();
		}

		// The curve, its tangents and transported normals at the chain points, starting from firstNormal.
		template <typename PositionOf>
		void ComputeFrames(PositionOf&& positionOf)
		{
			using Math::Vector3;

			const size_t n = chain.size();
			const bool closed = chain.front() == chain.back();

			BuildCatmullRomCurve([&](size_t i) -> const Vector3& { return positionOf(chain[i]); }, n, closed, curve);

			tangents.resize(n);
			normals.resize(n);

			for (size_t i = 0; i < n; i++)
			{
				const Vector3 derivative = i + 1 < n ? curve[i].Derivative(0.0f) : curve[n - 2].Derivative(1.0f);
				const Vector3 straight = i + 1 < n ? positionOf(chain[i + 1]) - positionOf(chain[i]) : positionOf(chain[i]) - positionOf(chain[i - 1]);
				tangents[i] = derivative.LengthSqr() > 1e-12f ? derivative.Normalized() : straight.NormalizedSafe();
			}

			normals[0] = (firstNormal - Vector3::Dot(firstNormal, tangents[0]) * tangents[0]).NormalizedSafe();
			for (size_t i = 1; i < n; i++)
			{
				const Vector3 transported = Transport(normals[i - 1], tangents[i - 1], tangents[i]);
				normals[i] = (transported - Vector3::Dot(transported, tangents[i]) * tangents[i]).NormalizedSafe();
			}

			// Around a loop the transport comes back turned about the tangent: spread that turn along the rope by length.
			if (closed)
			{
				const float twist = std::atan2(Vector3::Dot(Vector3::Cross(normals[n - 1], normals[0]), tangents[0]), Vector3::Dot(normals[n - 1], normals[0]));

				float total = 0.0f;
				for (size_t i = 1; i < n; i++)
					total += (positionOf(chain[i]) - positionOf(chain[i - 1])).Length();

				float length = 0.0f;
				for (size_t i = 1; i < n; i++)
				{
					length += (positionOf(chain[i]) - positionOf(chain[i - 1])).Length();
					const float angle = total > 0.0f ? twist * length / total : 0.0f;
					normals[i] = std::cos(angle) * normals[i] + std::sin(angle) * Vector3::Cross(tangents[i], normals[i]);
				}
			}
		}

		// The curve's point and frame at 'u' along a segment: the curve's tangent, and its chain points' normals blended.
		void FrameAt(int segment, float u, Math::Vector3& p, Math::Vector3& t, Math::Vector3& n, Math::Vector3& b) const
		{
			using Math::Vector3;

			p = curve[segment].Point(u);

			const Vector3 derivative = curve[segment].Derivative(u);
			t = derivative.LengthSqr() > 1e-12f ? derivative.Normalized() : ((1.0f - u) * tangents[segment] + u * tangents[segment + 1]).NormalizedSafe();

			const Vector3 blended = (1.0f - u) * normals[segment] + u * normals[segment + 1];
			n = (blended - Vector3::Dot(blended, t) * t).NormalizedSafe();
			b = Vector3::Cross(t, n);
		}

	public:
		/**
		 * @brief Ties the mesh's vertices to the segments, at the description's particle positions. Call it once, before adding the body.
		 * @param desc The softbody's description.
		 * @param segments 2 particle indices per segment, in order along the rope, like SoftbodyBuildOutput::shapeIndices from RopeBuilder.
		 * @param vertices The mesh's vertices, in the same space as the description's particles.
		 * @param vertexCount The number of vertices.
		 * @return `true` if the mesh was tied, `false` if the segments are empty, out of range or don't follow each other.
		 */
		bool Bind(const SoftbodyDescription& desc, Collections::Span<uint32_t> segments, const Math::Vector3* vertices, const int vertexCount)
		{
			using Math::Vector3;

			bindings.clear();
			chain.clear();

			if (segments.Size() < 2 || segments.Size() % 2 != 0)
			{
				QT_LOG_ERROR("Segment mesh embedding: needs at least one segment, 2 particle indices each");
				return false;
			}

			for (int s = 0; s < segments.Size(); s += 2)
			{
				if (segments[s] >= desc.particles.size() || segments[s + 1] >= desc.particles.size() || (s > 0 && segments[s] != segments[s - 1]))
				{
					QT_LOG_ERROR("Segment mesh embedding: the segments must be in range and follow each other along the chain/rope");
					chain.clear();
					return false;
				}

				if (s == 0)
					chain.push_back(segments[0]);
				chain.push_back(segments[s + 1]);
			}

			const auto positionOf = [&desc](uint32_t particle) -> const Vector3& { return desc.particles[particle].position; };

			firstTangent = (positionOf(chain[1]) - positionOf(chain[0])).NormalizedSafe();
			firstNormal = AnyPerpendicular(firstTangent);
			ComputeFrames(positionOf);

			bindings.reserve(vertexCount);
			for (int i = 0; i < vertexCount; i++)
			{
				const Vector3& v = vertices[i];

				// The closest point on the straight segments: close enough to the curve, the offset takes the difference.
				SegmentEmbeddedVertex binding = {};
				float closestDistanceSqr = std::numeric_limits<float>::max();
				for (uint32_t s = 0; s + 1 < chain.size(); s++)
				{
					const Vector3& a = positionOf(chain[s]);
					const Vector3 ab = positionOf(chain[s + 1]) - a;
					const float lengthSqr = ab.LengthSqr();
					const float u = lengthSqr > 0.0f ? std::clamp(Vector3::Dot(v - a, ab) / lengthSqr, 0.0f, 1.0f) : 0.0f;
					const float distanceSqr = (v - (a + u * ab)).LengthSqr();
					if (distanceSqr < closestDistanceSqr)
					{
						closestDistanceSqr = distanceSqr;
						binding.segment = (int)s;
						binding.u = u;
					}
				}

				Vector3 p, t, n, b;
				FrameAt(binding.segment, binding.u, p, t, n, b);
				const Vector3 r = v - p;
				binding.offset = Vector3(Vector3::Dot(r, t), Vector3::Dot(r, n), Vector3::Dot(r, b));

				bindings.push_back(binding);
			}

			return true;
		}

		/**
		 * @brief Moves the mesh's vertices to follow the softbody. Call it after each step.
		 * @param[out] vertices Gets the vertices, in world space. Must hold as many as were bound.
		 * @param softbody The softbody the description was added as.
		 */
		void Deform(Math::Vector3* vertices, const SoftbodyRef softbody)
		{
			using Math::Vector3;

			if (chain.size() < 2)
				return;

			const auto particlesPos = softbody.GetParticlePositions();

			const auto positionOf = [&particlesPos](uint32_t particle) -> const Vector3& { return particlesPos[particle]; };

			const Vector3 tangent = (positionOf(chain[1]) - positionOf(chain[0])).NormalizedSafe();
			if (tangent.LengthSqr() > 0.0f)
			{
				const Vector3 transported = Transport(firstNormal, firstTangent, tangent);
				const Vector3 normal = (transported - Vector3::Dot(transported, tangent) * tangent).NormalizedSafe();
				firstNormal = normal.LengthSqr() > 0.0f ? normal : AnyPerpendicular(tangent);
				firstTangent = tangent;
			}

			ComputeFrames(positionOf);

			for (size_t i = 0; i < bindings.size(); i++)
			{
				const SegmentEmbeddedVertex& binding = bindings[i];

				Vector3 p, t, n, b;
				FrameAt(binding.segment, binding.u, p, t, n, b);
				vertices[i] = p + binding.offset.x * t + binding.offset.y * n + binding.offset.z * b;
			}
		}
	};
}
