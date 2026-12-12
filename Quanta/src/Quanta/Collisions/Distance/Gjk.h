#pragma once

#include <Quanta/Collisions/Distance/ShapeProxy.h>
#include <Quanta/Math/Math.h>

#include <cfloat>
#include <cmath>

namespace Quanta
{
	// The closest points between two proxies, from GJK.
	struct DistanceOutput
	{
		Math::Vector3 pointA;           // World, on A's surface
		Math::Vector3 pointB;           // World, on B's surface
		Math::Vector3 normal;           // World, unit, from A towards B. Zero when the cores overlap
		float distance = 0.0f;          // Between the surfaces: negative when only the radii overlap
		int iterations = 0;
		bool coresOverlap = false;      // The point sets themselves overlap: GJK has no depth, the caller finds one with SAT
	};

	namespace Gjk
	{
		constexpr int kMaxIterations = 20;
		constexpr float kRelativeTolerance = 1e-4f;    // Stop once a step improves the squared distance by less than this fraction
		constexpr float kOverlapTolerance = 1e-5f;     // Cores closer than this count as overlapping

		// A point of the Minkowski difference B - A, in A's space.
		struct Vertex
		{
			Math::Vector3 wA;   // On A
			Math::Vector3 wB;   // On B
			Math::Vector3 w;    // wB - wA
			float a;            // Barycentric weight in the closest point
			int indexA;
			int indexB;
		};

		struct Simplex
		{
			Vertex v[4];
			int count = 0;

			Math::Vector3 ClosestPoint() const
			{
				Math::Vector3 p = Math::Vector3::Zero();
				for (int i = 0; i < count; i++)
					p += v[i].a * v[i].w;
				return p;
			}

			void WitnessPoints(Math::Vector3& outA, Math::Vector3& outB) const
			{
				outA = Math::Vector3::Zero();
				outB = Math::Vector3::Zero();
				for (int i = 0; i < count; i++)
				{
					outA += v[i].a * v[i].wA;
					outB += v[i].a * v[i].wB;
				}
			}
		};

		// Solve2 and Solve3 are inspired by Box2D's simplex solvers (https://github.com/erincatto/box2d).

		// The origin's closest point on a segment, keeping only the vertices it needs.
		inline void Solve2(Simplex& s)
		{
			using Math::Vector3;

			const Vector3 w1 = s.v[0].w;
			const Vector3 w2 = s.v[1].w;
			const Vector3 e12 = w2 - w1;

			// Before w1.
			const float d12_2 = -Vector3::Dot(w1, e12);
			if (d12_2 <= 0.0f)
			{
				s.v[0].a = 1.0f;
				s.count = 1;
				return;
			}

			// Past w2.
			const float d12_1 = Vector3::Dot(w2, e12);
			if (d12_1 <= 0.0f)
			{
				s.v[1].a = 1.0f;
				s.v[0] = s.v[1];
				s.count = 1;
				return;
			}

			const float inv = 1.0f / (d12_1 + d12_2);
			s.v[0].a = d12_1 * inv;
			s.v[1].a = d12_2 * inv;
			s.count = 2;
		}

		// The origin's closest point on a triangle, by Voronoi regions. Areas are measured against the normal, so it works in 3D.
		inline void Solve3(Simplex& s)
		{
			using Math::Vector3;

			const Vector3 w1 = s.v[0].w;
			const Vector3 w2 = s.v[1].w;
			const Vector3 w3 = s.v[2].w;

			// Edges: the weight of each end, unnormalised.
			const Vector3 e12 = w2 - w1;
			const float d12_1 = Vector3::Dot(w2, e12);
			const float d12_2 = -Vector3::Dot(w1, e12);

			const Vector3 e13 = w3 - w1;
			const float d13_1 = Vector3::Dot(w3, e13);
			const float d13_2 = -Vector3::Dot(w1, e13);

			const Vector3 e23 = w3 - w2;
			const float d23_1 = Vector3::Dot(w3, e23);
			const float d23_2 = -Vector3::Dot(w2, e23);

			// The face: barycentric weights as areas against the normal. They sum to |n|^2.
			const Vector3 n = Vector3::Cross(e12, e13);
			const float d123_1 = Vector3::Dot(n, Vector3::Cross(w2, w3));
			const float d123_2 = Vector3::Dot(n, Vector3::Cross(w3, w1));
			const float d123_3 = Vector3::Dot(n, Vector3::Cross(w1, w2));

			// w1
			if (d12_2 <= 0.0f && d13_2 <= 0.0f)
			{
				s.v[0].a = 1.0f;
				s.count = 1;
				return;
			}

			// e12
			if (d12_1 > 0.0f && d12_2 > 0.0f && d123_3 <= 0.0f)
			{
				const float inv = 1.0f / (d12_1 + d12_2);
				s.v[0].a = d12_1 * inv;
				s.v[1].a = d12_2 * inv;
				s.count = 2;
				return;
			}

			// e13
			if (d13_1 > 0.0f && d13_2 > 0.0f && d123_2 <= 0.0f)
			{
				const float inv = 1.0f / (d13_1 + d13_2);
				s.v[0].a = d13_1 * inv;
				s.v[2].a = d13_2 * inv;
				s.v[1] = s.v[2];
				s.count = 2;
				return;
			}

			// w2
			if (d12_1 <= 0.0f && d23_2 <= 0.0f)
			{
				s.v[1].a = 1.0f;
				s.v[0] = s.v[1];
				s.count = 1;
				return;
			}

			// w3
			if (d13_1 <= 0.0f && d23_1 <= 0.0f)
			{
				s.v[2].a = 1.0f;
				s.v[0] = s.v[2];
				s.count = 1;
				return;
			}

			// e23
			if (d23_1 > 0.0f && d23_2 > 0.0f && d123_1 <= 0.0f)
			{
				const float inv = 1.0f / (d23_1 + d23_2);
				s.v[1].a = d23_1 * inv;
				s.v[2].a = d23_2 * inv;
				s.v[0] = s.v[2];
				s.count = 2;
				return;
			}

			const float sum = d123_1 + d123_2 + d123_3;

			// A flat triangle that round-off kept out of the edge regions: the closest of its edges.
			if (sum <= FLT_MIN)
			{
				static constexpr int kEdges[3][2] = { { 0, 1 }, { 0, 2 }, { 1, 2 } };

				Simplex best;
				float bestDistanceSqr = FLT_MAX;
				for (const auto& e : kEdges)
				{
					Simplex edge;
					edge.v[0] = s.v[e[0]];
					edge.v[1] = s.v[e[1]];
					edge.count = 2;
					Solve2(edge);

					const float d = edge.ClosestPoint().LengthSqr();
					if (d < bestDistanceSqr)
					{
						bestDistanceSqr = d;
						best = edge;
					}
				}

				s = best;
				return;
			}

			const float inv = 1.0f / sum;
			s.v[0].a = d123_1 * inv;
			s.v[1].a = d123_2 * inv;
			s.v[2].a = d123_3 * inv;
			s.count = 3;
		}

		// The origin's closest point on a tetrahedron: the closest of the faces it's outside of. Inside them all, it keeps 4 vertices.
		inline void Solve4(Simplex& s)
		{
			using Math::Vector3;

			// Each face, then the vertex opposite it.
			static constexpr int kFaces[4][4] = { { 0, 1, 2, 3 }, { 0, 1, 3, 2 }, { 0, 2, 3, 1 }, { 1, 2, 3, 0 } };

			Simplex best;
			float bestDistanceSqr = FLT_MAX;

			for (const auto& f : kFaces)
			{
				const Vector3& a = s.v[f[0]].w;
				const Vector3 n = Vector3::Cross(s.v[f[1]].w - a, s.v[f[2]].w - a);
				const float originSide = -Vector3::Dot(n, a);
				const float oppositeSide = Vector3::Dot(n, s.v[f[3]].w - a);

				// The origin is on the same side as the opposite vertex. A flat tetrahedron tries every face.
				if (originSide * oppositeSide > 0.0f)
					continue;

				Simplex face;
				face.v[0] = s.v[f[0]];
				face.v[1] = s.v[f[1]];
				face.v[2] = s.v[f[2]];
				face.count = 3;
				Solve3(face);

				const float d = face.ClosestPoint().LengthSqr();
				if (d < bestDistanceSqr)
				{
					bestDistanceSqr = d;
					best = face;
				}
			}

			if (bestDistanceSqr < FLT_MAX)
			{
				s = best;
				return;
			}

			// Inside: the centroid stands in for the witness points.
			for (int i = 0; i < 4; i++)
				s.v[i].a = 0.25f;
		}
	}

	// The closest points between two proxies placed by world poses, found in A's space. GJK on the points, then the radii.
	// TODO: warm start from the last step's simplex in the pair cache if we detect spikes in the profiler.
	inline DistanceOutput ShapeDistance(const ShapeProxy& a, const Math::Pose& poseA, const ShapeProxy& b, const Math::Pose& poseB)
	{
		using Math::Vector3;
		using namespace Gjk;

		// B in A's space, and the rotation taking A's directions into B's space.
		const Math::Pose relative = poseA.WorldToLocal(poseB);
		const Math::Quaternion toB = relative.rotation.Conjugate();

		const Vector3* pointsA = a.Points();
		const Vector3* pointsB = b.Points();

		auto makeVertex = [&](int indexA, int indexB)
			{
				Vertex v;
				v.indexA = indexA;
				v.indexB = indexB;
				v.wA = pointsA[indexA];
				v.wB = relative.LocalToWorld(pointsB[indexB]);
				v.w = v.wB - v.wA;
				v.a = 1.0f;
				return v;
			};

		Simplex s;
		s.v[0] = makeVertex(0, 0);
		s.count = 1;

		bool overlap = false;
		int iteration = 0;

		for (; iteration < kMaxIterations; iteration++)
		{
			const Vector3 v = s.ClosestPoint();
			const float vv = v.LengthSqr();

			if (vv < kOverlapTolerance * kOverlapTolerance)
			{
				overlap = true;
				break;
			}

			// The point of B - A furthest towards the origin: A's furthest along v, B's furthest against it.
			const Vertex vertex = makeVertex(a.Support(v), b.Support(toB.Rotate(-v)));

			// Nothing closer in that direction: v is the closest point.
			if (vv - Vector3::Dot(v, vertex.w) <= kRelativeTolerance * vv)
				break;

			// A vertex we already have means round-off is making us cycle.
			bool repeated = false;
			for (int i = 0; i < s.count; i++)
				repeated |= s.v[i].indexA == vertex.indexA && s.v[i].indexB == vertex.indexB;

			if (repeated)
				break;

			s.v[s.count++] = vertex;

			switch (s.count)
			{
			case 2: Solve2(s); break;
			case 3: Solve3(s); break;
			case 4: Solve4(s); break;
			default: break;
			}

			if (s.count == 4)
			{
				overlap = true;
				break;
			}
		}

		Vector3 closestA, closestB;
		s.WitnessPoints(closestA, closestB);

		DistanceOutput out;
		out.iterations = iteration;

		if (overlap)
		{
			out.coresOverlap = true;
			out.pointA = poseA.LocalToWorld(closestA);
			out.pointB = out.pointA;
			out.normal = Vector3::Zero();
			out.distance = 0.0f;
			return out;
		}

		// closestB - closestA is the simplex's closest point, so it's longer than the overlap tolerance.
		const Vector3 delta = closestB - closestA;
		const float coreDistance = delta.Length();
		const Vector3 normal = delta / coreDistance;

		out.distance = coreDistance - a.radius - b.radius;
		out.normal = poseA.DirectionLocalToWorld(normal);
		out.pointA = poseA.LocalToWorld(closestA + a.radius * normal);
		out.pointB = poseA.LocalToWorld(closestB - b.radius * normal);
		return out;
	}
}