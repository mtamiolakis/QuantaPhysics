#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ConvexHullDescription.h>

#include <vector>
#include <utility>
#include <algorithm>
#include <cstdint>
#include <cfloat>
#include <cmath>

namespace Quanta
{
	/**
	 * @brief The outcome of building a convex hull.
	 * @ingroup Shapes
	 */
	enum class ConvexHullResult : uint8_t
	{
		Success,				///< The hull was built.
		MaxVerticesReached,		///< The hull was built, but some points further out than the tolerance were left out.
		TooFewPoints,			///< There were fewer than 4 points.
		Degenerate,				///< The points lie on a plane, a line or a point.
	};

	/** 
	* @brief Gets if the result is a success.
	*
	* @return `true` if the result is a usable hull, `false` otherwise
	 * @ingroup Shapes
	*/
	inline bool Succeeded(ConvexHullResult result)
	{
		return result == ConvexHullResult::Success || result == ConvexHullResult::MaxVerticesReached;
	}

	/**
	 * @brief Builds convex hull descriptions from point clouds.
	 *
	 * At the vertex limit the hull is cut short instead of failing, with the farthest points added first.
	 * Keep one builder around to reuse its buffers across many hulls.
	 * @ingroup Shapes
	 */
	class ConvexHullBuilder
	{
	public:
		/**
		 * @brief Builds the convex hull of the points, relative to its center of mass.
		 *
		 * Points within `tolerance` of the hull are left out, and faces flatter than it are merged.
		 *
		 * @param input The points.
		 * @param count The number of points.
		 * @param outDesc The hull, with its vertices relative to its center of mass.
		 * @param outCenter The center of mass, in the points' space. Use it as the collider's local position to keep the hull where the points were.
		 * @param maxVertices The most vertices the hull may have, from 4 to 255.
		 * @param tolerance The distance below which points and faces are merged into the hull.
		 * @return The outcome. Check it with Succeeded.
		 */
		ConvexHullResult Build(const Math::Vector3* input, int count, ConvexHullDescription& outDesc, Math::Vector3& outCenter,
			int maxVertices = 64, float tolerance = 1e-3f)
		{
			using Math::Vector3;

			outDesc = ConvexHullDescription();
			outCenter = Vector3::Zero();
			faces.clear();
			points = input;
			pointCount = count;
			iteration = 0;

			if (input == nullptr || count < 4)
				return ConvexHullResult::TooFewPoints;

			maxVertices = std::clamp(maxVertices, 4, 255);

			// Never below what floats can resolve at these coordinates.
			Vector3 maxAbs = Vector3::Zero();
			for (int i = 0; i < count; i++)
				maxAbs = Vector3(std::max(maxAbs.x, std::abs(input[i].x)), std::max(maxAbs.y, std::abs(input[i].y)), std::max(maxAbs.z, std::abs(input[i].z)));

			this->tolerance = std::max(tolerance, 3.0f * FLT_EPSILON * (maxAbs.x + maxAbs.y + maxAbs.z));

			int simplex[4];
			if (!FindInitialSimplex(simplex))
				return ConvexHullResult::Degenerate;

			BuildTetrahedron(simplex);

			for (int i = 0; i < count; i++)
			{
				if (i != simplex[0] && i != simplex[1] && i != simplex[2] && i != simplex[3])
					AssignPoint(i, 0, 4);
			}

			int vertexCount = 4;
			bool truncated = false;

			for (;;)
			{
				const int face = FarthestFace();
				if (face < 0)
					break;

				if (vertexCount == maxVertices)
				{
					truncated = true;
					break;
				}

				if (AddPoint(faces[face].farthest, face))
					vertexCount++;
			}

			ConvexHullDescription hull;
			Vector3 center;
			if (!MergeFaces(hull) || !ComputeCenterOfMass(hull, center))
				return ConvexHullResult::Degenerate;

			for (Vector3& v : hull.vertices)
				v -= center;

			outDesc = std::move(hull);
			outCenter = center;
			return truncated ? ConvexHullResult::MaxVerticesReached : ConvexHullResult::Success;
		}

		/**
		 * @brief Builds the convex hull of the points, relative to its center of mass.
		 *
		 * Same as the pointer overload.
		 */
		ConvexHullResult Build(const std::vector<Math::Vector3>& input, ConvexHullDescription& outDesc, Math::Vector3& outCenter,
			int maxVertices = 64, float tolerance = 1e-3f)
		{
			return Build(input.data(), (int)input.size(), outDesc, outCenter, maxVertices, tolerance);
		}

		/**
		 * @brief Computes the center of mass of a hull with uniform density.
		 * @param hull The hull.
		 * @param outCenter The center of mass, in the hull's space.
		 * @return `true` if the hull has a positive volume, `false` otherwise.
		 */
		static bool ComputeCenterOfMass(const ConvexHullDescription& hull, Math::Vector3& outCenter)
		{
			using Math::Vector3;

			const Vector3& origin = hull.vertices[0];
			float volume6 = 0.0f;
			Vector3 weighted = Vector3::Zero();

			int start = 0;
			for (const uint8_t count : hull.faceVertexCounts)
			{
				const Vector3 a = hull.vertices[hull.faceIndices[start]] - origin;

				for (int i = 1; i + 1 < count; i++)
				{
					const Vector3 b = hull.vertices[hull.faceIndices[start + i]] - origin;
					const Vector3 c = hull.vertices[hull.faceIndices[start + i + 1]] - origin;

					const float det = Vector3::Dot(a, Vector3::Cross(b, c));
					volume6 += det;
					weighted += det * (a + b + c);
				}

				start += count;
			}

			if (volume6 <= 0.0f)
				return false;

			outCenter = origin + weighted / (4.0f * volume6);
			return true;
		}

	private:
		struct Face
		{
			int v[3];                       // Point indices, counter-clockwise seen from outside
			int adjacent[3];                // The face across edge i, which runs from v[i] to v[i + 1]
			Math::Vector3 normal;
			float offset;
			std::vector<int> conflicts;     // Points in front of this face, further than the tolerance
			int farthest = -1;
			float farthestDistance = 0.0f;
			int visited = -1;               // The iteration that found it visible
			bool alive = true;
		};

		struct HorizonEdge
		{
			int from, to;                   // Counter-clockwise along the horizon
			int outside;                    // The face beyond it, which stays
			int outsideEdge;                // That face's edge index for it
		};

		const Math::Vector3* points = nullptr;
		int pointCount = 0;
		std::vector<Face> faces;
		std::vector<HorizonEdge> horizon;
		std::vector<int> visible;
		float tolerance = 0.0f;
		int iteration = 0;

		const Math::Vector3& P(int i) const { return points[i]; }

		float Distance(int face, int p) const { return Math::Vector3::Dot(faces[face].normal, P(p)) - faces[face].offset; }

		float Area(int face) const
		{
			const Face& f = faces[face];
			return 0.5f * Math::Vector3::Cross(P(f.v[1]) - P(f.v[0]), P(f.v[2]) - P(f.v[0])).Length();
		}

		void SetPlane(Face& f) const
		{
			using Math::Vector3;

			const Vector3& a = P(f.v[0]);
			const Vector3& b = P(f.v[1]);
			const Vector3& c = P(f.v[2]);

			const Vector3 n = Vector3::Cross(b - a, c - a);
			const float length = n.Length();
			f.normal = length > 0.0f ? n / length : Vector3::Zero();
			f.offset = Vector3::Dot(f.normal, (a + b + c) / 3.0f);
		}

		int EdgeTo(int face, int neighbour) const
		{
			for (int e = 0; e < 3; e++)
			{
				if (faces[face].adjacent[e] == neighbour)
					return e;
			}
			return -1;
		}

		void AddConflict(int face, int p, float distance)
		{
			Face& f = faces[face];
			f.conflicts.push_back(p);

			if (distance > f.farthestDistance)
			{
				f.farthestDistance = distance;
				f.farthest = p;
			}
		}

		void RemoveConflict(int face, int p)
		{
			Face& f = faces[face];
			f.conflicts.erase(std::remove(f.conflicts.begin(), f.conflicts.end(), p), f.conflicts.end());

			f.farthest = -1;
			f.farthestDistance = 0.0f;
			for (const int q : f.conflicts)
			{
				const float d = Distance(face, q);
				if (d > f.farthestDistance)
				{
					f.farthestDistance = d;
					f.farthest = q;
				}
			}
		}

		// Gives the point to the face in [first, last) it's furthest in front of, if that's further than the tolerance.
		void AssignPoint(int p, int first, int last)
		{
			int best = -1;
			float bestDistance = tolerance;

			for (int f = first; f < last; f++)
			{
				if (!faces[f].alive)
					continue;

				const float d = Distance(f, p);
				if (d > bestDistance)
				{
					bestDistance = d;
					best = f;
				}
			}

			if (best >= 0)
				AddConflict(best, p, bestDistance);
		}

		int FarthestFace() const
		{
			int best = -1;
			float bestDistance = 0.0f;

			for (int f = 0; f < (int)faces.size(); f++)
			{
				if (faces[f].alive && faces[f].farthest >= 0 && faces[f].farthestDistance > bestDistance)
				{
					bestDistance = faces[f].farthestDistance;
					best = f;
				}
			}
			return best;
		}

		// The two extremes along x, y or z furthest apart, the point furthest from their line, then the point furthest from that plane.
		bool FindInitialSimplex(int simplex[4]) const
		{
			using Math::Vector3;

			const int count = pointCount;
			const float minSeparation = 2.0f * tolerance;

			int lo[3] = { 0, 0, 0 };
			int hi[3] = { 0, 0, 0 };
			for (int i = 0; i < count; i++)
			{
				for (int k = 0; k < 3; k++)
				{
					if (P(i)[k] < P(lo[k])[k]) lo[k] = i;
					if (P(i)[k] > P(hi[k])[k]) hi[k] = i;
				}
			}

			int a = 0, b = 0;
			float best = 0.0f;
			for (int k = 0; k < 3; k++)
			{
				const float d = Vector3::DistanceSqr(P(lo[k]), P(hi[k]));
				if (d > best)
				{
					best = d;
					a = lo[k];
					b = hi[k];
				}
			}

			if (best < minSeparation * minSeparation)
				return false;

			const Vector3 line = (P(b) - P(a)) / std::sqrt(best);
			int c = -1;
			best = 0.0f;
			for (int i = 0; i < count; i++)
			{
				const float d = Vector3::Cross(P(i) - P(a), line).LengthSqr();
				if (d > best)
				{
					best = d;
					c = i;
				}
			}

			if (c < 0 || best < minSeparation * minSeparation)
				return false;

			Vector3 normal = Vector3::Cross(P(b) - P(a), P(c) - P(a));
			normal = normal / normal.Length();

			int d = -1;
			float bestAbs = 0.0f;
			float bestSigned = 0.0f;
			for (int i = 0; i < count; i++)
			{
				const float s = Vector3::Dot(normal, P(i) - P(a));
				if (std::abs(s) > bestAbs)
				{
					bestAbs = std::abs(s);
					bestSigned = s;
					d = i;
				}
			}

			if (d < 0 || bestAbs < minSeparation)
				return false;

			// The base must face away from the fourth point.
			if (bestSigned > 0.0f)
				std::swap(b, c);

			simplex[0] = a;
			simplex[1] = b;
			simplex[2] = c;
			simplex[3] = d;
			return true;
		}

		void BuildTetrahedron(const int simplex[4])
		{
			const int a = simplex[0], b = simplex[1], c = simplex[2], d = simplex[3];
			const int corners[4][3] = { { a, b, c }, { a, d, b }, { b, d, c }, { c, d, a } };

			faces.resize(4);
			for (int f = 0; f < 4; f++)
			{
				for (int k = 0; k < 3; k++)
					faces[f].v[k] = corners[f][k];

				SetPlane(faces[f]);
			}

			// Each edge's neighbour is the face with the same edge the other way round.
			for (int f = 0; f < 4; f++)
			{
				for (int e = 0; e < 3; e++)
				{
					const int from = faces[f].v[e];
					const int to = faces[f].v[(e + 1) % 3];

					for (int g = 0; g < 4; g++)
					{
						for (int k = 0; g != f && k < 3; k++)
						{
							if (faces[g].v[k] == to && faces[g].v[(k + 1) % 3] == from)
								faces[f].adjacent[e] = g;
						}
					}
				}
			}
		}

		// Marks the faces the eye sees, depth first from 'face', and collects the horizon counter-clockwise.
		void FindHorizon(int eye, int face, int enteredEdge)
		{
			faces[face].visited = iteration;
			faces[face].alive = false;
			visible.push_back(face);

			const int start = enteredEdge < 0 ? 0 : enteredEdge + 1;
			const int count = enteredEdge < 0 ? 3 : 2;

			for (int k = 0; k < count; k++)
			{
				const int e = (start + k) % 3;
				const int neighbour = faces[face].adjacent[e];

				if (faces[neighbour].visited == iteration)
					continue;

				const int neighbourEdge = EdgeTo(neighbour, face);

				if (Distance(neighbour, eye) > 0.0f)
					FindHorizon(eye, neighbour, neighbourEdge);
				else
					horizon.push_back({ faces[face].v[e], faces[face].v[(e + 1) % 3], neighbour, neighbourEdge });
			}
		}

		// Replaces the faces the eye sees with a cone from the horizon to the eye. Returns false, dropping the point,
		// when rounding made the visible faces something other than one loop.
		bool AddPoint(int eye, int face)
		{
			iteration++;
			horizon.clear();
			visible.clear();
			FindHorizon(eye, face, -1);

			const int n = (int)horizon.size();
			bool closed = n >= 3;
			for (int i = 0; closed && i < n; i++)
				closed = horizon[i].to == horizon[(i + 1) % n].from;

			if (!closed)
			{
				for (const int f : visible)
					faces[f].alive = true;

				RemoveConflict(face, eye);
				return false;
			}

			const int first = (int)faces.size();
			faces.resize(first + n);

			for (int i = 0; i < n; i++)
			{
				const HorizonEdge& h = horizon[i];
				Face& cone = faces[first + i];

				cone.v[0] = h.from;
				cone.v[1] = h.to;
				cone.v[2] = eye;
				cone.adjacent[0] = h.outside;
				cone.adjacent[1] = first + (i + 1) % n;
				cone.adjacent[2] = first + (i + n - 1) % n;
				SetPlane(cone);

				faces[h.outside].adjacent[h.outsideEdge] = first + i;
			}

			// The points in front of the removed faces go to the new ones, or are inside the hull now.
			for (const int f : visible)
			{
				for (const int p : faces[f].conflicts)
				{
					if (p != eye)
						AssignPoint(p, first, first + n);
				}

				faces[f].conflicts.clear();
				faces[f].conflicts.shrink_to_fit();
				faces[f].farthest = -1;
			}

			return true;
		}

		// The boundary of a group of triangles, as one counter-clockwise loop of point indices. Empty if it isn't one loop.
		std::vector<int> BoundaryLoop(const std::vector<int>& members, const std::vector<int>& group, int id) const
		{
			std::vector<std::pair<int, int>> edges;
			for (const int t : members)
			{
				for (int e = 0; e < 3; e++)
				{
					if (group[faces[t].adjacent[e]] != id)
						edges.push_back({ faces[t].v[e], faces[t].v[(e + 1) % 3] });
				}
			}

			std::vector<int> loop;
			if (edges.empty())
				return loop;

			loop.reserve(edges.size());
			int current = edges[0].first;

			for (size_t step = 0; step < edges.size(); step++)
			{
				loop.push_back(current);

				int next = -1;
				for (const auto& edge : edges)
				{
					if (edge.first == current)
					{
						next = edge.second;
						break;
					}
				}

				const bool last = step + 1 == edges.size();
				if (next < 0 || (next == loop[0]) != last)
					return {};

				current = next;
			}

			return loop;
		}

		// Merges neighbouring triangles within the tolerance of one plane into polygons, measured against the largest triangle's
		// plane so flat regions can't drift around a curve. Then drops the vertices left on a straight edge between two polygons.
		bool MergeFaces(ConvexHullDescription& out) const
		{
			using Math::Vector3;

			std::vector<int> triangles;
			for (int f = 0; f < (int)faces.size(); f++)
			{
				if (faces[f].alive)
					triangles.push_back(f);
			}

			std::vector<float> areas(faces.size(), 0.0f);
			for (const int t : triangles)
				areas[t] = Area(t);

			std::sort(triangles.begin(), triangles.end(), [&](int a, int b) { return areas[a] > areas[b]; });

			std::vector<int> group(faces.size(), -1);
			std::vector<std::vector<int>> loops;
			std::vector<int> members;
			std::vector<int> stack;
			int groupCount = 0;

			for (const int seed : triangles)
			{
				if (group[seed] >= 0)
					continue;

				const int id = groupCount++;
				const Vector3 normal = faces[seed].normal;
				const float offset = faces[seed].offset;

				members.clear();
				stack.assign(1, seed);
				group[seed] = id;

				while (!stack.empty())
				{
					const int t = stack.back();
					stack.pop_back();
					members.push_back(t);

					for (int e = 0; e < 3; e++)
					{
						const int other = faces[t].adjacent[e];
						if (group[other] >= 0)
							continue;

						bool flat = true;
						for (int k = 0; flat && k < 3; k++)
							flat = std::abs(Vector3::Dot(normal, P(faces[other].v[k])) - offset) <= tolerance;

						// Slivers have no reliable normal of their own: their corners decide.
						const bool sliver = areas[other] <= tolerance * tolerance;

						if (flat && (sliver || Vector3::Dot(normal, faces[other].normal) > 0.0f))
						{
							group[other] = id;
							stack.push_back(other);
						}
					}
				}

				std::vector<int> loop = BoundaryLoop(members, group, id);
				if (!loop.empty())
				{
					loops.push_back(std::move(loop));
					continue;
				}

				// Not one loop: keep the triangles as they are.
				for (const int t : members)
					loops.push_back({ faces[t].v[0], faces[t].v[1], faces[t].v[2] });
			}

			// A vertex in fewer than 3 faces lies on a straight edge between two of them.
			std::vector<int> faceCount(pointCount, 0);
			for (const auto& loop : loops)
			{
				for (const int v : loop)
					faceCount[v]++;
			}

			for (auto& loop : loops)
				loop.erase(std::remove_if(loop.begin(), loop.end(), [&](int v) { return faceCount[v] < 3; }), loop.end());

			loops.erase(std::remove_if(loops.begin(), loops.end(), [](const std::vector<int>& loop) { return loop.size() < 3; }), loops.end());

			if (loops.size() < 4)
				return false;

			std::vector<int> remap(pointCount, -1);
			for (const auto& loop : loops)
			{
				out.faceVertexCounts.push_back((uint8_t)loop.size());

				for (const int v : loop)
				{
					if (remap[v] < 0)
					{
						remap[v] = (int)out.vertices.size();
						out.vertices.push_back(P(v));
					}

					out.faceIndices.push_back((uint8_t)remap[v]);
				}
			}

			return true;
		}
	};
}