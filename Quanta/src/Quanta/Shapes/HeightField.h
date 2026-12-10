#pragma once

#include <Quanta/Shapes/HeightFieldDescription.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>

#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>

#include <Quanta/Shapes/RayShapeHit.h>

#include <vector>
#include <cstdint>
#include <cmath>
#include <Quanta/Diagnostics/Assert.h>
#include <algorithm>
#include <type_traits>

namespace Quanta
{
	// Static grid of heights. Two triangles per cell, split along the same diagonal: triangle t is cell t / 2, half t % 2.
	// Cell corners: p00 = (x, z), p10 = (x + 1, z), p01 = (x, z + 1), p11 = (x + 1, z + 1).
	// Half 0: p00, p01, p10. Half 1: p10, p01, p11. Both counter-clockwise from above. Edge e is corner e to corner e + 1.
	struct HeightField
	{
		static constexpr ShapeType Type = ShapeType::HeightField;
		static constexpr ShapeCategory Category = ShapeCategory::NonConvex;

		uint32_t countX = 0;
		uint32_t countZ = 0;
		std::vector<float> heights;         // Scaled: local space heights
		std::vector<uint8_t> holes;         // Per cell, empty when there are none
		std::vector<uint8_t> activeEdges;   // Per triangle: bit e set when edge e is active
		Math::Vector3 scale = Math::Vector3(1.0f, 1.0f, 1.0f);
		float activeEdgeCosThreshold = 0.996195f;
		Math::Bounds localBounds;

		HeightField() = default;

		HeightField(const HeightFieldDescription& desc)
			: countX((uint32_t)desc.countX), countZ((uint32_t)desc.countZ), holes(desc.holes), scale(desc.scale),
			activeEdgeCosThreshold(std::cos(desc.activeEdgeAngle))
		{
			QT_ASSERT(countX >= 2 && countZ >= 2, "Height field: needs at least 2 samples along each axis");
			QT_ASSERT(desc.heights.size() == (size_t)countX * countZ, "Height field: needs countX * countZ heights");
			QT_ASSERT((holes.empty() || holes.size() == (size_t)CellsX() * CellsZ()), "Height field: holes are one per cell");

			heights.resize(desc.heights.size());
			for (size_t i = 0; i < heights.size(); i++)
				heights[i] = desc.heights[i] * scale.y;

			FindBounds();
			FindActiveEdges();
		}

		HeightFieldDescription ToDescription() const
		{
			HeightFieldDescription desc;
			desc.countX = (int)countX;
			desc.countZ = (int)countZ;
			desc.scale = scale;
			desc.holes = holes;
			desc.activeEdgeAngle = std::acos(activeEdgeCosThreshold);

			desc.heights.resize(heights.size());
			for (size_t i = 0; i < heights.size(); i++)
				desc.heights[i] = heights[i] / scale.y;
			return desc;
		}

		uint32_t CellsX() const { return countX - 1; }
		uint32_t CellsZ() const { return countZ - 1; }
		uint32_t TriangleCount() const { return 2 * CellsX() * CellsZ(); }

		bool IsHole(uint32_t cell) const { return !holes.empty() && holes[cell] != 0; }

		Math::Vector3 Sample(uint32_t x, uint32_t z) const
		{
			return Math::Vector3((float)x * scale.x, heights[z * countX + x], (float)z * scale.z);
		}

		// The sample indices (z * countX + x) of triangle t's corners.
		void TriangleVertices(uint32_t t, uint32_t& i0, uint32_t& i1, uint32_t& i2) const
		{
			const uint32_t cell = t >> 1;
			const uint32_t x = cell % CellsX();
			const uint32_t z = cell / CellsX();

			const uint32_t p00 = z * countX + x;
			const uint32_t p10 = p00 + 1;
			const uint32_t p01 = p00 + countX;
			const uint32_t p11 = p01 + 1;

			if ((t & 1) == 0) { i0 = p00; i1 = p01; i2 = p10; }
			else { i0 = p10; i1 = p01; i2 = p11; }
		}

		Math::Vector3 Vertex(uint32_t index) const
		{
			return Sample(index % countX, index / countX);
		}

		bool HasTriangle(uint32_t t) const { return !IsHole(t >> 1); } // false for holes.

		void GetTriangle(uint32_t t, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
		{
			uint32_t i0, i1, i2;
			TriangleVertices(t, i0, i1, i2);
			a = Vertex(i0);
			b = Vertex(i1);
			c = Vertex(i2);
		}

		// Unit, up out of the front face. Computed: storing it would cost 12 bytes per triangle.
		Math::Vector3 TriangleNormal(uint32_t t) const
		{
			Math::Vector3 a, b, c;
			GetTriangle(t, a, b, c);
			return Math::Vector3::Cross(b - a, c - a).Normalized();
		}

		bool IsEdgeActive(uint32_t t, int edge) const { return (activeEdges[t] >> edge) & 1; }

		bool IsFeatureActive(uint32_t t, uint16_t feature) const
		{
			switch (feature & TriangleFeature::Mask)
			{
			case TriangleFeature::Face:    return true;
			case TriangleFeature::Edge0:   return IsEdgeActive(t, 0);
			case TriangleFeature::Edge1:   return IsEdgeActive(t, 1);
			case TriangleFeature::Edge2:   return IsEdgeActive(t, 2);
			case TriangleFeature::Vertex0: return IsEdgeActive(t, 0) || IsEdgeActive(t, 2);
			case TriangleFeature::Vertex1: return IsEdgeActive(t, 0) || IsEdgeActive(t, 1);
			case TriangleFeature::Vertex2: return IsEdgeActive(t, 1) || IsEdgeActive(t, 2);
			default:                       return true;
			}
		}

		// The world bounds: the local bounds turned by the pose, as a box.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			const Math::Vector3 center = worldPose.LocalToWorld(localBounds.Center());
			const Math::Vector3 half = 0.5f * (localBounds.max - localBounds.min);

			const Math::Vector3 ax = worldPose.rotation.Rotate(Math::Vector3(half.x, 0.0f, 0.0f));
			const Math::Vector3 ay = worldPose.rotation.Rotate(Math::Vector3(0.0f, half.y, 0.0f));
			const Math::Vector3 az = worldPose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, half.z));

			const Math::Vector3 r(
				std::abs(ax.x) + std::abs(ay.x) + std::abs(az.x),
				std::abs(ax.y) + std::abs(ay.y) + std::abs(az.y),
				std::abs(ax.z) + std::abs(ay.z) + std::abs(az.z));

			return Math::Bounds::FromMinMax(center - r, center + r);
		}

		// Calls f(triangle) for the triangles of every cell under the local-space bounds whose heights reach them.
		// f may return false to stop.
		// TODO: a min/max height tree over the cells, if large queries show up in the profiler.
		template <typename F>
		void QueryTriangles(const Math::Bounds& localQuery, F&& f) const
		{
			const float extentX = (float)CellsX() * scale.x;
			const float extentZ = (float)CellsZ() * scale.z;

			if (localQuery.max.x < 0.0f || localQuery.max.z < 0.0f || localQuery.min.x > extentX || localQuery.min.z > extentZ)
				return;
			if (localQuery.max.y < localBounds.min.y || localQuery.min.y > localBounds.max.y)
				return;

			const uint32_t x0 = CellIndex(localQuery.min.x, scale.x, CellsX());
			const uint32_t x1 = CellIndex(localQuery.max.x, scale.x, CellsX());
			const uint32_t z0 = CellIndex(localQuery.min.z, scale.z, CellsZ());
			const uint32_t z1 = CellIndex(localQuery.max.z, scale.z, CellsZ());

			for (uint32_t z = z0; z <= z1; z++)
			{
				for (uint32_t x = x0; x <= x1; x++)
				{
					const uint32_t cell = z * CellsX() + x;
					if (IsHole(cell))
						continue;

					const uint32_t p00 = z * countX + x;
					const float h00 = heights[p00], h10 = heights[p00 + 1], h01 = heights[p00 + countX], h11 = heights[p00 + countX + 1];
					const float low = std::min(std::min(h00, h10), std::min(h01, h11));
					const float high = std::max(std::max(h00, h10), std::max(h01, h11));
					if (localQuery.max.y < low || localQuery.min.y > high)
						continue;

					if (!Call(f, 2 * cell) || !Call(f, 2 * cell + 1))
						return;
				}
			}
		}

		// The nearest front face the ray hits. Walks the cells under the ray in order (2D DDA).
		// TODO: skip cells by their height range, if long rays over large fields show up in the profiler.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			// In the field's space. Only turned and moved, so distances stay the same.
			const Vector3 origin = worldPose.WorldToLocal(r.origin);
			const Vector3 direction = worldPose.DirectionWorldToLocal(r.direction);

			// The part of the ray inside the bounds.
			float tEnter = 0.0f;
			float tExit = r.distance;

			auto clip = [&](float o, float d, float low, float high)
				{
					if (std::abs(d) < 1e-12f)
						return o >= low && o <= high;

					float t0 = (low - o) / d;
					float t1 = (high - o) / d;
					if (t0 > t1)
						std::swap(t0, t1);

					tEnter = std::max(tEnter, t0);
					tExit = std::min(tExit, t1);
					return tEnter <= tExit;
				};

			if (!clip(origin.x, direction.x, localBounds.min.x, localBounds.max.x) ||
				!clip(origin.y, direction.y, localBounds.min.y, localBounds.max.y) ||
				!clip(origin.z, direction.z, localBounds.min.z, localBounds.max.z))
				return false;

			// The cell where the ray enters, and the distances to the next cell line along x and along z.
			const Vector3 start = origin + tEnter * direction;
			int x = (int)CellIndex(start.x, scale.x, CellsX());
			int z = (int)CellIndex(start.z, scale.z, CellsZ());

			const int stepX = direction.x > 0.0f ? 1 : -1;
			const int stepZ = direction.z > 0.0f ? 1 : -1;

			const bool alongX = std::abs(direction.x) > 1e-12f;
			const bool alongZ = std::abs(direction.z) > 1e-12f;

			float tNextX = alongX ? ((float)(x + (stepX > 0 ? 1 : 0)) * scale.x - origin.x) / direction.x : INFINITY;
			float tNextZ = alongZ ? ((float)(z + (stepZ > 0 ? 1 : 0)) * scale.z - origin.z) / direction.z : INFINITY;
			const float tDeltaX = alongX ? scale.x / std::abs(direction.x) : INFINITY;
			const float tDeltaZ = alongZ ? scale.z / std::abs(direction.z) : INFINITY;

			while (true)
			{
				const uint32_t cell = (uint32_t)z * CellsX() + (uint32_t)x;

				if (!IsHole(cell))
				{
					bool found = false;
					float best = tExit;

					for (uint32_t t = 2 * cell; t < 2 * cell + 2; t++)
					{
						Vector3 a, b, c;
						GetTriangle(t, a, b, c);

						float distance, u, v;
						if (!Math::RaycastTriangleFront(origin, direction, a, b, c, best, distance, u, v))
							continue;

						best = distance;
						found = true;

						outHit.distance = distance;
						outHit.worldPosition = r.origin + distance * r.direction;
						outHit.worldNormal = worldPose.DirectionLocalToWorld(TriangleNormal(t));
						outHit.index = (int)t;
						outHit.barycentric = Vector3(1.0f - u - v, u, v);
					}

					if (found)
						return true;
				}

				// The next cell: across whichever cell line the ray reaches first.
				if (tNextX < tNextZ)
				{
					if (tNextX > tExit)
						return false;

					x += stepX;
					if (x < 0 || x >= (int)CellsX())
						return false;
					tNextX += tDeltaX;
				}
				else
				{
					if (tNextZ > tExit)
						return false;

					z += stepZ;
					if (z < 0 || z >= (int)CellsZ())
						return false;
					tNextZ += tDeltaZ;
				}
			}
		}

		// Every triangle of the cells under the whole swept box. Lowering maxT doesn't skip any yet.
		// TODO: walk the cells along the sweep (2D DDA, as Raycast does).
		template <typename F>
		void SweepTriangles(const Math::Bounds& localBox, const Math::Vector3& direction, float maxT, F&& f) const
		{
			const Math::Vector3 end = maxT * direction;
			const Math::Vector3 lo(
				std::min(localBox.min.x, localBox.min.x + end.x), std::min(localBox.min.y, localBox.min.y + end.y), std::min(localBox.min.z, localBox.min.z + end.z));
			const Math::Vector3 hi(
				std::max(localBox.max.x, localBox.max.x + end.x), std::max(localBox.max.y, localBox.max.y + end.y), std::max(localBox.max.z, localBox.max.z + end.z));

			float t = maxT;
			QueryTriangles(Math::Bounds::FromMinMax(lo, hi), [&](uint32_t triangle) { f(triangle, t); });
		}

	private:
		// f may return void (never stops) or bool (false stops).
		template <typename F>
		static bool Call(F& f, uint32_t t)
		{
			if constexpr (std::is_same_v<decltype(f(t)), bool>)
				return f(t);
			else
			{
				f(t);
				return true;
			}
		}

		static uint32_t CellIndex(float coordinate, float spacing, uint32_t cells)
		{
			const float cell = std::floor(coordinate / spacing);
			return (uint32_t)std::clamp(cell, 0.0f, (float)(cells - 1));
		}

		// The heights of the cells that have triangles.
		void FindBounds()
		{
			float low = INFINITY, high = -INFINITY;

			for (uint32_t z = 0; z < CellsZ(); z++)
			{
				for (uint32_t x = 0; x < CellsX(); x++)
				{
					if (IsHole(z * CellsX() + x))
						continue;

					const uint32_t p00 = z * countX + x;
					for (const uint32_t i : { p00, p00 + 1, p00 + countX, p00 + countX + 1 })
					{
						low = std::min(low, heights[i]);
						high = std::max(high, heights[i]);
					}
				}
			}

			if (low > high)
				low = high = 0.0f;   // All holes: an empty slab, nothing to hit

			localBounds = Math::Bounds::FromMinMax(Math::Vector3(0.0f, low, 0.0f),
				Math::Vector3((float)CellsX() * scale.x, high, (float)CellsZ() * scale.z));
		}

		// Each edge against the triangle across it. The neighbours are implicit in the grid:
		// half 0: edge 0 (x side) -> the cell at x - 1, half 1, edge 2. Edge 1 (diagonal) -> half 1, edge 0. Edge 2 (z side) -> the cell at z - 1, half 1, edge 1.
		// half 1: edge 0 (diagonal) -> half 0, edge 1. Edge 1 (z + 1 side) -> the cell at z + 1, half 0, edge 2. Edge 2 (x + 1 side) -> the cell at x + 1, half 0, edge 0.
		// Edges on the border or next to a hole are open: active.
		void FindActiveEdges()
		{
			activeEdges.assign(TriangleCount(), 0b111);

			for (uint32_t z = 0; z < CellsZ(); z++)
			{
				for (uint32_t x = 0; x < CellsX(); x++)
				{
					const uint32_t cell = z * CellsX() + x;
					if (IsHole(cell))
						continue;

					const uint32_t t0 = 2 * cell;
					const uint32_t t1 = t0 + 1;

					// Each shared edge once: the diagonal, and the edges towards x + 1 and z + 1.
					UpdateEdge(t0, 1, t1, 0);

					if (x + 1 < CellsX() && !IsHole(cell + 1))
						UpdateEdge(t1, 2, 2 * (cell + 1), 0);

					if (z + 1 < CellsZ() && !IsHole(cell + CellsX()))
						UpdateEdge(t1, 1, 2 * (cell + CellsX()), 2);
				}
			}
		}

		// Clears the edge on both triangles when it's flat or concave. The same test as the triangle mesh.
		void UpdateEdge(uint32_t tA, int edgeA, uint32_t tB, int edgeB)
		{
			using Math::Vector3;

			const Vector3 nA = TriangleNormal(tA);
			const Vector3 nB = TriangleNormal(tB);
			const float cosAngle = Vector3::Dot(nA, nB);

			uint32_t a[3], b[3];
			TriangleVertices(tA, a[0], a[1], a[2]);
			TriangleVertices(tB, b[0], b[1], b[2]);

			// Convex when B's far corner lies below A's plane.
			const Vector3 edgeStart = Vertex(a[edgeA]);
			const Vector3 farCorner = Vertex(b[(edgeB + 2) % 3]);
			const bool convex = Vector3::Dot(nA, farCorner - edgeStart) < 0.0f;

			if (convex && cosAngle < activeEdgeCosThreshold)
				return;

			activeEdges[tA] &= (uint8_t)~(1u << edgeA);
			activeEdges[tB] &= (uint8_t)~(1u << edgeB);
		}
	};
}