#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxBox.h>
#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>
#include <Quanta/Shapes/Box.h>

#include <algorithm>
#include <cfloat>

namespace Quanta
{
	inline bool TestMeshTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal,
		const Box& box, const Math::Pose& pose, float margin, ContactManifold& out)
	{
		using Math::Vector3;
		using namespace BoxBoxDetail;

		out.pointCount = 0;

		// Everything in the box's frame: centered at the origin, axis aligned.
		const Vector3 v[3] = { pose.WorldToLocal(a), pose.WorldToLocal(b), pose.WorldToLocal(c) };
		const Vector3 n = pose.DirectionWorldToLocal(faceNormal);
		const Vector3 axes[3] = { Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f) };
		const float e[3] = { box.halfExtents.x, box.halfExtents.y, box.halfExtents.z };

		// We use one-sided triangles, so check that the box's center is above the triangle.
		const float centerHeight = -Vector3::Dot(v[0], n);
		if (centerHeight < 0.0f)
			return false;

		// How far the box reaches along a unit direction, from its center.
		auto reach = [&](const Vector3& L)
			{
				return e[0] * std::abs(L.x) + e[1] * std::abs(L.y) + e[2] * std::abs(L.z);
			};

		const Vector3 centroid = (v[0] + v[1] + v[2]) / 3.0f;

		// The axis where they overlap least, and its normal from the triangle towards the box.
		// 0: the triangle's face, 1-3: the box's faces, 4-12: box axis k with triangle edge j (4 + 3k + j).
		int bestAxis = 0;
		float bestSeparation = centerHeight - reach(n);
		Vector3 bestNormal = n;

		if (bestSeparation > margin)
			return false;

		// The triangle's face is preferred, then the box's faces, unless another axis is clearly better: faces give stable points.
		constexpr float kFaceTolerance = 1e-3f;
		constexpr float kEdgeTolerance = 5e-3f;

		// The box's faces.
		for (int k = 0; k < 3; k++)
		{
			const float pMin = std::min({ v[0][k], v[1][k], v[2][k] });
			const float pMax = std::max({ v[0][k], v[1][k], v[2][k] });

			const bool triangleOnPlus = centroid[k] > 0.0f;
			const float separation = triangleOnPlus ? pMin - e[k] : -e[k] - pMax;

			if (separation > margin)
				return false;

			// Pushing the box through the triangle's back: not a contact direction.
			const Vector3 normal = triangleOnPlus ? -axes[k] : axes[k];
			if (Vector3::Dot(normal, n) < 0.0f)
				continue;

			if (separation > bestSeparation + kFaceTolerance)
			{
				bestSeparation = separation;
				bestAxis = 1 + k;
				bestNormal = normal;
			}
		}

		// Edge pairs.
		const Vector3 edges[3] = { v[1] - v[0], v[2] - v[1], v[0] - v[2] };

		for (int k = 0; k < 3; k++)
		{
			for (int j = 0; j < 3; j++)
			{
				Vector3 L = Vector3::Cross(axes[k], edges[j]);
				const float length = L.Length();

				// Parallel: the face axes already cover this direction.
				if (length < 1e-6f * edges[j].Length())
					continue;

				L = L / length;

				const float p0 = Vector3::Dot(v[0], L);
				const float p1 = Vector3::Dot(v[1], L);
				const float p2 = Vector3::Dot(v[2], L);
				const float pMin = std::min({ p0, p1, p2 });
				const float pMax = std::max({ p0, p1, p2 });
				const float r = reach(L);

				const bool triangleOnPlus = Vector3::Dot(centroid, L) > 0.0f;
				const float separation = triangleOnPlus ? pMin - r : -r - pMax;

				if (separation > margin)
					return false;

				const Vector3 normal = triangleOnPlus ? -L : L;
				if (Vector3::Dot(normal, n) < 0.0f)
					continue;

				if (separation > bestSeparation + kEdgeTolerance)
				{
					bestSeparation = separation;
					bestAxis = 4 + 3 * k + j;
					bestNormal = normal;
				}
			}
		}

		const Vector3& N = bestNormal;

		// The points found, in the box's frame: midway between the surfaces, how deep, and the feature id.
		Vector3 points[8];
		float depths[8];
		uint16_t ids[8];
		int count = 0;

		// The triangle feature at a point on (or next to) the triangle.
		auto triangleFeature = [&](const Vector3& p)
			{
				Vector3 bar;
				Math::ClosestPointOnTriangle(p, v[0], v[1], v[2], bar);
				return TriangleFeature::FromBarycentric(bar);
			};

		constexpr uint16_t kCorners[3] = { TriangleFeature::Vertex0, TriangleFeature::Vertex1, TriangleFeature::Vertex2 };
		constexpr uint16_t kEdges[3] = { TriangleFeature::Edge0, TriangleFeature::Edge1, TriangleFeature::Edge2 };

		// The triangle feature of a point made by clipping the triangle, from its clip id
		auto clippedTriangleFeature = [&](uint8_t id)
			{
				if (id < 16)
					return kCorners[id];

				const int tag = (id - 16) / 4;
				return tag < 3 ? kEdges[tag] : TriangleFeature::Face;
			};

		if (bestAxis == 0)
		{
			// ------ The triangle's face: the box's face that faces it most, clipped to the triangle ------
			int k = 0;
			for (int i = 1; i < 3; i++)
				if (std::abs(n[i]) > std::abs(n[k]))
					k = i;

			// The face on the side towards the triangle: against the normal.
			const float side = n[k] > 0.0f ? -1.0f : 1.0f;
			const int u = (k + 1) % 3;
			const int w = (k + 2) % 3;

			const Vector3 center = (side * e[k]) * axes[k];
			const Vector3 eu = e[u] * axes[u];
			const Vector3 ew = e[w] * axes[w];

			Vector3 polygon[8] = { center + eu + ew, center - eu + ew, center - eu - ew, center + eu - ew };
			uint8_t polygonIds[8] = { 0, 1, 2, 3 };
			uint8_t polygonTags[8] = { 0, 1, 2, 3 };
			Vector3 clipped[8];
			uint8_t clippedIds[8];
			uint8_t clippedTags[8];
			int polygonCount = 4;

			// Keep the inner side of each edge's plane: dot(p, inward) >= dot(corner, inward).
			for (int j = 0; j < 3 && polygonCount > 0; j++)
			{
				const Vector3 inward = Vector3::Cross(n, edges[j]);
				polygonCount = ClipPolygon(polygon, polygonIds, polygonTags, polygonCount, -inward, -Vector3::Dot(v[j], inward), j, clipped, clippedIds, clippedTags);

				std::copy(clipped, clipped + polygonCount, polygon);
				std::copy(clippedIds, clippedIds + polygonCount, polygonIds);
				std::copy(clippedTags, clippedTags + polygonCount, polygonTags);
			}

			const uint16_t boxFace = (uint16_t)(k * 2 + (side > 0.0f ? 1 : 0));

			for (int i = 0; i < polygonCount; i++)
			{
				const float height = Vector3::Dot(polygon[i] - v[0], n);
				if (height > margin)
					continue;

				const Vector3 onTriangle = polygon[i] - height * n;
				points[count] = 0.5f * (polygon[i] + onTriangle);
				depths[count] = -height;
				ids[count] = (uint16_t)(triangleFeature(onTriangle) | (polygonIds[i] << 3) | (boxFace << 9));
				count++;
			}
		}
		else if (bestAxis <= 3)
		{
			// ------ A box face: the triangle clipped to it ------
			const int k = bestAxis - 1;
			const int u = (k + 1) % 3;
			const int w = (k + 2) % 3;

			Vector3 polygon[8] = { v[0], v[1], v[2] };
			uint8_t polygonIds[8] = { 0, 1, 2 };
			uint8_t polygonTags[8] = { 0, 1, 2 };
			Vector3 clipped[8];
			uint8_t clippedIds[8];
			uint8_t clippedTags[8];
			int polygonCount = 3;

			polygonCount = ClipPolygon(polygon, polygonIds, polygonTags, polygonCount, axes[u], e[u], 0, clipped, clippedIds, clippedTags);
			polygonCount = ClipPolygon(clipped, clippedIds, clippedTags, polygonCount, -axes[u], e[u], 1, polygon, polygonIds, polygonTags);
			polygonCount = ClipPolygon(polygon, polygonIds, polygonTags, polygonCount, axes[w], e[w], 2, clipped, clippedIds, clippedTags);
			polygonCount = ClipPolygon(clipped, clippedIds, clippedTags, polygonCount, -axes[w], e[w], 3, polygon, polygonIds, polygonTags);

			// The box's face towards the triangle has the outward normal -N.
			const uint16_t boxFace = (uint16_t)(k * 2 + (N[k] < 0.0f ? 1 : 0));

			for (int i = 0; i < polygonCount; i++)
			{
				// How far past the box's face, outwards: negative inside the box.
				const float height = -Vector3::Dot(polygon[i], N) - e[k];
				if (height > margin)
					continue;

				const Vector3 onBox = polygon[i] + height * N;
				points[count] = 0.5f * (polygon[i] + onBox);
				depths[count] = -height;
				ids[count] = (uint16_t)(clippedTriangleFeature(polygonIds[i]) | (polygonIds[i] << 3) | (boxFace << 9) | (1u << 12));
				count++;
			}
		}
		else
		{
			// ------ Two edges: one point ------
			const int k = (bestAxis - 4) / 3;
			const int j = (bestAxis - 4) % 3;

			// The box's edge along axis k that lies furthest towards the triangle.
			Vector3 edgeCenter = Vector3::Zero();
			uint16_t edgeBits = 0;
			for (int m = 0; m < 3; m++)
			{
				if (m == k)
					continue;

				const bool positive = -N[m] >= 0.0f;
				edgeCenter += (positive ? e[m] : -e[m]) * axes[m];
				edgeBits |= (uint16_t)((positive ? 1 : 0) << m);
			}

			const Vector3 half = e[k] * axes[k];

			float s, t;
			Vector3 onBox, onTriangle;
			Math::ClosestPointsOfLineSegments(edgeCenter - half, edgeCenter + half, v[j], v[(j + 1) % 3], s, t, onBox, onTriangle);

			// When the edges are apart, the real gap runs between the closest points, not along the axis.
			Vector3 normal = N;
			const Vector3 between = onBox - onTriangle;
			const float gap = between.Length();
			if (gap > 1e-6f && Vector3::Dot(between, normal) > 0.0f)
				normal = between / gap;

			bestNormal = normal;
			points[0] = 0.5f * (onBox + onTriangle);
			depths[0] = Vector3::Dot(onTriangle - onBox, normal);
			// On edge j, or at one of its ends.
			const uint16_t feature = t <= 0.0f ? kCorners[j] : t >= 1.0f ? kCorners[(j + 1) % 3] : kEdges[j];

			ids[0] = (uint16_t)(feature | ((k | (edgeBits << 2)) << 3) | (2u << 12));
			count = 1;
		}

		if (count == 0)
			return false;

		// Up to 4: the clipping can make up to 7.
		int kept[8];
		const int keptCount = ReducePoints(points, depths, count, bestNormal, kept);

		// Back to the mesh's space.
		out.normal = pose.rotation.Rotate(bestNormal);
		for (int i = 0; i < keptCount; i++)
		{
			out.points[i].point = pose.LocalToWorld(points[kept[i]]);
			out.points[i].depth = depths[kept[i]];
			out.points[i].featureId = ids[kept[i]];
		}
		out.pointCount = keptCount;

		return true;
	}
}