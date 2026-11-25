#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxBox.h>
#include <Quanta/Collisions/NarrowPhase/Tests/HullSat.h>
#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>
#include <Quanta/Shapes/ConvexHull.h>

#include <algorithm>
#include <cfloat>
#include <cmath>

namespace Quanta
{
	namespace HullMeshDetail
	{
		constexpr float kTieSlope = 0.01f;           // Depth bonus per metre along the tie axis: 1 cm across a metre
		constexpr float kSpeculativeSide = 0.5f;     // Speculative points count half when picking the sides

		// The deepest point (near ties broken along a fixed axis, so the choice holds from step to step), the farthest from it, then
		// the farthest on each side of the line through those two. Partly inspired by bepuphysics2's convex manifold reduction.
		inline int ReducePoints(const Math::Vector3* points, const float* depths, int count, const Math::Vector3& normal, int* kept)
		{
			using Math::Vector3;

			if (count <= 4)
			{
				for (int i = 0; i < count; i++)
					kept[i] = i;
				return count;
			}

			Vector3 centroid = Vector3::Zero();
			for (int i = 0; i < count; i++)
				centroid += points[i];
			centroid = centroid / (float)count;

			// Only touching points get the tie bonus, so a speculative one never wins over one that touches.
			const Vector3 tieAxis(0.26726124f, 0.53452248f, 0.80178373f);   // (1, 2, 3), unit: skewed, so it's never along a common normal

			int first = 0;
			float bestScore = -FLT_MAX;
			for (int i = 0; i < count; i++)
			{
				const float score = depths[i] >= 0.0f ? depths[i] + kTieSlope * Vector3::Dot(points[i] - centroid, tieAxis) : depths[i];
				if (score > bestScore)
				{
					bestScore = score;
					first = i;
				}
			}

			int second = -1;
			float farthestSqr = 0.0f;
			for (int i = 0; i < count; i++)
			{
				const float distanceSqr = (points[i] - points[first]).LengthSqr();
				if (i != first && distanceSqr > farthestSqr)
				{
					farthestSqr = distanceSqr;
					second = i;
				}
			}

			int keptCount = 0;
			kept[keptCount++] = first;
			if (second < 0 || farthestSqr < 1e-12f)
				return keptCount;

			kept[keptCount++] = second;

			// Signed area of each point with the line, around the normal: one point from each side.
			const Vector3 line = points[second] - points[first];
			const float minimumArea = 1e-3f * farthestSqr;

			int negative = -1;
			int positive = -1;
			float mostNegative = -minimumArea;
			float mostPositive = minimumArea;
			for (int i = 0; i < count; i++)
			{
				if (i == first || i == second)
					continue;

				float area = Vector3::Dot(Vector3::Cross(line, points[i] - points[first]), normal);
				if (depths[i] < 0.0f)
					area *= kSpeculativeSide;

				if (area < mostNegative) { mostNegative = area; negative = i; }
				if (area > mostPositive) { mostPositive = area; positive = i; }
			}

			if (negative >= 0)
				kept[keptCount++] = negative;
			if (positive >= 0)
				kept[keptCount++] = positive;

			return keptCount;
		}
	}

	// One-sided SAT in the hull's space: the triangle's face, the hull's faces, and hull edges against triangle edges on the front quarter
	// of each triangle edge's Gauss arc. Then a face clipped to the other, or the closest points of two edges.
	inline bool TestMeshTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal,
		const ConvexHull& hull, const Math::Pose& pose, float margin, ContactManifold& out)
	{
		using Math::Vector3;
		using namespace HullSatDetail;

		out.pointCount = 0;

		const Vector3 v[3] = { pose.WorldToLocal(a), pose.WorldToLocal(b), pose.WorldToLocal(c) };
		const Vector3 n = pose.DirectionWorldToLocal(faceNormal);

		// We use one-sided triangles, so check that the hull's centre is above the triangle.
		if (Vector3::Dot(v[0], n) > 0.0f)
			return false;

		auto corner = [](int j) { return (uint16_t)(1u << j); };
		auto edgeFeature = [&](int j) { return (uint16_t)(corner(j) | corner((j + 1) % 3)); };

		// The triangle's face.
		bool hullFace = false;
		int bestFace = -1;
		float bestSeparation = Vector3::Dot(n, hull.vertices[hull.Support(-n)]) - Vector3::Dot(n, v[0]);
		Vector3 bestNormal = n;   // From the triangle towards the hull

		if (bestSeparation > margin)
			return false;

		// The hull's faces: the triangle's lowest corner below each.
		for (int f = 0; f < hull.FaceCount(); f++)
		{
			const ConvexHull::Plane& plane = hull.planes[f];
			const float separation = std::min({ Vector3::Dot(plane.normal, v[0]), Vector3::Dot(plane.normal, v[1]), Vector3::Dot(plane.normal, v[2]) }) - plane.offset;

			if (separation > margin)
				return false;

			// Pushing the hull through the triangle's back: not a contact direction.
			if (Vector3::Dot(plane.normal, n) > 0.0f)
				continue;

			if (separation > bestSeparation + kFaceBias)
			{
				bestSeparation = separation;
				hullFace = true;
				bestFace = f;
				bestNormal = -plane.normal;
			}
		}

		// Each triangle edge, and its outward normal in the triangle's plane.
		Vector3 edges[3];
		Vector3 outward[3];
		for (int j = 0; j < 3; j++)
		{
			edges[j] = v[(j + 1) % 3] - v[j];
			const Vector3 side = Vector3::Cross(edges[j], n);
			outward[j] = side / side.Length();
		}

		// Hull edges against triangle edges, where they make a face of the Minkowski difference.
		int edgeHull = -1;
		int edgeTriangle = -1;
		float edgeSeparation = -FLT_MAX;
		Vector3 edgeAxis;

		for (int e = 0; e < (int)hull.edges.size(); e += 2)
		{
			const Vector3& p2 = hull.EdgeStart(e);
			const Vector3 e2 = hull.EdgeEnd(e) - p2;
			const Vector3 u2 = -hull.planes[hull.edges[e].face].normal;
			const Vector3 w2 = -hull.planes[hull.edges[e + 1].face].normal;
			const Vector3 w2xu2 = Vector3::Cross(w2, u2);
			const float e2LengthSqr = e2.LengthSqr();

			for (int j = 0; j < 3; j++)
			{
				// Only the front quarter of the edge's arc, from the face normal to the edge's outward normal.
				if (!IsMinkowskiFace(n, outward[j], Vector3::Cross(outward[j], n), u2, w2, w2xu2))
					continue;

				Vector3 axis = Vector3::Cross(edges[j], e2);
				const float length = axis.Length();
				if (length < kParallel * std::sqrt(edges[j].LengthSqr() * e2LengthSqr))
					continue;

				axis = axis / length;

				// Out of the triangle: towards the middle of the arc.
				if (Vector3::Dot(axis, n + outward[j]) < 0.0f)
					axis = -axis;

				const float separation = Vector3::Dot(axis, p2 - v[j]);

				if (separation > margin)
					return false;

				if (separation > edgeSeparation)
				{
					edgeSeparation = separation;
					edgeHull = e;
					edgeTriangle = j;
					edgeAxis = axis;
				}
			}
		}

		// ------ Two edges: one point ------
		if (edgeHull >= 0 && edgeSeparation > bestSeparation + kEdgeBias)
		{
			const int j = edgeTriangle;

			float s, t;
			Vector3 onTriangle, onHull;
			Math::ClosestPointsOfLineSegments(v[j], v[(j + 1) % 3], hull.EdgeStart(edgeHull), hull.EdgeEnd(edgeHull), s, t, onTriangle, onHull);

			// When the edges are apart, the real gap runs between the closest points, not along the SAT axis.
			Vector3 normal = edgeAxis;
			const Vector3 between = onHull - onTriangle;
			const float gap = between.Length();
			if (gap > 1e-6f && Vector3::Dot(between, normal) > 0.0f)
				normal = between / gap;

			// On edge j, or at one of its ends.
			const uint16_t feature = s <= 0.0f ? corner(j) : s >= 1.0f ? corner((j + 1) % 3) : edgeFeature(j);

			out.normal = pose.rotation.Rotate(normal);
			out.points[0].point = pose.LocalToWorld(0.5f * (onTriangle + onHull));
			out.points[0].depth = Vector3::Dot(onTriangle - onHull, normal);
			out.points[0].featureId = (uint16_t)(feature | (((edgeHull >> 1) & 0xFF) << 3) | (2u << 11));
			out.pointCount = 1;
			return true;
		}

		ClipScratch& scratch = GetClipScratch();
		scratch.polygon.clear();
		scratch.points.clear();
		scratch.depths.clear();
		scratch.ids.clear();

		if (!hullFace)
		{
			// ------ The triangle's face: the hull's face most against it, clipped to the triangle ------
			int incident = 0;
			float mostAgainst = FLT_MAX;
			for (int f = 0; f < hull.FaceCount(); f++)
			{
				const float alignment = Vector3::Dot(hull.planes[f].normal, n);
				if (alignment < mostAgainst)
				{
					mostAgainst = alignment;
					incident = f;
				}
			}

			const uint16_t first = hull.faceEdges[incident];
			uint16_t e = first;
			uint16_t k = 0;
			do
			{
				scratch.polygon.push_back({ hull.EdgeStart(e), (uint16_t)(k & 0x7F), k, TriangleFeature::Face });
				k++;
				e = hull.edges[e].next;
			} while (e != first);

			// Against the triangle's side planes: a point made by side j lies on edge j.
			for (int j = 0; j < 3 && !scratch.polygon.empty(); j++)
			{
				ClipPolygon(scratch.polygon, outward[j], Vector3::Dot(outward[j], v[j]), (uint16_t)j, scratch.clipped, edgeFeature(j));
				std::swap(scratch.polygon, scratch.clipped);
			}

			const uint16_t faceBits = (uint16_t)((incident & 0x7) << 13);

			for (const ClipVertex& p : scratch.polygon)
			{
				const float height = Vector3::Dot(p.p - v[0], n);
				if (height > margin)
					continue;

				const Vector3 onTriangle = p.p - height * n;
				scratch.points.push_back(0.5f * (p.p + onTriangle));
				scratch.depths.push_back(-height);
				scratch.ids.push_back((uint16_t)(p.feature | ((p.id & 0xFF) << 3) | faceBits));
			}
		}
		else
		{
			// ------ A hull face: the triangle clipped to it ------
			const ConvexHull::Plane& plane = hull.planes[bestFace];

			for (int k = 0; k < 3; k++)
				scratch.polygon.push_back({ v[k], (uint16_t)k, (uint16_t)k, corner(k) });

			const uint16_t first = hull.faceEdges[bestFace];
			uint16_t e = first;
			uint16_t sidePlane = 0;
			do
			{
				const Vector3& start = hull.EdgeStart(e);
				const Vector3 side = Vector3::Cross(hull.EdgeEnd(e) - start, plane.normal);

				ClipPolygon(scratch.polygon, side, Vector3::Dot(side, start), sidePlane, scratch.clipped);
				std::swap(scratch.polygon, scratch.clipped);

				sidePlane++;
				e = hull.edges[e].next;
			} while (e != first && !scratch.polygon.empty());

			const uint16_t faceBits = (uint16_t)((1u << 11) | ((bestFace & 0x7) << 13));

			for (const ClipVertex& p : scratch.polygon)
			{
				// How far past the hull's face, outwards: negative inside the hull.
				const float height = Vector3::Dot(plane.normal, p.p) - plane.offset;
				if (height > margin)
					continue;

				const Vector3 onHull = p.p - height * plane.normal;
				scratch.points.push_back(0.5f * (p.p + onHull));
				scratch.depths.push_back(-height);
				scratch.ids.push_back((uint16_t)(p.feature | ((p.id & 0xFF) << 3) | faceBits));
			}
		}

		if (scratch.points.empty())
			return false;

		int kept[4];
		const int keptCount = HullMeshDetail::ReducePoints(scratch.points.data(), scratch.depths.data(), (int)scratch.points.size(), bestNormal, kept);

		// Back to the mesh's space.
		out.normal = pose.rotation.Rotate(bestNormal);
		for (int i = 0; i < keptCount; i++)
		{
			out.points[i].point = pose.LocalToWorld(scratch.points[kept[i]]);
			out.points[i].depth = scratch.depths[kept[i]];
			out.points[i].featureId = scratch.ids[kept[i]];
		}
		out.pointCount = keptCount;

		return keptCount > 0;
	}
}