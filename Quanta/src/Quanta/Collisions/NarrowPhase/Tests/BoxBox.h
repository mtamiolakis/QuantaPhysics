#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Box.h>

// -------- Helpers for box - box --------
namespace Quanta::BoxBoxDetail
{
	using Math::Vector3;

	// Clips a polygon to the side of a plane where dot(p, normal) <= offset. Returns the new number of points.
	inline int ClipPolygon(const Vector3* in, int count, const Vector3& normal, float offset, Vector3* out)
	{
		int outCount = 0;

		for (int i = 0; i < count; i++)
		{
			const Vector3& current = in[i];
			const Vector3& next = in[(i + 1) % count];

			const float currentDistance = Vector3::Dot(current, normal) - offset;
			const float nextDistance = Vector3::Dot(next, normal) - offset;

			if (currentDistance <= 0.0f)
				out[outCount++] = current;

			// The edge crosses the plane: keep the crossing point.
			if ((currentDistance < 0.0f) != (nextDistance < 0.0f) && currentDistance != 0.0f && nextDistance != 0.0f)
			{
				const float t = currentDistance / (currentDistance - nextDistance);
				out[outCount++] = current + t * (next - current);
			}
		}

		return outCount;
	}

	// Keeps up to 4 of the points, covering as much area as possible: the deepest, the one furthest from it,
	// and the two furthest from the line between them, one on each side. Returns how many were kept, their indices in 'kept'.
	inline int ReducePoints(const Vector3* points, const float* depths, int count, const Vector3& normal, int* kept)
	{
		if (count <= 4)
		{
			for (int i = 0; i < count; i++)
				kept[i] = i;

			return count;
		}

		int first = 0;
		for (int i = 1; i < count; i++)
		{
			if (depths[i] > depths[first])
				first = i;
		}

		int second = first == 0 ? 1 : 0;
		float best = -1.0f;
		for (int i = 0; i < count; i++)
		{
			const float distanceSqr = (points[i] - points[first]).LengthSqr();
			if (i != first && distanceSqr > best)
			{
				best = distanceSqr;
				second = i;
			}
		}

		int third = -1;
		int fourth = -1;
		float mostPositive = 0.0f;
		float mostNegative = 0.0f;
		const Vector3 line = points[second] - points[first];

		for (int i = 0; i < count; i++)
		{
			if (i == first || i == second)
				continue;

			const float area = Vector3::Dot(Vector3::Cross(line, points[i] - points[first]), normal);

			if (area > mostPositive) { mostPositive = area; third = i; }
			if (area < mostNegative) { mostNegative = area; fourth = i; }
		}

		int keptCount = 0;
		kept[keptCount++] = first;
		kept[keptCount++] = second;
		if (third >= 0) kept[keptCount++] = third;
		if (fourth >= 0) kept[keptCount++] = fourth;

		return keptCount;
	}

	// The face of 'reference' along 'referenceAxis', whose outward normal is 'normal' (pointing towards the other box),
	// against the face of the other box that faces it most. Writes the points on each box's surface, returns how many.
	inline int ClipFaces(const Vector3& referenceCenter, const Vector3* referenceAxes, const float* referenceExtents, int referenceAxis,
		const Vector3& normal, const Vector3& incidentCenter, const Vector3* incidentAxes, const float* incidentExtents,
		Vector3* onReference, Vector3* onIncident, float margin)
	{
		// The reference face's center. Everything below is relative to it, which keeps the clip planes simple.
		const Vector3 faceCenter = referenceCenter + referenceExtents[referenceAxis] * normal;

		// The incident face: the face of the other box whose normal points most against 'normal'.
		int incidentAxis = 0;
		float mostAligned = -1.0f;
		for (int i = 0; i < 3; i++)
		{
			const float alignment = std::abs(Vector3::Dot(incidentAxes[i], normal));
			if (alignment > mostAligned)
			{
				mostAligned = alignment;
				incidentAxis = i;
			}
		}

		const float side = Vector3::Dot(incidentAxes[incidentAxis], normal) > 0.0f ? -1.0f : 1.0f;
		const Vector3 center = incidentCenter + (side * incidentExtents[incidentAxis]) * incidentAxes[incidentAxis] - faceCenter;

		const int i1 = (incidentAxis + 1) % 3;
		const int i2 = (incidentAxis + 2) % 3;
		const Vector3 edge1 = incidentExtents[i1] * incidentAxes[i1];
		const Vector3 edge2 = incidentExtents[i2] * incidentAxes[i2];

		// Its corners, in order around the face.
		Vector3 polygon[8] = { center + edge1 + edge2, center - edge1 + edge2, center - edge1 - edge2, center + edge1 - edge2 };
		Vector3 clipped[8];
		int count = 4;

		// Keep the part over the reference face: clip against its four sides.
		const int u = (referenceAxis + 1) % 3;
		const int v = (referenceAxis + 2) % 3;

		count = ClipPolygon(polygon, count, referenceAxes[u], referenceExtents[u], clipped);
		count = ClipPolygon(clipped, count, -referenceAxes[u], referenceExtents[u], polygon);
		count = ClipPolygon(polygon, count, referenceAxes[v], referenceExtents[v], clipped);
		count = ClipPolygon(clipped, count, -referenceAxes[v], referenceExtents[v], polygon);

		// Keep the points below the reference face: those are inside the reference box.
		Vector3 points[8];
		float depths[8];
		int pointCount = 0;

		for (int i = 0; i < count; i++)
		{
			const float height = Vector3::Dot(polygon[i], normal);
			if (height <= margin)
			{
				points[pointCount] = polygon[i];
				depths[pointCount] = -height;
				pointCount++;
			}
		}

		int kept[4];
		const int keptCount = ReducePoints(points, depths, pointCount, normal, kept);

		for (int i = 0; i < keptCount; i++)
		{
			onIncident[i] = points[kept[i]] + faceCenter;
			onReference[i] = onIncident[i] + depths[kept[i]] * normal;   // Moved up onto the reference face
		}

		return keptCount;
	}
}

namespace Quanta
{
	// -------- Box - Box --------
	// Separating axis test over the 15 possible axes, done in A's frame so the edge axes need no cross products.
	// The best axis decides the contact: a face of either box gives up to 4 points from clipping, two edges give 1.
	inline bool Test(const Box& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		// From Real-Time Collision Detection, Christer Ericson, Chapter 4.4

		using Math::Vector3;
		using namespace BoxBoxDetail;

		out.pointCount = 0;

		const Vector3 axesA[3] = { poseA.rotation.Rotate(Vector3(1, 0, 0)), poseA.rotation.Rotate(Vector3(0, 1, 0)), poseA.rotation.Rotate(Vector3(0, 0, 1)) };
		const Vector3 axesB[3] = { poseB.rotation.Rotate(Vector3(1, 0, 0)), poseB.rotation.Rotate(Vector3(0, 1, 0)), poseB.rotation.Rotate(Vector3(0, 0, 1)) };
		const float ea[3] = { a.halfExtents.x, a.halfExtents.y, a.halfExtents.z };
		const float eb[3] = { b.halfExtents.x, b.halfExtents.y, b.halfExtents.z };

		// R[i][j] = dot(A's axis i, B's axis j): B's axes seen from A. absR is grown a little, so nearly parallel edges stay safe.
		float R[3][3];
		float absR[3][3];
		for (int i = 0; i < 3; i++)
		{
			for (int j = 0; j < 3; j++)
			{
				R[i][j] = Vector3::Dot(axesA[i], axesB[j]);
				absR[i][j] = std::abs(R[i][j]) + 1e-6f;
			}
		}

		// The offset from A to B, in A's frame.
		const Vector3 offsetWorld = poseB.position - poseA.position;
		const float t[3] = { Vector3::Dot(offsetWorld, axesA[0]), Vector3::Dot(offsetWorld, axesA[1]), Vector3::Dot(offsetWorld, axesA[2]) };

		// The axis where the boxes overlap least. Separation is negative while they overlap.
		// 0-2: A's faces, 3-5: B's faces, 6-14: edge i of A with edge j of B.
		int bestAxis = -1;
		float bestSeparation = -FLT_MAX;
		float bestSign = 1.0f;

		// Faces are preferred over edges unless an edge is clearly better: face contacts give more stable points.
		const float faceTolerance = 1e-3f;
		const float edgeTolerance = 5e-3f;

		// A's faces.
		for (int i = 0; i < 3; i++)
		{
			const float reachB = eb[0] * absR[i][0] + eb[1] * absR[i][1] + eb[2] * absR[i][2];
			const float separation = std::abs(t[i]) - (ea[i] + reachB);

			if (separation > margin)
				return false;

			if (separation > bestSeparation)
			{
				bestSeparation = separation;
				bestAxis = i;
				bestSign = t[i] >= 0.0f ? 1.0f : -1.0f;
			}
		}

		// B's faces.
		for (int j = 0; j < 3; j++)
		{
			const float distance = t[0] * R[0][j] + t[1] * R[1][j] + t[2] * R[2][j];
			const float reachA = ea[0] * absR[0][j] + ea[1] * absR[1][j] + ea[2] * absR[2][j];
			const float separation = std::abs(distance) - (reachA + eb[j]);

			if (separation > margin)
				return false;

			if (separation > bestSeparation + faceTolerance)
			{
				bestSeparation = separation;
				bestAxis = 3 + j;
				bestSign = distance >= 0.0f ? 1.0f : -1.0f;
			}
		}

		// Edge pairs: the axis is A's axis i crossed with B's axis j. Its length is sin(angle), so the separation is divided by it.
		for (int i = 0; i < 3; i++)
		{
			const int i1 = (i + 1) % 3;
			const int i2 = (i + 2) % 3;

			for (int j = 0; j < 3; j++)
			{
				const int j1 = (j + 1) % 3;
				const int j2 = (j + 2) % 3;

				const float lengthSqr = 1.0f - R[i][j] * R[i][j];

				// Parallel edges: the face axes already cover this direction.
				if (lengthSqr < 1e-6f)
					continue;

				const float distance = t[i2] * R[i1][j] - t[i1] * R[i2][j];
				const float reachA = ea[i1] * absR[i2][j] + ea[i2] * absR[i1][j];
				const float reachB = eb[j1] * absR[i][j2] + eb[j2] * absR[i][j1];

				const float separation = (std::abs(distance) - (reachA + reachB)) / std::sqrt(lengthSqr);

				if (separation > margin)
					return false;

				if (separation > bestSeparation + edgeTolerance)
				{
					bestSeparation = separation;
					bestAxis = 6 + 3 * i + j;
					bestSign = distance >= 0.0f ? 1.0f : -1.0f;
				}
			}
		}

		// ------ Edge against edge: one point, at the closest points of the two edges ------
		if (bestAxis >= 6)
		{
			const int i = (bestAxis - 6) / 3;
			const int j = (bestAxis - 6) % 3;

			Vector3 normal = Vector3::Cross(axesA[i], axesB[j]);
			normal = (bestSign / normal.Length()) * normal;    // From A towards B

			// The edge of each box that lies furthest towards the other box.
			Vector3 edgeA = poseA.position;
			Vector3 edgeB = poseB.position;

			for (int k = 0; k < 3; k++)
			{
				if (k != i)
					edgeA += ((Vector3::Dot(axesA[k], normal) >= 0.0f ? ea[k] : -ea[k])) * axesA[k];

				if (k != j)
					edgeB += ((Vector3::Dot(axesB[k], normal) >= 0.0f ? -eb[k] : eb[k])) * axesB[k];
			}

			const Vector3 halfA = ea[i] * axesA[i];
			const Vector3 halfB = eb[j] * axesB[j];

			float s, u;
			Vector3 onA, onB;
			Math::ClosestPointsOfLineSegments(edgeA - halfA, edgeA + halfA, edgeB - halfB, edgeB + halfB, s, u, onA, onB);

			// When the edges are apart, the real gap runs between the two closest points, not along the SAT axis.
			const Vector3 between = onB - onA;
			const float gap = between.Length();
			if (gap > 1e-6f && Vector3::Dot(between, normal) > 0.0f)
				normal = between / gap;

			out.normal = normal;
			out.points[0].point = 0.5f * (onA + onB);
			out.points[0].depth = Vector3::Dot(onA - onB, normal);
			out.pointCount = 1;

			return true;
		}

		// ------ A face against the other box's face: up to 4 points from clipping ------
		Vector3 onReference[4];
		Vector3 onIncident[4];
		int count;

		if (bestAxis < 3)
		{
			// A's face. Its outward normal points from A towards B: it is the contact normal.
			out.normal = bestSign * axesA[bestAxis];
			count = ClipFaces(poseA.position, axesA, ea, bestAxis, out.normal, poseB.position, axesB, eb, onReference, onIncident, margin);

			for (int k = 0; k < count; k++)
			{
				out.points[k].point = 0.5f * (onReference[k] + onIncident[k]);
				out.points[k].depth = Vector3::Dot(onReference[k] - onIncident[k], out.normal);
			}
		}
		else
		{
			// B's face. Its outward normal points from B towards A: the opposite of the contact normal.
			const int j = bestAxis - 3;
			out.normal = bestSign * axesB[j];
			count = ClipFaces(poseB.position, axesB, eb, j, -out.normal, poseA.position, axesA, ea, onReference, onIncident, margin);

			for (int k = 0; k < count; k++)
			{
				out.points[k].point = 0.5f * (onIncident[k] + onReference[k]);
				out.points[k].depth = Vector3::Dot(onIncident[k] - onReference[k], out.normal);
			}
		}

		out.pointCount = count;
		return count > 0;
	}
}

