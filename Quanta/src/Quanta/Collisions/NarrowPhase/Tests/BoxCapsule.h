#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>

#include <stdint.h>

namespace Quanta
{
	// -------- Helpers for box - capsule --------
	namespace BoxCapsuleDetail
	{
		using Math::Vector3;

		// Clamps a point given in a box's local space into the box.
		inline Vector3 ClampToBox(const Vector3& p, const Vector3& extents)
		{
			return Vector3(
				std::clamp(p.x, -extents.x, extents.x),
				std::clamp(p.y, -extents.y, extents.y),
				std::clamp(p.z, -extents.z, extents.z));
		}

		inline float Get(const Vector3& v, int axis)
		{
			return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
		}

		inline void Set(Vector3& v, int axis, float value)
		{
			if (axis == 0) v.x = value;
			else if (axis == 1) v.y = value;
			else v.z = value;
		}

		inline Vector3 Axis(int axis)
		{
			return Vector3(axis == 0 ? 1.0f : 0.0f, axis == 1 ? 1.0f : 0.0f, axis == 2 ? 1.0f : 0.0f);
		}

		// Adds a contact point from a point on A's surface and a point on B's surface. The manifold's normal must be set first.
		inline void AddPoint(ContactManifold& out, const Vector3& onA, const Vector3& onB, uint16_t featureId)
		{
			ContactManifoldPoint& point = out.points[out.pointCount++];
			point.point = 0.5f * (onA + onB);
			point.depth = Vector3::Dot(onA - onB, out.normal);
			point.featureId = featureId;
		}
	}

	// -------- Box - Capsule --------
	// The capsule is a segment with a radius around it: find where the segment comes closest to the box,
	// then make up to two points against a face, or one against an edge or a corner.
	inline bool Test(const Box& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{

		// Partly from: Real - Time Collision Detection, Christer Ericson

		using Math::Vector3;
		using namespace BoxCapsuleDetail;

		out.pointCount = 0;

		const Vector3& extents = a.halfExtents;
		const float radius = b.radius;

		// The capsule's segment, in the box's local space: there the box is axis aligned and centered on the origin.
		const Vector3 p0 = poseA.WorldToLocal(poseB.LocalToWorld(Vector3(0.0f, -b.halfHeight, 0.0f)));
		const Vector3 p1 = poseA.WorldToLocal(poseB.LocalToWorld(Vector3(0.0f, b.halfHeight, 0.0f)));
		const Vector3 direction = p1 - p0;

		// 1. The point of the segment closest to the box, solved exactly.
		//    Along the segment, the squared distance is the sum of one term per axis: zero while that coordinate is inside
		//    the box, and (coordinate - face)^2 outside it. Its slope only changes where a coordinate crosses a face,
		//    at most 6 places, and between them the slope is a straight line, so the minimum can be solved directly.
		const float d[3] = { direction.x, direction.y, direction.z };
		const float s[3] = { p0.x, p0.y, p0.z };
		const float e[3] = { extents.x, extents.y, extents.z };

		// The slope of the squared distance (halved) at t: sum over the axes where p(t) is outside the box.
		auto slopeAt = [&](float t)
			{
				float slope = 0.0f;
				for (int i = 0; i < 3; i++)
				{
					const float p = s[i] + t * d[i];
					if (p > e[i]) slope += (p - e[i]) * d[i];
					else if (p < -e[i]) slope += (p + e[i]) * d[i];
				}
				return slope;
			};

		// Where the coordinates cross the faces, between the two ends, sorted.
		float breaks[8];
		int breakCount = 0;
		breaks[breakCount++] = 0.0f;
		for (int i = 0; i < 3; i++)
		{
			if (std::abs(d[i]) < 1e-12f)
				continue;

			const float t0 = (-e[i] - s[i]) / d[i];
			const float t1 = (e[i] - s[i]) / d[i];
			if (t0 > 0.0f && t0 < 1.0f) breaks[breakCount++] = t0;
			if (t1 > 0.0f && t1 < 1.0f) breaks[breakCount++] = t1;
		}
		breaks[breakCount++] = 1.0f;
		std::sort(breaks, breaks + breakCount);

		// The slope only grows along the segment. Find where it goes from negative to positive.
		float t = 1.0f;
		if (slopeAt(0.0f) >= 0.0f)
		{
			t = 0.0f;
		}
		else
		{
			for (int k = 0; k + 1 < breakCount; k++)
			{
				if (slopeAt(breaks[k + 1]) < 0.0f)
					continue;

				// The minimum is in this interval. The same axes are outside the box all through it,
				// so the slope is a straight line: solve slope = 0 for t.
				const float middle = 0.5f * (breaks[k] + breaks[k + 1]);
				float numerator = 0.0f;
				float denominator = 0.0f;

				for (int i = 0; i < 3; i++)
				{
					const float p = s[i] + middle * d[i];
					const float face = p > e[i] ? e[i] : (p < -e[i] ? -e[i] : 0.0f);
					if (face != 0.0f)
					{
						numerator += (face - s[i]) * d[i];
						denominator += d[i] * d[i];
					}
				}

				// No axis outside: the segment runs inside the box there, so any point of the interval is at distance 0.
				t = denominator > 0.0f ? std::clamp(numerator / denominator, breaks[k], breaks[k + 1]) : middle;
				break;
			}
		}

		const Vector3 onSegment = p0 + t * direction;
		const Vector3 onBox = ClampToBox(onSegment, extents);

		const Vector3 delta = onSegment - onBox;
		const float distance = delta.Length();

		if (distance > radius + margin)
			return false;

		// 2. Which way to push the capsule out, and whether that is through one of the box's faces.
		Vector3 outward;            // From the box towards the capsule, local space
		int faceAxis = -1;
		float faceSide = 1.0f;
		bool deep = false;

		if (distance > 1e-6f)
		{
			outward = delta / distance;

			// The closest point of the box is on a face when only one coordinate had to be clamped.
			// Two clamped: on an edge. Three: on a corner.
			int clampedCount = 0;
			for (int i = 0; i < 3; i++)
			{
				if (std::abs(Get(onSegment, i)) > Get(extents, i))
				{
					clampedCount++;
					faceAxis = i;
					faceSide = Get(onSegment, i) > 0.0f ? 1.0f : -1.0f;
				}
			}

			if (clampedCount != 1)
				faceAxis = -1;
		}
		else
		{
			// The segment goes into the box: push out through the face that needs the shortest move.
			deep = true;

			float shortest = FLT_MAX;
			for (int i = 0; i < 3; i++)
			{
				for (int sideIndex = 0; sideIndex < 2; sideIndex++)
				{
					const float side = sideIndex == 0 ? 1.0f : -1.0f;

					// How far the capsule must move along this face's normal for both ends to clear it.
					const float lowest = std::min(side * Get(p0, i), side * Get(p1, i));
					const float move = Get(extents, i) + radius - lowest;

					if (move < shortest)
					{
						shortest = move;
						faceAxis = i;
						faceSide = side;
					}
				}
			}

			outward = faceSide * Axis(faceAxis);
		}

		// 3. Against a face: a point at each end of the part of the segment over that face, so a capsule lying on it doesn't rock.
		if (faceAxis >= 0)
		{
			const Vector3 faceNormal = faceSide * Axis(faceAxis);
			out.normal = poseA.rotation.Rotate(faceNormal);

			// The part of the segment over the face. When the segment goes into the box, also the parts that hang
			// over the face's sides by less than the radius: the capsule's surface still reaches the box there.
			const float grow = deep ? radius : 0.0f;

			float from = 0.0f;
			float to = 1.0f;

			for (int i = 0; i < 3; i++)
			{
				if (i == faceAxis)
					continue;

				const float start = Get(p0, i);
				const float change = Get(direction, i);
				const float limit = Get(extents, i) + grow;

				if (std::abs(change) < 1e-9f)
				{
					if (std::abs(start) > limit)
						to = -1.0f;            // Parallel to this side and outside it: nothing over the face
					continue;
				}

				float enter = (-limit - start) / change;
				float exit = (limit - start) / change;
				if (enter > exit)
					std::swap(enter, exit);

				from = std::max(from, enter);
				to = std::min(to, exit);
			}

			if (from <= to)
			{
				const float ends[2] = { from, to };
				const int endCount = to - from > 1e-4f ? 2 : 1;

				for (int i = 0; i < endCount; i++)
				{
					const Vector3 onAxis = p0 + ends[i] * direction;

					// The point on the face below it, kept inside the face's rectangle.
					Vector3 onFace = ClampToBox(onAxis, extents);
					Set(onFace, faceAxis, faceSide * Get(extents, faceAxis));

					// The capsule's surface below the point on its axis, along the face normal.
					const Vector3 onCapsule = onAxis - radius * faceNormal;

					// Only where the capsule really reaches below the face.
					if (faceSide * Get(onAxis, faceAxis) - Get(extents, faceAxis) <= radius + margin)
					{
						const uint16_t faceIndex = (uint16_t)(faceAxis * 2 + (faceSide > 0.0f ? 1 : 0));
						AddPoint(out, poseA.LocalToWorld(onFace), poseA.LocalToWorld(onCapsule), (uint16_t)(2 + faceIndex * 2 + i));
					}
				}
			}

			if (out.pointCount > 0)
				return true;
		}

		// 4. Otherwise, an edge or a corner: one point, at the closest points.
		out.normal = poseA.rotation.Rotate(outward);
		AddPoint(out, poseA.LocalToWorld(onBox), poseA.LocalToWorld(onSegment - radius * outward), 0u);

		return true;
	}
}