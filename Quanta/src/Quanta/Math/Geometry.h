#pragma once

// A lot of the functions were taken from Ericson, Real-Time Collision Detection

#include <Quanta/Math/Math.h>

#include <algorithm>
#include <cmath>

// Generic geometric functions
namespace Quanta::Math
{
#pragma region Ray
	/**
	 * @brief A ray for raycasts and shape casts: a start point, a direction and a maximum distance.
	 * @ingroup Math
	 */
	struct Ray
	{
		Math::Vector3 origin;		///< The start point.
		Math::Vector3 direction;	///< The direction. Normalized by the constructors.
		float distance;				///< How far the ray reaches. Can be infinite.

		/** @brief Creates a ray with uninitialized fields. */
		Ray() = default;

		/**
		 * @brief Creates a ray that reaches a given distance.
		 * @param origin The start point.
		 * @param direction The direction. Doesn't need to be normalized.
		 * @param distance How far the ray reaches.
		 */
		Ray(const Math::Vector3& origin, const Math::Vector3& direction, float distance)
			:origin(origin), direction(direction.Normalized()), distance(distance)
		{}
		
		/**
		 * @brief Creates a ray that reaches infinitely far.
		 * @param origin The start point.
		 * @param direction The direction. Doesn't need to be normalized.
		 */
		Ray(const Math::Vector3& origin, const Math::Vector3& direction)
			:Ray(origin, direction, std::numeric_limits<float>::infinity())
		{}
	};
#pragma endregion

#pragma region Plane
	/**
	 * @brief A plane.
	 * @ingroup Math
	 */
	struct Plane
	{
		Math::Vector3 normal; ///< The normal of the plane.
		float distance; ///< The distance of the plane from the origin, along the normal.

		/**
		 * @brief Creates a plane from a point on the plane and the normal of the plane.
		 * @param normal The plane's normal.
		 * @param point A point on the plane.
		 */
		Plane(Vector3 normal, Vector3 point)
			: normal(normal.Normalized()), distance(Vector3::Dot(normal, point))
		{}

		/**
		 * @brief Creates a plane from the normal of it and the distance of it from the origin.
		 * @param normal The plane's normal.
		 * @param distance The distance of the plane from the origin.
		 */
		Plane(Vector3 normal, float distance)
			: normal(normal.Normalized()), distance(distance)
		{}

		/**
		 * @brief Gets the closest point on the plane.
		 * @param point The point to get its closest point on the plane.
		 * @return The given point's closest point on the plane.
		 */
		Vector3 ClosestPointOnPlane(Vector3 point)
		{
			return point - (Vector3::Dot(normal, point) - distance) * normal;
		}

		/**
		 * @brief Gets the signed distance of a point from the plane. Distance is positive on the side the normal points to, negative on the other.
		 * @param point The point.
		 * @return The signed distance.
		 */
		float SignedDistance(const Vector3& point) const
		{
			return Vector3::Dot(normal, point) - distance;
		}
	};
#pragma endregion

	// The volume of a tetrahedron defined by the points a, b, c, d
	inline float TetrahedronVolume(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		// V = 1/6((b-a) x (c-a)) . (d-a)
		return Vector3::Dot(Vector3::Cross(b - a, c - a), d - a) / 6.0f;
	}

	// Gets the closest point on the line segment (a,b) from pt.
	inline Vector3 ClosestPointOnLineSegment(const Vector3& pt, const Vector3& a, const Vector3& b)
	{
		const Vector3 ab = b - a;

		const float t = Vector3::Dot(pt - a, ab);

		if (t <= 0)
		{
			return a;
		}
		else
		{
			const float lengthSqr = ab.LengthSqr();

			if (t >= lengthSqr)
			{
				return b;
			}
			else
			{
				return a + (t / lengthSqr) * ab;
			}
		}
	}

	// Gets the closest point on the line segment (a,b) from pt.
	// Also returns the t for the parametric position of the closest point = a + t*(b-a)
	inline Vector3 ClosestPointOnLineSegment(const Vector3& pt, const Vector3& a, const Vector3& b, float &t)
	{
		const Vector3 ab = b - a;

		t = Vector3::Dot(pt - a, ab);

		if (t <= 0)
		{
			t = 0;
			return a;
		}
		else
		{
			const float lengthSqr = ab.LengthSqr();

			if (t >= lengthSqr)
			{
				t = 1.0f;
				return b;
			}
			else
			{
				t = t / lengthSqr;
				return a + t * ab;
			}
		}
	}

	// Gets the square distance of a point to a line segment
	inline float SqrDistanceOfPointToLineSegment(const Vector3& pt, const Vector3& a, const Vector3& b)
	{
		const Vector3 ab = b - a, apt = pt - a, bpt = pt - b;

		const float e = Vector3::Dot(apt, ab);

		if (e <= 0.0f) return apt.LengthSqr();

		const float f = ab.LengthSqr();

		if (e >= f) return bpt.LengthSqr();

		return apt.LengthSqr() - (e * e) / f;
	}

	// Computes closest points C1 and C2 of S1(s)=P1+s*(Q1-P1) and
	// S2(t)=P2+t*(Q2-P2), returning s and t. Function result is squared
	// distance between between S1(s) and S2(t)
	inline float ClosestDistanceSqOfLineSegments(const Vector3& p1, const Vector3& q1, const Vector3& p2, const Vector3& q2)
	{
		const Vector3 d1 = q1 - p1;
		const Vector3 d2 = q2 - p2;

		const Vector3 r = p1 - p2;

		const float a = d1.LengthSqr();
		const float e = d2.LengthSqr();

		const float f = Vector3::Dot(d2, r);

		Vector3 c1, c2; // Closest points.

		if (a <= FLT_EPSILON && e <= FLT_EPSILON)
		{
			c1 = p1;
			c2 = p2;
			return (c1 - c2).LengthSqr();
		}

		float s, t;

		if (a <= FLT_EPSILON)
		{
			s = 0.0f;
			t = f / e;
			t = std::clamp(t, 0.0f, 1.0f);
		}
		else
		{
			float c = Vector3::Dot(d1, r);

			if (e <= FLT_EPSILON)
			{
				t = 0.0f;
				s = std::clamp(-c / a, 0.0f, 1.0f);
			}
			else
			{
				float b = Vector3::Dot(d1, d2);
				float denom = a * e - b * b;

				if (denom != 0.0f)
				{
					s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
				}
				else
				{
					s = 0.0f;
				}

				const float tnom = b * s + f;

				if (tnom < 0.0f)
				{
					t = 0.0f;
					s = std::clamp(-c / a, 0.0f, 1.0f);
				}
				else if (tnom > e)
				{
					t = 1.0f;
					s = std::clamp((b - c) / a, 0.0f, 1.0f);
				}
				else
				{
					t = tnom / e;
				}
			}
		}

		c1 = p1 + s * d1;
		c2 = p2 + t * d2;

		return (c1 - c2).LengthSqr();
	}

	// Computes closest points C1 and C2 of S1(s)=P1+s*(Q1-P1) and
	// S2(t)=P2+t*(Q2-P2), returning s and t. Function result is squared
	// distance between between S1(s) and S2(t)
	inline float ClosestPointsOfLineSegments(const Vector3& p1, const Vector3& q1, const Vector3& p2, const Vector3& q2, float& s, float& t, Vector3& c1, Vector3& c2)
	{
		const Vector3 d1 = q1 - p1;
		const Vector3 d2 = q2 - p2;

		const Vector3 r = p1 - p2;

		const float a = d1.LengthSqr();
		const float e = d2.LengthSqr();

		const float f = Vector3::Dot(d2, r);

		if (a <= FLT_EPSILON && e <= FLT_EPSILON)
		{
			s = t = 0.0f;
			c1 = p1;
			c2 = p2;
			return (c1 - c2).LengthSqr();
		}

		if (a <= FLT_EPSILON)
		{
			s = 0.0f;
			t = f / e;
			t = std::clamp(t, 0.0f, 1.0f);
		}
		else
		{
			float c = Vector3::Dot(d1, r);

			if (e <= FLT_EPSILON)
			{
				t = 0.0f;
				s = std::clamp(-c / a, 0.0f, 1.0f);
			}
			else
			{
				float b = Vector3::Dot(d1, d2);
				float denom = a * e - b * b;

				if (denom != 0.0f)
				{
					s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
				}
				else
				{
					s = 0.0f;
				}

				const float tnom = b * s + f;

				if (tnom < 0.0f)
				{
					t = 0.0f;
					s = std::clamp(-c / a, 0.0f, 1.0f);
				}
				else if (tnom > e)
				{
					t = 1.0f;
					s = std::clamp((b - c) / a, 0.0f, 1.0f);
				}
				else
				{
					t = tnom / e;
				}
			}
		}

		c1 = p1 + s * d1;
		c2 = p2 + t * d2;

		return (c1 - c2).LengthSqr();
	}

	// The point of triangle abc closest to p, and its barycentric weights (u for a, v for b, w for c).
	inline Vector3 ClosestPointOnTriangle(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c, Vector3& bar)
	{
		// From Real-Time Collision Detection, Ericson, 5.1.5

		const Vector3 ab = b - a, ac = c - a, ap = p - a;
		const float d1 = Vector3::Dot(ab, ap), d2 = Vector3::Dot(ac, ap);
		if (d1 <= 0.0f && d2 <= 0.0f) { bar.x = 1; bar.y = 0; bar.z = 0; return a; }                 // Corner a

		const Vector3 bp = p - b;
		const float d3 = Vector3::Dot(ab, bp), d4 = Vector3::Dot(ac, bp);
		if (d3 >= 0.0f && d4 <= d3) { bar.x = 0; bar.y = 1; bar.z = 0; return b; }                  // Corner b

		const float vc = d1 * d4 - d3 * d2;
		if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)                                       // Edge ab
		{
			const float t = d1 / (d1 - d3);
			bar.x = 1 - t; bar.y = t; bar.z = 0;
			return a + t * ab;
		}

		const Vector3 cp = p - c;
		const float d5 = Vector3::Dot(ab, cp), d6 = Vector3::Dot(ac, cp);
		if (d6 >= 0.0f && d5 <= d6) { bar.x = 0; bar.y = 0; bar.z = 1; return c; }                  // Corner c

		const float vb = d5 * d2 - d1 * d6;
		if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)                                       // Edge ac
		{
			const float t = d2 / (d2 - d6);
			bar.x = 1 - t; bar.y = 0; bar.z = t;
			return a + t * ac;
		}

		const float va = d3 * d6 - d5 * d4;
		if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)                         // Edge bc
		{
			const float t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
			bar.x = 0; bar.y = 1 - t; bar.z = t;
			return b + t * (c - b);
		}

		// Inside the face.
		const float denom = 1.0f / (va + vb + vc);
		bar.y = vb * denom; bar.z = vc * denom; bar.x = 1.0f - bar.y - bar.z;
		return a + bar.y * ab + bar.z * ac;
	}

	// The point of segment p0-p1 that comes closest to triangle abc.
	inline Vector3 ClosestPointOfSegmentToTriangle(const Vector3& p0, const Vector3& p1, const Vector3& a, const Vector3& b, const Vector3& c)
	{
		// From Real-Time Collision Detection, Ericson, 5.1.10

		const Vector3 segment = p1 - p0;
		const Vector3 normal = Vector3::Cross(b - a, c - a);   // Not normalized: only signs and ratios are needed

		// 1. The segment crosses the triangle: that point is the closest (distance 0).
		const float denom = Vector3::Dot(normal, segment);
		if (std::abs(denom) > 1e-12f)
		{
			const float t = Vector3::Dot(normal, a - p0) / denom;
			if (t >= 0.0f && t <= 1.0f)
			{
				const Vector3 q = p0 + t * segment;

				// Inside when q is on the inner side of all three edges.
				if (Vector3::Dot(Vector3::Cross(b - a, q - a), normal) >= 0.0f &&
					Vector3::Dot(Vector3::Cross(c - b, q - b), normal) >= 0.0f &&
					Vector3::Dot(Vector3::Cross(a - c, q - c), normal) >= 0.0f)
				{
					return q;
				}
			}
		}

		// 2. Each end of the segment against the triangle.
		Vector3 bar;
		Vector3 best = p0;
		float bestDistanceSqr = (ClosestPointOnTriangle(p0, a, b, c, bar) - p0).LengthSqr();

		const float d1 = (ClosestPointOnTriangle(p1, a, b, c, bar) - p1).LengthSqr();
		if (d1 < bestDistanceSqr)
		{
			bestDistanceSqr = d1;
			best = p1;
		}

		// 3. The segment against each edge of the triangle.
		const Vector3 edges[3][2] = { { a, b }, { b, c }, { c, a } };
		for (const auto& edge : edges)
		{
			float s, t;
			Vector3 onSegment, onEdge;
			const float distanceSqr = ClosestPointsOfLineSegments(p0, p1, edge[0], edge[1], s, t, onSegment, onEdge);

			if (distanceSqr < bestDistanceSqr)
			{
				bestDistanceSqr = distanceSqr;
				best = onSegment;
			}
		}

		return best;
	}
	
	// Is the point 'p' inside the tetrahedron a, b, c, d? Points on a face count as inside.
	// p is inside when it lies on the same side of every face as the vertex opposite that face.
	inline bool PointInTetrahedron(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		// Face (v0, v1, v2) and the vertex opposite it.
		auto sameSide = [&p](const Vector3& v0, const Vector3& v1, const Vector3& v2, const Vector3& opposite)
			{
				const Vector3 n = Vector3::Cross(v1 - v0, v2 - v0);
				const float oppositeSide = Vector3::Dot(n, opposite - v0);
				const float pointSide = Vector3::Dot(n, p - v0);

				// A flat (degenerate) tetrahedron has no inside.
				if (oppositeSide == 0.0f)
					return false;

				return oppositeSide * pointSide >= 0.0f;   // same sign, or p exactly on the face
			};

		return sameSide(a, b, c, d) &&
			sameSide(a, b, d, c) &&
			sameSide(a, c, d, b) &&
			sameSide(b, c, d, a);
	}

	// Barycentric coordinates of the point 'p' for the tetrahedron a, b, c, d:
	// p = wa*a + wb*b + wc*c + wd*d, with wa + wb + wc + wd = 1. This holds for any point, inside or outside:
	// inside, all four are >= 0; outside, the ones for vertices p is beyond are negative. Not clamped, so a
	// point outside is reproduced exactly when the tetrahedron moves (extrapolated from it).
	// Returns false for a flat (degenerate) tetrahedron, which has no barycentric coordinates.
	inline bool TetrahedronBarycentric(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d,
		float& wa, float& wb, float& wc, float& wd)
	{
		const Vector3 ab = b - a;
		const Vector3 ac = c - a;
		const Vector3 ad = d - a;
		const Vector3 ap = p - a;

		// Six times the tetrahedron's signed volume.
		const float volume = Vector3::Dot(ab, Vector3::Cross(ac, ad));
		if (std::abs(volume) < 1e-12f)
			return false;

		const float invVolume = 1.0f / volume;

		// Each weight: the volume with that vertex replaced by p, over the whole volume (signed).
		wb = Vector3::Dot(ap, Vector3::Cross(ac, ad)) * invVolume;
		wc = Vector3::Dot(ab, Vector3::Cross(ap, ad)) * invVolume;
		wd = Vector3::Dot(ab, Vector3::Cross(ac, ap)) * invVolume;
		wa = 1.0f - wb - wc - wd;
		return true;
	}

	// Squared distance from the point 'p' to the tetrahedron a, b, c, d: 0 inside, otherwise the distance
	// to the nearest point on its four faces. Used to find the closest tetrahedron for points outside a mesh.
	inline float PointTetrahedronDistanceSq(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		if (PointInTetrahedron(p, a, b, c, d))
			return 0.0f;

		Vector3 bar;
		float best = (p - ClosestPointOnTriangle(p, a, b, c, bar)).LengthSqr();
		best = std::min(best, (p - ClosestPointOnTriangle(p, a, b, d, bar)).LengthSqr());
		best = std::min(best, (p - ClosestPointOnTriangle(p, a, c, d, bar)).LengthSqr());
		best = std::min(best, (p - ClosestPointOnTriangle(p, b, c, d, bar)).LengthSqr());
		return best;
	}

	// Squared distance from a point to an axis-aligned box centered at the origin (0 inside it)
	inline float PointBoxDistanceSqLocal(const Vector3& p, const Vector3& boxHalfExtents)
	{
		const float dx = std::max(std::abs(p.x) - boxHalfExtents.x, 0.0f);
		const float dy = std::max(std::abs(p.y) - boxHalfExtents.y, 0.0f);
		const float dz = std::max(std::abs(p.z) - boxHalfExtents.z, 0.0f);
		return dx * dx + dy * dy + dz * dz;
	}

	// Squared distance from a point to an axis-aligned box centered at the origin (0 inside it)
	inline float PointBoxDistanceSq(const Vector3& p, const Pose& boxPose, const Vector3& boxHalfExtents)
	{
		const Vector3 localP = boxPose.WorldToLocal(p);

		return PointBoxDistanceSqLocal(localP, boxHalfExtents);
	}

	// Signed dihedral angle in (-pi, pi] across edge ab, between triangles abc and abd. 0 when they lie flat.
	inline float DihedralAngle(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		const Vector3 e = b - a;
		const Vector3 n1 = Vector3::Cross(c - a, e);
		const Vector3 n2 = Vector3::Cross(e, d - a);

		const float length = e.Length();
		if (length < 1e-6f)
			return 0.0f;

		return std::atan2(Vector3::Dot(Vector3::Cross(n1, n2), e) / length, Vector3::Dot(n1, n2));
	}

#pragma region OverlapTests

	// Checks if two spheres overlap
	inline bool SphereOverlapsSphere(const Vector3& centerA, float radiusA, const Vector3& centerB, float radiusB)
	{
		const Vector3 ab = centerB - centerA;

		return ab.LengthSqr() <= (radiusA + radiusB) * (radiusA + radiusB);
	}
	
	inline bool SphereOverlapsBox(const Vector3& sphereCenter, float sphereRadius, const Pose& boxPose, const Vector3& boxHalfExtents)
	{
		// Convert the point in the local space of the box.
		const Vector3 localPoint = boxPose.WorldToLocal(sphereCenter);

		// Find the closest local point to our sphere
		const Vector3 closest(
			std::clamp(localPoint.x, -boxHalfExtents.x, boxHalfExtents.x),
			std::clamp(localPoint.y, -boxHalfExtents.y, boxHalfExtents.y),
			std::clamp(localPoint.z, -boxHalfExtents.z, boxHalfExtents.z));

		const Vector3 delta = localPoint - closest;
		const float distanceSqr = delta.LengthSqr();
		
		return distanceSqr <= sphereRadius * sphereRadius;
	}

	// Checks if a sphere at 'sphereCenter' position with a radius 'sphereRadius' overlaps with 
	// a capsule defined by the two points 'capsuleSegA' and 'capsuleSegB' with radius 'capsuleRadius'
	inline bool SphereOverlapsCapsule(const Vector3& sphereCenter, float sphereRadius, const Vector3& capsuleSegA, const Vector3& capsuleSegB, float capsuleRadius)
	{
		// A capsule is a sphere swept along its segment, so from here on it is sphere against sphere.
		const Vector3 closest = ClosestPointOnLineSegment(sphereCenter, capsuleSegA, capsuleSegB);

		return SphereOverlapsSphere(sphereCenter, sphereRadius, closest, capsuleRadius);
	}

	inline bool BoxOverlapsBox(const Pose& boxAPose, const Vector3& boxAHalfExtents, const Pose& boxBPose, const Vector3& boxBHalfExtents)
	{
		// From Real-Time Collision Detection, Christer Ericson, Chapter 4.4
		// Separating axis test in A's frame, where A is axis-aligned. 15 candidate axes:
		// A's 3 face normals, B's 3 face normals, and the 9 cross products of their edges.
		// The boxes overlap unless one of them separates their projections.

		const Vector3& a = boxAHalfExtents;
		const Vector3& b = boxBHalfExtents;

		// B's rotation in A's frame: R[i][j] = A's axis i dotted with B's axis j.
		const Quaternion relative = boxAPose.rotation.Conjugate() * boxBPose.rotation;
		const Vector3 bAxes[3] =
		{
			relative.Rotate(Vector3(1.0f, 0.0f, 0.0f)),
			relative.Rotate(Vector3(0.0f, 1.0f, 0.0f)),
			relative.Rotate(Vector3(0.0f, 0.0f, 1.0f))
		};

		float R[3][3];
		float absR[3][3];

		// The epsilon keeps near-parallel edges from producing a near-zero cross product
		// that would wrongly report separation.
		constexpr float kEpsilon = 1e-6f;
		for (int i = 0; i < 3; i++)
		{
			for (int j = 0; j < 3; j++)
			{
				R[i][j] = bAxes[j][i];
				absR[i][j] = std::abs(R[i][j]) + kEpsilon;
			}
		}

		// B's center in A's frame.
		const Vector3 t = boxAPose.WorldToLocal(boxBPose.position);

		float ra, rb;

		// A's face normals: L = A0, A1, A2
		for (int i = 0; i < 3; i++)
		{
			ra = a[i];
			rb = b[0] * absR[i][0] + b[1] * absR[i][1] + b[2] * absR[i][2];
			if (std::abs(t[i]) > ra + rb)
				return false;
		}

		// B's face normals: L = B0, B1, B2
		for (int i = 0; i < 3; i++)
		{
			ra = a[0] * absR[0][i] + a[1] * absR[1][i] + a[2] * absR[2][i];
			rb = b[i];
			if (std::abs(t[0] * R[0][i] + t[1] * R[1][i] + t[2] * R[2][i]) > ra + rb)
				return false;
		}

		// L = A0 x B0
		ra = a[1] * absR[2][0] + a[2] * absR[1][0];
		rb = b[1] * absR[0][2] + b[2] * absR[0][1];
		if (std::abs(t[2] * R[1][0] - t[1] * R[2][0]) > ra + rb) return false;

		// L = A0 x B1
		ra = a[1] * absR[2][1] + a[2] * absR[1][1];
		rb = b[0] * absR[0][2] + b[2] * absR[0][0];
		if (std::abs(t[2] * R[1][1] - t[1] * R[2][1]) > ra + rb) return false;

		// L = A0 x B2
		ra = a[1] * absR[2][2] + a[2] * absR[1][2];
		rb = b[0] * absR[0][1] + b[1] * absR[0][0];
		if (std::abs(t[2] * R[1][2] - t[1] * R[2][2]) > ra + rb) return false;

		// L = A1 x B0
		ra = a[0] * absR[2][0] + a[2] * absR[0][0];
		rb = b[1] * absR[1][2] + b[2] * absR[1][1];
		if (std::abs(t[0] * R[2][0] - t[2] * R[0][0]) > ra + rb) return false;

		// L = A1 x B1
		ra = a[0] * absR[2][1] + a[2] * absR[0][1];
		rb = b[0] * absR[1][2] + b[2] * absR[1][0];
		if (std::abs(t[0] * R[2][1] - t[2] * R[0][1]) > ra + rb) return false;

		// L = A1 x B2
		ra = a[0] * absR[2][2] + a[2] * absR[0][2];
		rb = b[0] * absR[1][1] + b[1] * absR[1][0];
		if (std::abs(t[0] * R[2][2] - t[2] * R[0][2]) > ra + rb) return false;

		// L = A2 x B0
		ra = a[0] * absR[1][0] + a[1] * absR[0][0];
		rb = b[1] * absR[2][2] + b[2] * absR[2][1];
		if (std::abs(t[1] * R[0][0] - t[0] * R[1][0]) > ra + rb) return false;

		// L = A2 x B1
		ra = a[0] * absR[1][1] + a[1] * absR[0][1];
		rb = b[0] * absR[2][2] + b[2] * absR[2][0];
		if (std::abs(t[1] * R[0][1] - t[0] * R[1][1]) > ra + rb) return false;

		// L = A2 x B2
		ra = a[0] * absR[1][2] + a[1] * absR[0][2];
		rb = b[0] * absR[2][1] + b[1] * absR[2][0];
		if (std::abs(t[1] * R[0][2] - t[0] * R[1][2]) > ra + rb) return false;

		// No separating axis found: the boxes overlap.
		return true;
	}

	inline bool BoxOverlapsCapsule(const Pose& boxPose, const Vector3& boxHalfExtents, const Vector3& capsuleSegA, const Vector3& capsuleSegB, float capsuleRadius)
	{
		// Partly from: Real - Time Collision Detection, Christer Ericson

		// In the box's frame the box is axis-aligned and centered at the origin.
		const Vector3 a = boxPose.WorldToLocal(capsuleSegA);
		const Vector3 ab = boxPose.WorldToLocal(capsuleSegB) - a;
		const float radiusSqr = capsuleRadius * capsuleRadius;

		// Early reject: the capsule fits inside the box grown by the radius on every side.
		// If the segment misses that bigger box (slab test), the capsule can't touch the box.
		{
			float tMin = 0.0f;
			float tMax = 1.0f;
			for (int i = 0; i < 3; i++)
			{
				const float extent = boxHalfExtents[i] + capsuleRadius;
				if (std::abs(ab[i]) < 1e-9f)
				{
					// Parallel to this slab: only inside it if the start is.
					if (std::abs(a[i]) > extent)
						return false;
					continue;
				}

				float t1 = (-extent - a[i]) / ab[i];
				float t2 = (extent - a[i]) / ab[i];
				if (t1 > t2)
					std::swap(t1, t2);

				tMin = std::max(tMin, t1);
				tMax = std::min(tMax, t2);
				if (tMin > tMax)
					return false;
			}
		}

		// The squared distance from the box to the segment's point at t. Convex in t: one minimum.
		auto distanceSqAt = [&](float t) { return PointBoxDistanceSqLocal(a + t * ab, boxHalfExtents); };

		// Early accept: an end sphere of the capsule touches the box.
		if (distanceSqAt(0.0f) <= radiusSqr || distanceSqAt(1.0f) <= radiusSqr)
			return true;

		// Golden-section search for the closest point along the segment.
		// Stops as soon as any point is within the radius: an overlap test doesn't need the exact minimum.
		constexpr float kInvPhi = 0.618034f;
		float lo = 0.0f;
		float hi = 1.0f;
		float t1 = hi - kInvPhi * (hi - lo);
		float t2 = lo + kInvPhi * (hi - lo);
		float d1 = distanceSqAt(t1);
		float d2 = distanceSqAt(t2);

		for (int i = 0; i < 32; i++)   // 0.618^32 ~ 2e-7: below float precision on [0, 1]
		{
			if (d1 <= radiusSqr || d2 <= radiusSqr)
				return true;

			if (d1 < d2)
			{
				hi = t2; t2 = t1; d2 = d1;
				t1 = hi - kInvPhi * (hi - lo);
				d1 = distanceSqAt(t1);
			}
			else
			{
				lo = t1; t1 = t2; d1 = d2;
				t2 = lo + kInvPhi * (hi - lo);
				d2 = distanceSqAt(t2);
			}
		}

		return std::min(d1, d2) <= radiusSqr;
	}

	inline bool CapsuleOverlapsCapsule(const Vector3& capsuleASegA, const Vector3& capsuleASegB, float capsuleARadius, const Vector3& capsuleBSegA, const Vector3& capsuleBSegB, float capsuleBRadius)
	{
		const float distanceSqr = Math::ClosestDistanceSqOfLineSegments(capsuleASegA, capsuleASegB, capsuleBSegA, capsuleBSegB);

		return distanceSqr <= (capsuleARadius + capsuleBRadius) * (capsuleARadius + capsuleBRadius);
	}

#pragma endregion

#pragma region RayTest

	// Ray vs Triangle test. Triangle is counter-clockwise winding.
	// If ray hits, 'outDistance' is the hit distance, whil 'outU' and 'outV' are the weights of 'b' and 'c' at the hit. weight of 'a' is 1-u-v.
	inline bool RaycastTriangleFront(const Vector3& origin, const Vector3& direction, const Vector3& a, const Vector3& b, const Vector3& c,
		float maxDistance, float& outDistance, float& outU, float& outV)
	{
		const Vector3 e1 = b - a;
		const Vector3 e2 = c - a;

		const Vector3 p = Vector3::Cross(direction, e2);
		const float det = Vector3::Dot(e1, p);
		if (det < 1e-12f)
			return false;   // From behind, or along the triangle's plane

		const float invDet = 1.0f / det;
		const Vector3 s = origin - a;

		const float u = Vector3::Dot(s, p) * invDet;
		if (u < 0.0f || u > 1.0f)
			return false;

		const Vector3 q = Vector3::Cross(s, e1);
		const float v = Vector3::Dot(direction, q) * invDet;
		if (v < 0.0f || u + v > 1.0f)
			return false;

		const float distance = Vector3::Dot(e2, q) * invDet;
		if (distance < 0.0f || distance > maxDistance)
			return false;

		outDistance = distance;
		outU = u;
		outV = v;
		return true;
	}
#pragma endregion
}