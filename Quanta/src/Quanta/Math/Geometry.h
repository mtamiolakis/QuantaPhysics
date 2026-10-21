#pragma once

// A lot of the functions were taken from Ericson, Real-Time Collision Detection

#include <Quanta/Math/Math.h>

// Generic geometric functions
namespace Quanta::Math
{
#pragma region Ray
	struct Ray
	{
		Math::Vector3 origin;
		Math::Vector3 direction;
		float distance;

		Ray() = default;

		Ray(const Math::Vector3& origin, const Math::Vector3& direction, float distance)
			:origin(origin), direction(direction.Normalized()), distance(distance)
		{}
		
		Ray(const Math::Vector3& origin, const Math::Vector3& direction)
			:Ray(origin, direction, std::numeric_limits<float>::infinity())
		{}
	};
#pragma endregion

#pragma region Plane
	struct Plane
	{
		Math::Vector3 normal; // The normal of the plane
		float distance; // The distance of the plane from origin, along the normal.

		// Creates a plane from a point on the plane and the normal of the plane.
		Plane(Vector3 normal, Vector3 point)
			: normal(normal.Normalized()), distance(Vector3::Dot(normal, point))
		{}

		// Creates a plane from the normal of it and the distance from origin along the normal.
		Plane(Vector3 normal, float distance)
			: normal(normal.Normalized()), distance(distance)
		{}

		// Gets the closest point on the plane.
		Vector3 ClosestPointOnPlane(Vector3 point)
		{
			return point - (Vector3::Dot(normal, point) - distance) * normal;
		}

		// Positive on the side the normal points to, negative on the other.
		float SignedDistance(const Vector3& point) const
		{
			return Vector3::Dot(normal, point) - distance;
		}
	};
#pragma endregion

	// The volume of a tetrahedron defined by the points a, b, c, d
	inline float TetrahedronVolume(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		// V = 1/6((c-a) x (b-a)) . (d-a)
		return Vector3::Dot(Vector3::Cross(c - a, b - a), d - a) / 6.0f;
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
}