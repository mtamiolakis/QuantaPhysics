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

		Ray() = default;

		Ray(const Math::Vector3& origin, const Math::Vector3& direction)
			:origin(origin), direction(direction)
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
}