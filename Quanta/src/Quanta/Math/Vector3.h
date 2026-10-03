#pragma once

#include <QUANTA_API.h>

#include <cmath>

namespace Quanta::Math
{
	struct QUANTA_API Vector3
	{
	public:
		float x, y, z;

		Vector3();

		Vector3(int val);

		Vector3(float x, float y, float z);

		float Length() const;

		float SqrLength() const;

		static Vector3 Zero()
		{
			return Vector3(0.0f, 0.0f, 0.0f);
		}

		static Vector3 One()
		{
			return Vector3(1.0f, 1.0f, 1.0f);
		}
	};

	QUANTA_API Vector3 operator+(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs);
	QUANTA_API Vector3& operator+=(Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs);
	QUANTA_API Vector3 operator-(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs);
	QUANTA_API Vector3 operator*(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs);
	QUANTA_API Vector3 operator*(const float& lhs, const Quanta::Math::Vector3& rhs);
	QUANTA_API Vector3 operator/(const Quanta::Math::Vector3& lhs, const float& rhs);

	// Common operations
	QUANTA_API float Distance(const Vector3& a, const Vector3& b);

	QUANTA_API float DistanceSquared(const Vector3& a, const Vector3& b);
}