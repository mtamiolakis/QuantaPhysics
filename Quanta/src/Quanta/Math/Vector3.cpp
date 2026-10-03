#include <qtpch.h>

#include "Vector3.h"

namespace Quanta::Math 
{

	inline Vector3::Vector3() :
		x(.0f), y(.0f), z(.0f) {}

	inline Vector3::Vector3(int val)
		: x(val), y(val), z(val) {}

	inline Vector3::Vector3(float x, float y, float z) :
		x(x), y(y), z(z) {}

	float Vector3::Length() const
	{
		return sqrt(x*x + y*y + z*z);
	}

	float Vector3::SqrLength() const
	{
		return x * x + y * y + z * z;
	}


	Vector3 Quanta::Math::operator+(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs)
	{
		return Quanta::Math::Vector3(lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z);
	}

	Vector3& operator+=(Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs)
	{
		lhs.x += rhs.x;
		lhs.y += rhs.y;
		lhs.z += rhs.z;
		return lhs;
	}

	Vector3 Quanta::Math::operator-(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs)
	{
		return Quanta::Math::Vector3(lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z);
	}

	Vector3 operator*(const Quanta::Math::Vector3& lhs, const Quanta::Math::Vector3& rhs)
	{
		return Vector3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
	}

	Vector3 operator*(const float& lhs, const Quanta::Math::Vector3& rhs)
	{
		return Vector3(lhs * rhs.x, lhs * rhs.y, lhs * rhs.z);
	}

	Vector3 operator/(const Quanta::Math::Vector3& lhs, const float& rhs)
	{
		return Vector3(lhs.x / rhs, lhs.y / rhs, lhs.z / rhs);
	}

	// Common operations
	QUANTA_API inline float Distance(const Vector3& a, const Vector3& b)
	{
		return std::sqrt(DistanceSquared(a, b));
	}
	QUANTA_API inline float DistanceSquared(const Vector3& a, const Vector3& b)
	{
		const float dx = a.x - b.x;
		const float dy = a.y - b.y;
		const float dz = a.z - b.z;
		return dx * dx + dy * dy + dz * dz;
	}
}