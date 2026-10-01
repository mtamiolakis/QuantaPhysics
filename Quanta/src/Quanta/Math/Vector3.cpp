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

	float Vector3::Length()
	{
		return sqrt(x*x + y*y + z*z);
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
}