#pragma once

#include <QUANTA_API.h>

namespace Quanta::Math
{
	struct QUANTA_API Vector3
	{
	public:
		float x, y, z;

		Vector3() :
			x(.0f), y(.0f), z(.0f) {}

		Vector3(int val)
			: x(val), y(val), z(val) {}

		Vector3(float x, float y, float z) :
			x(x), y(y), z(z) {}

		inline Vector3 operator+(const Vector3& v) const
		{
			return Vector3(this->x + v.x, this->y + v.y, this->z + v.z);
		}

		static Vector3 Zero()
		{
			return Vector3(0.0f, 0.0f, 0.0f);
		}

		static Vector3 One()
		{
			return Vector3(1.0f, 1.0f, 1.0f);
		}
	};
}