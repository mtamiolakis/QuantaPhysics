#pragma once

#include <QUANTA_API.h>

namespace Quanta::Math
{
	struct QUANTA_API Vector3
	{
	public:
		float x, y, z;

		Vector3(float x, float y, float z) :
			x(x), y(y), z(z) {}

		inline Vector3 operator+(const Vector3& v) const
		{
			return Vector3(this->x + v.x, this->y + v.y, this->z + v.z);
		}
	};
}