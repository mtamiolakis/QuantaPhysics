#pragma once

#include <QUANTA_API.h>

namespace Quanta::Math
{
	struct QUANTA_API Vector3
	{
	public:
		float x, y, z;

		Vector3(float x, float y, float z);

		Vector3 operator+(const Vector3& v);
	};
}