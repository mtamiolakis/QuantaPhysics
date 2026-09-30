#pragma once

#include <QUANTA_API.h>

namespace Quanta::Math
{
	struct QUANTA_API Quaternion
	{
	public:
		float x, y, z, w;

		Quaternion():
			x(0.0f), y(0.0f), z(0.0f), w(1.0f) {}

		Quaternion(float x, float y, float z, float w) :
			x(x), y(y), z(z), w(w) {}
	};
}