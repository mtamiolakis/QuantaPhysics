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

		static Quaternion Identity()
		{
			return Quaternion(0.0f, 0.0f, 0.0f, 1.0f);
		}

		// Returns this quaternion scaled to unit length (identity if it has no length).
		Quaternion Normalized() const
		{
			const float lengthSq = x * x + y * y + z * z + w * w;
			if (lengthSq < 1e-12f)
				return Quaternion();

			const float invLength = 1.0f / std::sqrt(lengthSq);
			return Quaternion(x * invLength, y * invLength, z * invLength, w * invLength);
		}

		// Rotates a vector by this quaternion. The quaternion must be unit length.
		Vector3 Rotate(const Vector3& v) const
		{
			// t = 2 * cross(q.xyz, v)
			const float tx = 2.0f * (y * v.z - z * v.y);
			const float ty = 2.0f * (z * v.x - x * v.z);
			const float tz = 2.0f * (x * v.y - y * v.x);

			// v' = v + w * t + cross(q.xyz, t)
			return Vector3(
				v.x + w * tx + (y * tz - z * ty),
				v.y + w * ty + (z * tx - x * tz),
				v.z + w * tz + (x * ty - y * tx));
		}
	};
}