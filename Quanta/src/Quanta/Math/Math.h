#pragma once

#include <qtpch.h>

namespace Quanta::Math
{
#pragma region Vector3
	struct Vector3
	{
	public:
		float x, y, z;

		Vector3():
			x(.0f), y(.0f), z(.0f) {}

		Vector3(float x, float y, float z) :
			x(x), y(y), z(z) {}

		float Length() const
		{
			return sqrt(x * x + y * y + z * z);
		}

		float SqrLength() const
		{
			return x * x + y * y + z * z;
		}

		static Vector3 Zero()
		{
			return Vector3(0.0f, 0.0f, 0.0f);
		}

		static Vector3 One()
		{
			return Vector3(1.0f, 1.0f, 1.0f);
		}
	
		// Static Methods
		// Common operations
		static float Distance(const Vector3& a, const Vector3& b)
		{
			return std::sqrt(Vector3::DistanceSquared(a, b));
		}

		static float DistanceSquared(const Vector3& a, const Vector3& b)
		{
			const float dx = a.x - b.x;
			const float dy = a.y - b.y;
			const float dz = a.z - b.z;
			return dx * dx + dy * dy + dz * dz;
		}

		static Vector3 Cross(const Vector3& lhs, const Vector3& rhs)
		{
			return Vector3(
				lhs.y * rhs.z - lhs.z * rhs.y,
				lhs.z * rhs.x - lhs.x * rhs.z,
				lhs.x * rhs.y - lhs.y * rhs.x);
		}

		static float Dot(const Vector3& lhs, const Vector3& rhs)
		{
			return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
		}
	};

	inline bool operator==(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
	}

	inline bool operator==(const Vector3& lhs, const float rhs)
	{
		return lhs.x == rhs && lhs.y == rhs && lhs.z == rhs;
	}

	inline bool operator<(const Vector3& lhs, const float rhs)
	{
		return lhs.x < rhs && lhs.y < rhs && lhs.z < rhs;
	}

	inline bool operator>(const Vector3& lhs, const float rhs)
	{
		return lhs.x > rhs && lhs.y > rhs && lhs.z > rhs;
	}

	inline Vector3 operator+(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z);
	}

	inline Vector3& operator+=(Vector3& lhs, const Vector3& rhs)
	{
		lhs.x += rhs.x;
		lhs.y += rhs.y;
		lhs.z += rhs.z;
		return lhs;
	}

	inline Vector3 operator-(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z);
	}

	inline Vector3 operator*(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
	}

	inline Vector3 operator*(const float lhs, const Vector3& rhs)
	{
		return Vector3(lhs * rhs.x, lhs * rhs.y, lhs * rhs.z);
	}

	inline Vector3 operator/(const Vector3& lhs, const float rhs)
	{
		return Vector3(lhs.x / rhs, lhs.y / rhs, lhs.z / rhs);
	}
#pragma endregion

#pragma region Quaternion
	struct Quaternion
	{
	public:
		float x, y, z, w;

		Quaternion() :
			x(0.0f), y(0.0f), z(0.0f), w(1.0f) {}

		Quaternion(float x, float y, float z, float w) :
			x(x), y(y), z(z), w(w) {}

		static Quaternion Identity()
		{
			return Quaternion(0.0f, 0.0f, 0.0f, 1.0f);
		}

		// Returns this quaternion scaled to unit length (identity if it has no length).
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

		// Static Methods
		// Static Methods
		static float Dot(const Quaternion& lhs, const Quaternion& rhs)
		{
			return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z + lhs.w * rhs.w;
		}

		// Returns the inverse of the given rotation.
		// Returns the inverse of the given rotation.
		static Quaternion Inverse(const Quaternion& rotation)
		{
			const float lengthSq = rotation.x * rotation.x + rotation.y * rotation.y +
				rotation.z * rotation.z + rotation.w * rotation.w;
			if (lengthSq < 1e-12f)
				return Quaternion();      // no valid inverse, return identity

			const float invLengthSq = 1.0f / lengthSq;
			return Quaternion(-rotation.x * invLengthSq, -rotation.y * invLengthSq,
				-rotation.z * invLengthSq, rotation.w * invLengthSq);
		}

		// Creates a quaternion from given euler angles.
		// Creates a quaternion from given euler angles.
		static Quaternion Euler(const Vector3& angles)
		{
			return Euler(angles.x, angles.y, angles.z);
		}

		// Creates a quaternion from given euler angles.
		// Creates a quaternion from given euler angles.
		static Quaternion Euler(const float x, const float y, const float z)
		{
			// Degrees to radians, and half of the angle since quaternions use half angles.
			constexpr float kHalfDegToRad = 0.5f * 3.14159265358979323846f / 180.0f;

			const float sx = std::sin(x * kHalfDegToRad), cx = std::cos(x * kHalfDegToRad);
			const float sy = std::sin(y * kHalfDegToRad), cy = std::cos(y * kHalfDegToRad);
			const float sz = std::sin(z * kHalfDegToRad), cz = std::cos(z * kHalfDegToRad);

			return Quaternion(
				sx * cy * cz + cx * sy * sz,
				cx * sy * cz - sx * cy * sz,
				cx * cy * sz - sx * sy * cz,
				cx * cy * cz + sx * sy * sz);
		}

	};

	inline bool operator==(const Quaternion& lhs, const Quaternion& rhs)
	{
		return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z && lhs.w == rhs.w;
	}

	inline Quaternion operator*(const Quaternion& lhs, const Quaternion& rhs)
	{
		return Quaternion(
			lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
			lhs.w * rhs.y + lhs.y * rhs.w + lhs.z * rhs.x - lhs.x * rhs.z,
			lhs.w * rhs.z + lhs.z * rhs.w + lhs.x * rhs.y - lhs.y * rhs.x,
			lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z);
	}

#pragma endregion

#pragma region Pose
	struct Pose
	{
	public:
		Vector3 position;
		Quaternion rotation;

		Pose() :
			position(), rotation() {}

		Pose(const Vector3& pos, const Quaternion& rot) :
			position(pos), rotation(rot) {}

		static Pose Identity()
		{
			return Pose(Vector3::Zero(), Quaternion::Identity());
		}

		// Transforms a point from local space to world space.
		// Transforms a point from local space to world space.
		Vector3 TransformPoint(const Vector3& point) const
		{
			const Vector3 rotated = rotation.Rotate(point);
			return Vector3(rotated.x + position.x, rotated.y + position.y, rotated.z + position.z);
		}
	};
#pragma endregion

#pragma region Bounds
	
	/// <summary>
	/// An Axis Aligned Bounding Box
	/// </summary>
	struct Bounds
	{
		Vector3 min;
		Vector3 max;

		Bounds()
			:min(Vector3::Zero()), max(Vector3::Zero()) {}

		Bounds(const Vector3& center, const Vector3& extents)
			: min(center - extents/2.0f), max(center + extents/2.0f) {}

		Vector3 Center() const
		{
			return Vector3((min.x + max.x) / 2.0f, (min.y + max.y) / 2.0f, (min.z + max.z) / 2.0f);
		}

		Vector3 Extents() const
		{
			return Vector3((max.x - min.x) / 2.0f, (max.y - min.y) / 2.0f, (max.z - min.z) / 2.0f);
		}

		/// <summary>
		/// Grow to encapsulate another bounds.
		/// </summary>
		/// <param name="b">The bounds to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		/// <summary>
		/// Grow to encapsulate another bounds.
		/// </summary>
		/// <param name="b">The bounds to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		bool Encapsulate(const Bounds& b)
		{
			bool changed = false;
			if (b.min.x < min.x)
			{
				this->min.x = b.min.x;
				changed = true;
			}

			if (b.min.y < this->min.y)
			{
				this->min.y = b.min.y;
				changed = true;
			}

			if (b.min.z < this->min.z)
			{
				this->min.z = b.min.z;
				changed = true;
			}

			if (this->max.x < b.max.x)
			{
				this->max.x = b.max.x;
				changed = true;
			}

			if (this->max.y < b.max.y)
			{
				this->max.y = b.max.y;
				changed = true;
			}

			if (this->max.z < b.max.z)
			{
				this->max.z = b.max.z;
				changed = true;
			}

			return changed;
		}

		/// <summary>
		/// Grow to encapsulate a point.
		/// </summary>
		/// <param name="p">The point to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		/// <summary>
		/// Grow to encapsulate a point.
		/// </summary>
		/// <param name="p">The point to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		bool Encapsulate(const Vector3& p)
		{
			bool changed = false;
			if (p.x < min.x)
			{
				this->min.x = p.x;
				changed = true;
			}

			if (p.y < this->min.y)
			{
				this->min.y = p.y;
				changed = true;
			}

			if (p.z < this->min.z)
			{
				this->min.z = p.z;
				changed = true;
			}

			if (this->max.x < p.x)
			{
				this->max.x = p.x;
				changed = true;
			}

			if (this->max.y < p.y)
			{
				this->max.y = p.y;
				changed = true;
			}

			if (this->max.z < p.z)
			{
				this->max.z = p.z;
				changed = true;
			}

			return changed;
		}
	
		/// <summary>
		/// Clamps a point in the bounds.
		/// </summary>
		/// <param name="point">The point</param>
		/// <returns>The clamped point.</returns>
		Vector3 Clamp(const Vector3& point) const
		{
			return Vector3(
				std::clamp(point.x, min.x, max.x),
				std::clamp(point.y, min.y, max.y),
				std::clamp(point.z, min.z, max.z));
		}
	};

#pragma endregion

#pragma region Generic
	inline float TetrahedronVolume(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		// V = 1/6((c-a) x (b-a)) . (d-a)
		return Vector3::Dot(Vector3::Cross(c - a, b - a), d - a) / 6.0f;
	}
#pragma endregion

}