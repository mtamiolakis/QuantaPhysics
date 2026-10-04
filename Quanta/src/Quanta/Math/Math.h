#pragma once

#include <QUANTA_API.h>

namespace Quanta::Math
{
#pragma region Vector3
	struct QUANTA_API Vector3
	{
	public:
		float x, y, z;

		Vector3();

		Vector3(float val);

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
	
		// Static Methods
		static float Distance(const Vector3& a, const Vector3& b);

		static float DistanceSquared(const Vector3& a, const Vector3& b);

		static Vector3 Cross(const Vector3& lhs, const Vector3& rhs);

		static float Dot(const Vector3& lhs, const Vector3& rhs);
	};

	QUANTA_API bool operator==(const Vector3& lhs, const Vector3& rhs);
	QUANTA_API Vector3 operator+(const Vector3& lhs, const Vector3& rhs);
	QUANTA_API Vector3& operator+=(Vector3& lhs, const Vector3& rhs);
	QUANTA_API Vector3 operator-(const Vector3& lhs, const Vector3& rhs);
	QUANTA_API Vector3 operator*(const Vector3& lhs, const Vector3& rhs);
	QUANTA_API Vector3 operator*(const float lhs, const Vector3& rhs);
	QUANTA_API Vector3 operator/(const Vector3& lhs, const float rhs);

#pragma endregion

#pragma region Quaternion
	struct QUANTA_API Quaternion
	{
	public:
		float x, y, z, w;

		Quaternion();

		Quaternion(float x, float y, float z, float w);

		static Quaternion Identity();

		// Returns this quaternion scaled to unit length (identity if it has no length).
		Quaternion Normalized() const;

		// Rotates a vector by this quaternion. The quaternion must be unit length.
		Vector3 Rotate(const Vector3& v) const;

		// Static Methods
		static float Dot(const Quaternion& lhs, const Quaternion& rhs);

		// Returns the inverse of the given rotation.
		static Quaternion Inverse(const Quaternion& rotation);

		// Creates a quaternion from given euler angles.
		static Quaternion Euler(const Vector3& angles);

		// Creates a quaternion from given euler angles.
		static Quaternion Euler(const float x, const float y, const float z);

	};

	QUANTA_API bool operator==(const Quaternion& lhs, const Quaternion& rhs);
	QUANTA_API Quaternion operator*(const Quaternion& lhs, const Quaternion& rhs);

#pragma endregion

#pragma region Pose
	struct QUANTA_API Pose
	{
	public:
		Vector3 position;
		Quaternion rotation;

		Pose() :
			position(), rotation() {}

		Pose(const Vector3& pos, const Quaternion& rot) :
			position(pos), rotation(rot) {}

		static Pose Identity();

		// Transforms a point from local space to world space.
		Vector3 TransformPoint(const Vector3& point) const;
	};
#pragma endregion

#pragma region Bounds
	
	/// <summary>
	/// An Axis Aligned Bounding Box
	/// </summary>
	struct QUANTA_API Bounds
	{
		Vector3 min;
		Vector3 max;

		Bounds();

		Bounds(const Vector3& min, const Vector3& max);

		Vector3 Center() const;

		/// <summary>
		/// Grow to encapsulate another bounds.
		/// </summary>
		/// <param name="b">The bounds to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		bool Encapsulate(const Bounds& b);

		/// <summary>
		/// Grow to encapsulate a point.
		/// </summary>
		/// <param name="p">The point to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		bool Encapsulate(const Vector3& p);
	};

#pragma endregion

#pragma region Generic
	float TetrahedronVolume(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d);
#pragma endregion

}