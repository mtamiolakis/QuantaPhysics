#pragma once

#include <qtpch.h>

namespace Quanta::Math
{
	/** @addtogroup Math
	 *  @{ */
	constexpr float kPi = 3.14159265358979323846f;		///< Pi.
	constexpr float kDegToRad = kPi / 180.0f;			///< Multiply by this to convert degrees to radians.
	constexpr float kRadToDeg = 180.0f / kPi;			///< Multiply by this to convert radians to degrees.
	/** @} */

#pragma region Vector3
	/**
	 * @brief A 3D vector of floats.
	 * @ingroup Math
	 */
	struct Vector3
	{
	public:
		float x;	///< The X component.
		float y;	///< The Y component.
		float z;	///< The Z component.

		/** @brief Creates a vector with uninitialized components. `Vector3()` with parentheses is zero. */
		Vector3() = default;

		/** @brief Creates a vector from its components. */
		Vector3(float x, float y, float z) :
			x(x), y(y), z(z) {}

		/** @brief Returns (0, 0, 0). */
		static Vector3 Zero()
		{
			return Vector3();
		}

		/** @brief Returns (1, 1, 1). */
		static Vector3 One()
		{
			return Vector3(1.0f, 1.0f, 1.0f);
		}

		/** @brief Creates a vector with all components set to `number`. */
		static Vector3 FromNumber(float number)
		{
			return Vector3(number, number, number);
		}

		/** @brief Gets the length. */
		float Length() const
		{
			return sqrt(x * x + y * y + z * z);
		}

		/** @brief Gets the squared length. */
		float LengthSqr() const
		{
			return x * x + y * y + z * z;
		}

		/** @brief Returns the vector scaled to length 1. A zero vector gives NaNs, use NormalizedSafe if it can be zero. */
		Vector3 Normalized() const
		{
			float l = Length();
			return Vector3(x / l, y / l, z / l);
		}

		/** @brief Returns the vector scaled to length 1, or the zero vector unchanged. */
		Vector3 NormalizedSafe() const
		{
			float l = LengthSqr();

			if (l == 0)
			{
				return Vector3(*this);
			}

			l = sqrt(l);
			return Vector3(x / l, y / l, z / l);
		}

		/**
		 * @brief Gets a component.
		 * @param index 0 for X, 1 for Y, 2 for Z.
		 * @return The component.
		 */
		float& operator[](int index)
		{
			return (&x)[index];
		}

		/**
		 * @brief Gets a component.
		 * @param index 0 for X, 1 for Y, 2 for Z.
		 * @return The component.
		 */
		float operator[](int index) const
		{
			return (&x)[index];
		}

		/** @brief Gets the distance between two points. */
		static float Distance(const Vector3& a, const Vector3& b)
		{
			return std::sqrt(Vector3::DistanceSqr(a, b));
		}

		/** @brief Gets the squared distance between two points. */
		static float DistanceSqr(const Vector3& a, const Vector3& b)
		{
			const float dx = a.x - b.x;
			const float dy = a.y - b.y;
			const float dz = a.z - b.z;
			return dx * dx + dy * dy + dz * dz;
		}

		/** @brief Gets the cross product. */
		static Vector3 Cross(const Vector3& lhs, const Vector3& rhs)
		{
			return Vector3(
				lhs.y * rhs.z - lhs.z * rhs.y,
				lhs.z * rhs.x - lhs.x * rhs.z,
				lhs.x * rhs.y - lhs.y * rhs.x);
		}

		/** @brief Gets the dot product. */
		static float Dot(const Vector3& lhs, const Vector3& rhs)
		{
			return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
		}
	};

	/** @brief Returns `true` if all components are exactly equal, `false` otherwise. @relates Vector3 */
	inline bool operator==(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
	}

	/** @brief Returns `true` if all components equal the number, `false` otherwise. @relates Vector3 */
	inline bool operator==(const Vector3& lhs, const float rhs)
	{
		return lhs.x == rhs && lhs.y == rhs && lhs.z == rhs;
	}

	/** @brief Returns `true` if any component differs, `false` otherwise. @relates Vector3 */
	inline bool operator!=(const Vector3& lhs, const Vector3& rhs)
	{
		return !(lhs == rhs);
	}

	/** @brief Returns `true` if all components are less than the number, `false` otherwise. @relates Vector3 */
	inline bool operator<(const Vector3& lhs, const float rhs)
	{
		return lhs.x < rhs && lhs.y < rhs && lhs.z < rhs;
	}

	/** @brief Returns `true` if all components are greater than the number, `false` otherwise. @relates Vector3 */
	inline bool operator>(const Vector3& lhs, const float rhs)
	{
		return lhs.x > rhs && lhs.y > rhs && lhs.z > rhs;
	}

	/** @brief Adds two vectors. @relates Vector3 */
	inline Vector3 operator+(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z);
	}

	/** @brief Adds a number to each component. @relates Vector3 */
	inline Vector3 operator+(const float lhs, const Vector3& rhs)
	{
		return Vector3(lhs + rhs.x, lhs + rhs.y, lhs + rhs.z);
	}

	/** @brief Adds a number to each component. @relates Vector3 */
	inline Vector3 operator+(const Vector3& lhs, const float rhs)
	{
		return Vector3(lhs.x + rhs, lhs.y + rhs, lhs.z + rhs);
	}

	/** @brief Adds a vector. @relates Vector3 */
	inline Vector3& operator+=(Vector3& lhs, const Vector3& rhs)
	{
		lhs.x += rhs.x;
		lhs.y += rhs.y;
		lhs.z += rhs.z;
		return lhs;
	}

	/** @brief Adds a number to each component. @relates Vector3 */
	inline Vector3& operator+=(Vector3& lhs, const float rhs)
	{
		lhs.x += rhs;
		lhs.y += rhs;
		lhs.z += rhs;
		return lhs;
	}

	/** @brief Subtracts two vectors. @relates Vector3 */
	inline Vector3 operator-(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z);
	}

	/** @brief Subtracts a vector. @relates Vector3 */
	inline Vector3& operator-=(Vector3& lhs, const Vector3& rhs)
	{
		lhs.x -= rhs.x;
		lhs.y -= rhs.y;
		lhs.z -= rhs.z;
		return lhs;
	}

	/** @brief Subtracts a number from each component. @relates Vector3 */
	inline Vector3& operator-=(Vector3& lhs, const float rhs)
	{
		lhs.x -= rhs;
		lhs.y -= rhs;
		lhs.z -= rhs;
		return lhs;
	}

	/** @brief Negates a vector. @relates Vector3 */
	inline Vector3 operator-(const Vector3& v)
	{
		return Vector3(-v.x, -v.y, -v.z);
	}

	/** @brief Multiplies two vectors component by component. @relates Vector3 */
	inline Vector3 operator*(const Vector3& lhs, const Vector3& rhs)
	{
		return Vector3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
	}

	/** @brief Scales a vector. @relates Vector3 */
	inline Vector3 operator*(const float lhs, const Vector3& rhs)
	{
		return Vector3(lhs * rhs.x, lhs * rhs.y, lhs * rhs.z);
	}

	/** @brief Scales a vector. @relates Vector3 */
	inline Vector3 operator*(const Vector3& lhs, const float rhs)
	{
		return Vector3(lhs.x * rhs, lhs.y * rhs, lhs.z * rhs);
	}

	/** @brief Divides each component by a number. @relates Vector3 */
	inline Vector3 operator/(const Vector3& lhs, const float rhs)
	{
		return Vector3(lhs.x / rhs, lhs.y / rhs, lhs.z / rhs);
	}

	/** @brief Returns `true` if every component is less than the other vector's, `false` otherwise. @relates Vector3 */
	inline bool operator<(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x < rhs.x && lhs.y < rhs.y && lhs.z < rhs.z;
	}

	/** @brief Returns `true` if every component is greater than the other vector's, `false` otherwise. @relates Vector3 */
	inline bool operator>(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x > rhs.x && lhs.y > rhs.y && lhs.z > rhs.z;
	}

	/** @brief Returns `true` if every component is less than or equal to the other vector's, `false` otherwise. @relates Vector3 */
	inline bool operator<=(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x <= rhs.x && lhs.y <= rhs.y && lhs.z <= rhs.z;
	}

	/** @brief Returns `true` if every component is greater than or equal to the other vector's, `false` otherwise. @relates Vector3 */
	inline bool operator>=(const Vector3& lhs, const Vector3& rhs)
	{
		return lhs.x >= rhs.x && lhs.y >= rhs.y && lhs.z >= rhs.z;
	}

#pragma endregion

#pragma region Quaternion
	/**
	 * @brief A rotation stored as a unit quaternion (x, y, z, w). The default is the identity.
	 * @ingroup Math
	 */
	struct Quaternion
	{
	public:
		float x;	///< The X component of the axis part.
		float y;	///< The Y component of the axis part.
		float z;	///< The Z component of the axis part.
		float w;	///< The angle part.

		/** @brief Creates the identity rotation. */
		Quaternion() :
			x(0.0f), y(0.0f), z(0.0f), w(1.0f) {}

		/** @brief Creates a quaternion from its components. Use FromEulerDegrees to create one from angles. */
		Quaternion(float x, float y, float z, float w) :
			x(x), y(y), z(z), w(w) {}

		/** @brief Returns the identity: no rotation. */
		static Quaternion Identity()
		{
			return Quaternion();
		}

		/**
		 * @brief Creates a rotation from Euler angles in degrees, applied around Z first, then X, then Y.
		 * @param angles The angles around X, Y and Z, in degrees.
		 * @return The rotation.
		 */
		static Quaternion FromEulerDegrees(const Vector3& angles)
		{
			return FromEulerDegrees(angles.x, angles.y, angles.z);
		}

		/**
		 * @brief Creates a rotation from Euler angles in degrees, applied around Z first, then X, then Y.
		 * @param x The angle around X, in degrees.
		 * @param y The angle around Y, in degrees.
		 * @param z The angle around Z, in degrees.
		 * @return The rotation.
		 */
		static Quaternion FromEulerDegrees(const float x, const float y, const float z)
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

		/** @brief Returns the quaternion scaled to length 1, or the identity if its length is zero. */
		Quaternion Normalized() const
		{
			const float lengthSq = x * x + y * y + z * z + w * w;
			if (lengthSq < 1e-12f)
				return Quaternion();

			const float invLength = 1.0f / std::sqrt(lengthSq);
			return Quaternion(x * invLength, y * invLength, z * invLength, w * invLength);
		}

		/**
		 * @brief Rotates a vector.
		 * @param v The vector.
		 * @return The rotated vector.
		 * @pre The quaternion has length 1.
		 */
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

		/** @brief Gets the length. A rotation has length 1. */
		float Length() const
		{
			return sqrt(x * x + y * y + z * z + w * w);
		}

		/** @brief Gets the squared length. */
		float LengthSqr() const
		{
			return x * x + y * y + z * z + w * w;
		}

		/** @brief Returns the inverse, for a quaternion of any length. The identity if its length is zero. */
		Quaternion Inverse() const
		{
			const float lengthSq = LengthSqr();
			if (lengthSq < 1e-12f)
				return Quaternion();      // no valid inverse, return identity

			const float invLengthSq = 1.0f / lengthSq;
			return Quaternion(-x * invLengthSq, -y * invLengthSq,
				-z * invLengthSq, w * invLengthSq);
		}

		/** @brief Returns the conjugate, which is the inverse of a quaternion of length 1 and faster than Inverse. */
		Quaternion Conjugate() const
		{
			return Quaternion(-x, -y, -z, w);
		}

		/**
		 * @brief Gets the Euler angles in degrees, in the order FromEulerDegrees uses.
		 * 
		 * @return The angles around X, Y and Z, in degrees.
		 * @pre The quaternion has length 1.
		 */
		Vector3 ToEulerDegrees() const
		{
			// sin(x) is the rotation matrix's -m12.
			const float sinX = 2.0f * (w * x - y * z);

			if (std::abs(sinX) >= 0.9999f)
			{
				// Gimbal lock: only the sum (or difference) of y and z is defined. Put it all in y.
				const float angleX = std::copysign(90.0f, sinX);
				const float angleY = std::atan2(-2.0f * (x * z - w * y), 1.0f - 2.0f * (y * y + z * z)) * kRadToDeg;   // atan2(-m20, m00)
				return Vector3(angleX, angleY, 0.0f);
			}

			const float angleX = std::asin(sinX) * kRadToDeg;
			const float angleY = std::atan2(2.0f * (x * z + w * y), 1.0f - 2.0f * (x * x + y * y)) * kRadToDeg;   // atan2(m02, m22)
			const float angleZ = std::atan2(2.0f * (x * y + w * z), 1.0f - 2.0f * (x * x + z * z)) * kRadToDeg;   // atan2(m10, m11)
			return Vector3(angleX, angleY, angleZ);
		}

		/** @brief Gets the dot product of two quaternions. */
		static float Dot(const Quaternion& lhs, const Quaternion& rhs)
		{
			return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z + lhs.w * rhs.w;
		}
	};

	/** @brief Returns `true` if all components are exactly equal, `false` otherwise. @relates Quaternion */
	inline bool operator==(const Quaternion& lhs, const Quaternion& rhs)
	{
		return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z && lhs.w == rhs.w;
	}

	/** @brief Combines two rotations: `rhs` first, then `lhs`. @relates Quaternion */
	inline Quaternion operator*(const Quaternion& lhs, const Quaternion& rhs)
	{
		return Quaternion(
			lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
			lhs.w * rhs.y + lhs.y * rhs.w + lhs.z * rhs.x - lhs.x * rhs.z,
			lhs.w * rhs.z + lhs.z * rhs.w + lhs.x * rhs.y - lhs.y * rhs.x,
			lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z);
	}

#pragma endregion

#pragma region Matrix3x3
	/**
	 * @brief A 3x3 matrix of floats, stored by columns. Used for rotations and inertia tensors.
	 * @ingroup Math
	 */
	struct Matrix3x3
	{
		Vector3 col[3]; ///< The columns.

		/** @brief Creates a matrix with uninitialized elements. */
		Matrix3x3() = default;

		/** @brief Creates a matrix from its columns. */
		Matrix3x3(const Vector3& c0, const Vector3& c1, const Vector3& c2)
			: col{ c0, c1, c2 }
		{}

		/** @brief Creates a matrix from its elements, written row by row: `mRC` is row R, column C. */
		Matrix3x3(const float m00, const float m01, const float m02,
				  const float m10, const float m11, const float m12,
				  const float m20, const float m21, const float m22)
			: col{ {m00, m10, m20}, {m01, m11, m21}, {m02,m12,m22} }
		{}

		/** @brief Creates a matrix with all elements set to `number`. */
		static Matrix3x3 FromNumber(const float number)
		{
			Matrix3x3 m;
			m.col[0] = m.col[1] = m.col[2] = Math::Vector3::FromNumber(number);

			return m;
		}

		/** @brief Creates a matrix with `d` on the diagonal and zeros elsewhere. */
		static Matrix3x3 Diagonal(const Vector3& d)
		{
			return Matrix3x3(Vector3(d.x, 0, 0), Vector3(0, d.y, 0), Vector3(0, 0, d.z));
		}

		/** @brief Returns the identity matrix. */
		static Matrix3x3 Identity()
		{
			return Matrix3x3::Diagonal(Vector3::One());
		}

		/**
		 * @brief Creates a rotation matrix.
		 * @param q The rotation. Must have length 1.
		 * @return The matrix.
		 */
		static Matrix3x3 RotationMatrix(const Quaternion& q) 
		{
			const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
			const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
			const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

			return Matrix3x3(
				Vector3(1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz), 2.0f * (xz - wy)),
				Vector3(2.0f * (xy - wz), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx)),
				Vector3(2.0f * (xz + wy), 2.0f * (yz - wx), 1.0f - 2.0f * (xx + yy)));
		}

		/** @brief Creates a matrix that scales each axis by `scale`. Same as Diagonal. */
		static Matrix3x3 Scale(const Vector3& scale)
		{
			return Diagonal(scale);
		}

		/** @brief Gets column `index`, 0 to 2. */
		Vector3& operator[](int index)
		{
			return col[index];
		}

		/** @brief Gets column `index`, 0 to 2. */
		const Vector3& operator[](int index) const 
		{
			return col[index];
		}

		/** @brief Returns the transpose. For a rotation, it's the inverse. */
		Matrix3x3 Transposed() const
		{
			return Matrix3x3(
				col[0].x, col[0].y, col[0].z,
				col[1].x, col[1].y, col[1].z,
				col[2].x, col[2].y, col[2].z);
		}

		/** @brief Returns the inverse. A matrix with a zero determinant gives infinities. */
		Matrix3x3 Inversed() const
		{
			const Vector3& c0 = col[0];
			const Vector3& c1 = col[1];
			const Vector3& c2 = col[2];

			const Vector3 t0 = Vector3(c1.x, c2.x, c0.x);
			const Vector3 t1 = Vector3(c1.y, c2.y, c0.y);
			const Vector3 t2 = Vector3(c1.z, c2.z, c0.z);

			const Vector3 t0yzx = Vector3(t0.y, t0.z, t0.x);
			const Vector3 t1yzx = Vector3(t1.y, t1.z, t1.x);
			const Vector3 t2yzx = Vector3(t2.y, t2.z, t2.x);

			const Vector3 m0 = t1 * t2yzx - t1yzx * t2;
			const Vector3 m1 = t0yzx * t2 - t0 * t2yzx;
			const Vector3 m2 = t0 * t1yzx - t0yzx * t1;

			const Vector3 v = Vector3(t0.z, t0.x, t0.y) * m0;

			float rcpDet = 1.0f / (v.x + v.y + v.z);
			return Matrix3x3(rcpDet * m0, rcpDet * m1, rcpDet * m2);
		}

		/** @brief Returns the matrix with every element made positive. */
		Matrix3x3 Abs() const
		{
			return Matrix3x3(
				Vector3(std::abs(col[0].x), std::abs(col[0].y), std::abs(col[0].z)),
				Vector3(std::abs(col[1].x), std::abs(col[1].y), std::abs(col[1].z)),
				Vector3(std::abs(col[2].x), std::abs(col[2].y), std::abs(col[2].z)));
		}

		/** @brief Gets the determinant. */
		float Determinant() const
		{
			const Vector3& c0 = col[0];
			const Vector3& c1 = col[1];
			const Vector3& c2 = col[2];

			float m00 = c1.y * c2.z - c1.z * c2.y;
			float m01 = c0.y * c2.z - c0.z * c2.y;
			float m02 = c0.y * c1.z - c0.z * c1.y;

			return c0.x * m00 - c1.x * m01 + c2.x * m02;
		}
	
		/**
		 * @brief Gets the rotation of a rotation matrix.
		 * @return The rotation.
		 * @pre The matrix is a rotation: orthonormal, with a determinant of 1.
		 */
		Quaternion Rotation() const
		{
			// m(r, c) = col[c][r]
			const float m00 = col[0].x, m01 = col[1].x, m02 = col[2].x;
			const float m10 = col[0].y, m11 = col[1].y, m12 = col[2].y;
			const float m20 = col[0].z, m21 = col[1].z, m22 = col[2].z;

			// Divides by the largest of the four candidates, so the result stays accurate for every rotation.
			const float trace = m00 + m11 + m22;
			if (trace > 0.0f)
			{
				const float s = 2.0f * std::sqrt(trace + 1.0f);
				return Quaternion((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s).Normalized();
			}
			if (m00 > m11 && m00 > m22)
			{
				const float s = 2.0f * std::sqrt(1.0f + m00 - m11 - m22);
				return Quaternion(0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s).Normalized();
			}
			if (m11 > m22)
			{
				const float s = 2.0f * std::sqrt(1.0f + m11 - m00 - m22);
				return Quaternion((m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s).Normalized();
			}
			const float s = 2.0f * std::sqrt(1.0f + m22 - m00 - m11);
			return Quaternion((m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s).Normalized();
		}

		/** @brief Creates the cross product matrix: `Skew(a) * v` equals `Cross(a, v)`. */
		static Matrix3x3 Skew(const Vector3& a)
		{
			return Matrix3x3(
				Vector3(0.0f, a.z, -a.y),
				Vector3(-a.z, 0.0f, a.x),
				Vector3(a.y, -a.x, 0.0f));
		}

		/** @brief Creates the outer product `a * b^T`: element (r, c) is `a[r] * b[c]`. */
		static Matrix3x3 OuterProduct(const Vector3& a, const Vector3& b)
		{
			return Matrix3x3(b.x * a, b.y * a, b.z * a);   // column c is a * b[c]
		}
	};

	/** @brief Transforms a vector by the matrix. @relates Matrix3x3 */
	inline Vector3 operator*(const Matrix3x3& m, const Vector3& v)
	{
		return v.x * m.col[0] + v.y * m.col[1] + v.z * m.col[2];
	}

	/** @brief Multiplies two matrices: `b` is applied first, then `a`. @relates Matrix3x3 */
	inline Matrix3x3 operator*(const Matrix3x3& a, const Matrix3x3& b)
	{
		return Matrix3x3(a * b.col[0], a * b.col[1], a * b.col[2]);
	}

	/** @brief Scales every element. @relates Matrix3x3 */
	inline Matrix3x3 operator*(const Matrix3x3& lhs, const float rhs) { return Matrix3x3(lhs.col[0] * rhs, lhs.col[1] * rhs, lhs.col[2]*rhs); }

	/** @brief Scales every element. @relates Matrix3x3 */
	inline Matrix3x3 operator*(const float lhs, const Matrix3x3& rhs) { return Matrix3x3(lhs * rhs.col[0], lhs * rhs.col[1], lhs * rhs.col[2]); }

	/** @brief Adds two matrices. @relates Matrix3x3 */
	inline Matrix3x3 operator+(const Matrix3x3& lhs, const Matrix3x3& rhs) { return Matrix3x3(lhs.col[0] + rhs.col[0], lhs.col[1] + rhs.col[1], lhs.col[2] + rhs.col[2]); }

	/** @brief Subtracts two matrices. @relates Matrix3x3 */
	inline Matrix3x3 operator-(const Matrix3x3& lhs, const Matrix3x3& rhs) { return Matrix3x3(lhs.col[0] - rhs.col[0], lhs.col[1] - rhs.col[1], lhs.col[2] - rhs.col[2]); }

	// Eigen-decomposition of a symmetric matrix (Jacobi rotations): m = axes * Diagonal(values) * axes^T.
	// 'axes' holds the eigenvectors as columns and is a rotation matrix.
	inline void DiagonalizeSymmetric(const Matrix3x3& m, Vector3& values, Matrix3x3& axes)
	{
		// Working copies as row/column arrays: a(r, c) = m.col[c][r].
		float a[3][3], v[3][3];
		for (int r = 0; r < 3; r++)
			for (int c = 0; c < 3; c++)
			{
				a[r][c] = m.col[c][r];
				v[r][c] = (r == c) ? 1.0f : 0.0f;
			}

		const float scale = std::abs(a[0][0]) + std::abs(a[1][1]) + std::abs(a[2][2]) + 1e-30f;
		const int pairs[3][2] = { { 0, 1 }, { 0, 2 }, { 1, 2 } };

		for (int sweep = 0; sweep < 32; sweep++)
		{
			// Done once what's off the diagonal is negligible next to what's on it.
			if (std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]) < 1e-7f * scale)
				break;

			for (const auto& pair : pairs)
			{
				const int p = pair[0], q = pair[1];
				if (std::abs(a[p][q]) < 1e-30f)
					continue;

				// The rotation that zeroes a(p, q): t = tan(angle), the smaller root of t^2 + 2*theta*t - 1 = 0.
				const float theta = (a[q][q] - a[p][p]) / (2.0f * a[p][q]);
				const float t = (theta >= 0.0f ? 1.0f : -1.0f) / (std::abs(theta) + std::sqrt(theta * theta + 1.0f));
				const float c = 1.0f / std::sqrt(t * t + 1.0f);
				const float s = t * c;

				// a = J^T a J, v = v J
				for (int k = 0; k < 3; k++) { const float x = a[k][p], y = a[k][q]; a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
				for (int k = 0; k < 3; k++) { const float x = a[p][k], y = a[q][k]; a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
				for (int k = 0; k < 3; k++) { const float x = v[k][p], y = v[k][q]; v[k][p] = c * x - s * y; v[k][q] = s * x + c * y; }
			}
		}

		values = Vector3(a[0][0], a[1][1], a[2][2]);
		axes = Matrix3x3(
			Vector3(v[0][0], v[1][0], v[2][0]),
			Vector3(v[0][1], v[1][1], v[2][1]),
			Vector3(v[0][2], v[1][2], v[2][2]));

		// A rotation needs a right-handed basis: flip the last axis if they came out mirrored.
		// Flipping an eigenvector keeps it an eigenvector, with the same value.
		if (axes.Determinant() < 0.0f)
			axes.col[2] = -1.0f * axes.col[2];
	}

#pragma endregion

#pragma region Pose
	/**
	 * @brief A position and a rotation: where something is and how it's turned.
	 * @ingroup Math
	 */
	struct Pose
	{
	public:
		Vector3 position;		///< The position.
		Quaternion rotation;	///< The rotation. Must have length 1.

		/** @brief Creates the identity pose: at the origin, not rotated. */
		Pose() :
			position(), rotation() {}

		/**
		 * @brief Creates a pose.
		 * @param pos The position.
		 * @param rot The rotation. Must have length 1.
		 */
		Pose(const Vector3& pos, const Quaternion& rot) :
			position(pos), rotation(rot) {}

		/** @brief Returns the identity pose: at the origin, not rotated. */
		static Pose Identity()
		{
			return Pose(Vector3::Zero(), Quaternion::Identity());
		}

		/** @brief Returns the inverse, which undoes this pose: `pose * pose.Inverse()` is the identity. */
		Math::Pose Inverse() const
		{
			const Math::Quaternion inverseRotation = rotation.Conjugate();
			return Math::Pose(inverseRotation.Rotate(-1.0f * position), inverseRotation);
		}

		/**
		 * @brief Transforms a point from this pose's local space to world space.
		 * @param point The point, in local space.
		 * @return The point, in world space.
		 */
		Vector3 LocalToWorld(const Vector3& point) const
		{
			return position + rotation.Rotate(point);
		}

		/**
		 * @brief Transforms a point from world space to this pose's local space.
		 * @param point The point, in world space.
		 * @return The point, in local space.
		 */
		Vector3 WorldToLocal(const Vector3& point) const
		{
			return rotation.Conjugate().Rotate(point - position);
		}

		/**
		 * @brief Transforms a pose from this pose's local space to world space.
		 * @param local The pose, in local space.
		 * @return The pose, in world space.
		 */
		Pose LocalToWorld(const Pose& local) const
		{
			return Pose(LocalToWorld(local.position), (rotation * local.rotation).Normalized());
		}

		/**
		 * @brief Transforms a pose from world space to this pose's local space.
		 * @param world The pose, in world space.
		 * @return The pose, in local space.
		 */
		Pose WorldToLocal(const Pose& world) const
		{
			const Quaternion inverseRotation = rotation.Conjugate();
			return Pose(inverseRotation.Rotate(world.position - position), (inverseRotation * world.rotation).Normalized());
		}

		/**
		 * @brief Rotates a direction from this pose's local space to world space, without moving it.
		 * @param direction The direction, in local space.
		 * @return The direction, in world space.
		 */
		Vector3 DirectionLocalToWorld(const Vector3& direction) const
		{
			return rotation.Rotate(direction);
		}

		/**
		 * @brief Rotates a direction from world space to this pose's local space, without moving it.
		 * @param direction The direction, in world space.
		 * @return The direction, in local space.
		 */
		Vector3 DirectionWorldToLocal(const Vector3& direction) const
		{
			return rotation.Conjugate().Rotate(direction);
		}
	};

	/** @brief Combines two poses: `rhs` is in the local space of `lhs`, and the result is `rhs` in the space `lhs` is in. @relates Pose */
	inline Pose operator*(const Pose& lhs, const Pose& rhs)
	{
		return Pose(lhs.LocalToWorld(rhs.position), lhs.rotation * rhs.rotation);
	}
#pragma endregion

#pragma region Bounds
	/**
	 * @brief An axis-aligned box, stored as its `min` and `max` corners.
	 * @ingroup Math
	 */
	struct Bounds
	{
		Vector3 min;	///< The corner with the smallest coordinates.
		Vector3 max;	///< The corner with the largest coordinates.

		/** @brief Creates bounds with uninitialized corners. */
		Bounds() = default;

		/**
		 * @brief Creates bounds from their center and half extents.
		 * @param center The center.
		 * @param halfExtents Half the size along each axis.
		 */
		Bounds(const Vector3& center, const Vector3& halfExtents)
			: min(center - halfExtents), max(center + halfExtents) {}

		/**
		 * @brief Returns the smallest bounds that contain both bounds.
		 * @param a The first bounds.
		 * @param b The second bounds.
		 * @return The combined bounds.
		 */
		static Bounds Combine(const Bounds& a, const Bounds& b)
		{
			return
			{
				Vector3(std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)),
				Vector3(std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y), std::max(a.max.z, b.max.z))
			};
		}

		/**
		 * @brief Creates bounds from their two corners.
		 * @param min The corner with the smallest coordinates.
		 * @param max The corner with the largest coordinates.
		 * @return The bounds.
		 */
		static Bounds FromMinMax(const Vector3& min, const Vector3& max)
		{
			Bounds b;
			b.min = min;
			b.max = max;
			return b;
		}

		/** @brief Returns empty bounds at the origin. */
		static Bounds Zero()
		{
			Bounds b;
			b.min = Vector3::Zero();
			b.max = Vector3::Zero();

			return b;
		}

		/** @brief Gets the center. */
		Vector3 Center() const
		{
			return Vector3((min.x + max.x) / 2.0f, (min.y + max.y) / 2.0f, (min.z + max.z) / 2.0f);
		}

		/** @brief Gets half the size along each axis. */
		Vector3 HalfExtents() const
		{
			return (max - min) / 2.0f;
		}

		/**
		 * @brief Tests whether a point is inside the bounds.
		 * @param point The point.
		 * @return `true` if the point is inside the bounds or on their surface, `false` otherwise.
		 */
		bool Contains(const Vector3& point) const
		{
			return point.x >= min.x && point.x <= max.x &&
				point.y >= min.y && point.y <= max.y &&
				point.z >= min.z && point.z <= max.z;
		}

		/**
		 * @brief Tests whether other bounds are completely inside these.
		 * @param other The other bounds.
		 * @return `true` if `other` is inside these bounds, touching their surface from inside included, `false` otherwise.
		 */
		bool Contains(const Bounds& other) const
		{
			return other.min.x >= min.x && other.max.x <= max.x &&
				other.min.y >= min.y && other.max.y <= max.y &&
				other.min.z >= min.z && other.max.z <= max.z;
		}

		/**
		 * @brief Gets the point of the bounds closest to a point.
		 * @param point The point.
		 * @return The closest point. A point inside the bounds is returned unchanged.
		 */
		Vector3 ClosestPointOnBounds(const Vector3& point) const
		{
			return Vector3(
				std::clamp(point.x, min.x, max.x),
				std::clamp(point.y, min.y, max.y),
				std::clamp(point.z, min.z, max.z));
		}

		/**
		 * @brief Grows the bounds to contain other bounds.
		 * @param b The bounds to contain.
		 * @return `true` if the bounds grew, `false` otherwise.
		 */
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

		/**
		 * @brief Grows the bounds to contain a point.
		 * @param p The point to contain.
		 * @return `true` if the bounds grew, `false` otherwise.
		 */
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
	
		/**
		 * @brief Clamps a point into the bounds. Same as ClosestPointOnBounds.
		 * @param point The point.
		 * @return The clamped point.
		 */
		Vector3 Clamp(const Vector3& point) const
		{
			return Vector3(
				std::clamp(point.x, min.x, max.x),
				std::clamp(point.y, min.y, max.y),
				std::clamp(point.z, min.z, max.z));
		}

		/** @brief Gets the total area of the six faces. */
		float SurfaceArea() const
		{
			const Vector3 d = max - min;
			return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
		}

		/**
		 * @brief Tests whether the bounds overlap other bounds.
		 * @param other The other bounds.
		 * @return `true` if the bounds overlap or touch, `false` otherwise.
		 */
		bool Overlaps(const Bounds& other) const
		{
			return min.x <= other.max.x && max.x >= other.min.x &&
				min.y <= other.max.y && max.y >= other.min.y &&
				min.z <= other.max.z && max.z >= other.min.z;
		}

		/**
		 * @brief Tests whether a ray hits the bounds. A ray that starts inside hits.
		 * @param origin Where the ray starts.
		 * @param direction The ray's direction, normalized.
		 * @param maxDistance How far the ray reaches.
		 * @return `true` if the ray hits within `maxDistance`, `false` otherwise.
		 */
		bool Raycast(const Math::Vector3& origin, const Math::Vector3 direction, float maxDistance) const
		{
			float tMin = 0.0f;
			float tMax = maxDistance;

			for (int i = 0; i < 3; i++)
			{
				if (std::abs(direction[i]) < 1e-8f)
				{
					// Parallel to this slab: only a hit if the origin is between its two planes.
					if (origin[i] < min[i] || origin[i] > max[i])
						return false;
					continue;
				}

				const float invD = 1.0f / direction[i];
				float t1 = (min[i] - origin[i]) * invD;
				float t2 = (max[i] - origin[i]) * invD;
				if (t1 > t2)
					std::swap(t1, t2);

				tMin = std::max(tMin, t1);
				tMax = std::min(tMax, t2);

				if (tMin > tMax)
					return false;
			}

			return true;
		}
	};

#pragma endregion

}