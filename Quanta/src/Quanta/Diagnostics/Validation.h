#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>

#include <cmath>

// Tests for the input checks (QT_ASSERT conditions).
namespace Quanta::Validation
{
	inline bool IsFinite(float v) { return std::isfinite(v); }
	inline bool IsFinite(const Math::Vector3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
	inline bool IsFinite(const Math::Quaternion& q) { return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w); }

	inline bool IsNonNegative(float v) { return std::isfinite(v) && v >= 0.0f; }
	inline bool IsPositive(float v) { return std::isfinite(v) && v > 0.0f; }
	inline bool IsPositive(const Math::Vector3& v) { return IsPositive(v.x) && IsPositive(v.y) && IsPositive(v.z); }
	inline bool IsInUnitRange(float v) { return std::isfinite(v) && v >= 0.0f && v <= 1.0f; }

	// The engine normalizes rotations itself: they only need to be finite and not zero.
	inline bool IsValidRotation(const Math::Quaternion& q)
	{
		return IsFinite(q) && (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-12f;
	}

	inline bool IsValidPose(const Math::Pose& p) { return IsFinite(p.position) && IsValidRotation(p.rotation); }

	inline bool IsIndex(int index, size_t count) { return index >= 0 && (size_t)index < count; }
	inline bool IsIndex(uint32_t index, size_t count) { return (size_t)index < count; }

	// A disabled limit is never read, so anything goes.
	inline bool IsValidLimit(const JointLimit& limit)
	{
		return !limit.enabled || (IsFinite(limit.limit) && IsNonNegative(limit.compliance) && IsInUnitRange(limit.restitution));
	}

	inline bool IsValidMotor(const JointMotor& motor)
	{
		return IsFinite(motor.target) && motor.maxForce >= 0.0f && IsNonNegative(motor.compliance) && IsNonNegative(motor.damping);
	}
}
