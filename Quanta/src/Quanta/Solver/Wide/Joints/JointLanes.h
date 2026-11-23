#pragma once

#include <Quanta/Joints/Joint.h>
#include <Quanta/Math/Math.h>

#include <cstdint>

namespace Quanta
{
	template <int W>
	struct Vector3Lanes
	{
		float x[W], y[W], z[W];

		void Set(const int lane, const Math::Vector3& value)
		{
			x[lane] = value.x;
			y[lane] = value.y;
			z[lane] = value.z;
		}

		Math::Vector3 Get(const int lane) const { return Math::Vector3(x[lane], y[lane], z[lane]); }
	};

	template <int W>
	struct QuaternionLanes
	{
		float x[W], y[W], z[W], w[W];

		void Set(const int lane, const Math::Quaternion& value)
		{
			x[lane] = value.x;
			y[lane] = value.y;
			z[lane] = value.z;
			w[lane] = value.w;
		}

		Math::Quaternion Get(const int lane) const { return Math::Quaternion(x[lane], y[lane], z[lane], w[lane]); }
	};

	template <int W>
	struct PoseLanes
	{
		Vector3Lanes<W> position;
		QuaternionLanes<W> rotation;

		void Set(const int lane, const Math::Pose& value)
		{
			position.Set(lane, value.position);
			rotation.Set(lane, value.rotation);
		}

		Math::Pose Get(const int lane) const { return Math::Pose(position.Get(lane), rotation.Get(lane)); }
	};

	template <int W>
	struct JointLimitLanes
	{
		int32_t enabled[W];
		float restitution[W];
		float limit[W];
		float compliance[W];

		void Set(const int lane, const JointLimit& value)
		{
			enabled[lane] = value.enabled ? 1 : 0;
			restitution[lane] = value.restitution;
			limit[lane] = value.limit;
			compliance[lane] = value.compliance;
		}

		JointLimit Get(const int lane) const
		{
			JointLimit value;
			value.enabled = enabled[lane] != 0;
			value.restitution = restitution[lane];
			value.limit = limit[lane];
			value.compliance = compliance[lane];
			return value;
		}
	};

	template <int W>
	struct JointMotorLanes
	{
		int32_t mode[W];
		float target[W];
		float maxForce[W];
		float compliance[W];
		float damping[W];

		void Set(const int lane, const JointMotor& value)
		{
			mode[lane] = (int32_t)value.mode;
			target[lane] = value.target;
			maxForce[lane] = value.maxForce;
			compliance[lane] = value.compliance;
			damping[lane] = value.damping;
		}

		JointMotor Get(const int lane) const
		{
			JointMotor value;
			value.mode = (JointMotor::Mode)mode[lane];
			value.target = target[lane];
			value.maxForce = maxForce[lane];
			value.compliance = compliance[lane];
			value.damping = damping[lane];
			return value;
		}
	};


	// What each joint applied this step, summed over the substeps.
	template <int W>
	struct JointReactionLanes
	{
		Vector3Lanes<W> linear;
		Vector3Lanes<W> angular;

		void Clear(const int lane)
		{
			linear.Set(lane, Math::Vector3::Zero());
			angular.Set(lane, Math::Vector3::Zero());
		}

		void Add(const int lane, const Math::Vector3& linearImpulse, const Math::Vector3& angularImpulse)
		{
			linear.Set(lane, linear.Get(lane) + linearImpulse);
			angular.Set(lane, angular.Get(lane) + angularImpulse);
		}

		void Copy(const int lane, const JointReactionLanes& from, const int fromLane)
		{
			linear.Set(lane, from.linear.Get(fromLane));
			angular.Set(lane, from.angular.Get(fromLane));
		}
	};
}