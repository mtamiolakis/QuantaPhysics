#pragma once

#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Solver/Wide/JointBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// The slider joint: stored wide, solved one lane at a time.
	template <>
	struct SolverConstraintTraits<SliderJoint>
	{
		using Source = SliderJoint;

		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = true;
		static constexpr uint32_t kWorkPerConstraint = 8;   // Relative solve cost, for splitting a colour across workers

		template <int W>
		using Bundle = JointBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			int32_t bodyA[W];
			int32_t bodyB[W];
			PoseLanes<W> localAnchorA;
			PoseLanes<W> localAnchorB;
			float compliance[W];
			float linearDamping[W];
			float angularDamping[W];
			JointLimitLanes<W> minLimit;
			JointLimitLanes<W> maxLimit;
			JointMotorLanes<W> motor;
			float breakForce[W];
			float breakTorque[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const SliderJoint& joint)
		{
			data.bodyA[lane] = (int)joint.bodyA;
			data.bodyB[lane] = (int)joint.bodyB;
			data.localAnchorA.Set(lane, joint.localAnchorA);
			data.localAnchorB.Set(lane, joint.localAnchorB);
			data.compliance[lane] = joint.compliance;
			data.linearDamping[lane] = joint.linearDamping;
			data.angularDamping[lane] = joint.angularDamping;
			data.minLimit.Set(lane, joint.minLimit);
			data.maxLimit.Set(lane, joint.maxLimit);
			data.motor.Set(lane, joint.motor);
			data.breakForce[lane] = joint.breakLimits.force;
			data.breakTorque[lane] = joint.breakLimits.torque;
		}

		template <int W>
		static SliderJoint Get(const Data<W>& data, const int lane)
		{
			SliderJoint joint;
			joint.bodyA = RigidbodyHandle(data.bodyA[lane]);
			joint.bodyB = RigidbodyHandle(data.bodyB[lane]);
			joint.localAnchorA = data.localAnchorA.Get(lane);
			joint.localAnchorB = data.localAnchorB.Get(lane);
			joint.compliance = data.compliance[lane];
			joint.linearDamping = data.linearDamping[lane];
			joint.angularDamping = data.angularDamping[lane];
			joint.minLimit = data.minLimit.Get(lane);
			joint.maxLimit = data.maxLimit.Get(lane);
			joint.motor = data.motor.Get(lane);
			joint.breakLimits = { data.breakForce[lane], data.breakTorque[lane] };
			return joint;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			Set(data, lane, Get(from, fromLane));
		}

		static bool Enabled(const PhysicsWorldOptions&) { return true; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			for (int lane = 0; lane < bundle.count; lane++)
			{
				const SliderJoint joint = Get(bundle.data, lane);

				ConstraintSolvers::JointReaction reaction;
				ConstraintSolvers::SolveJointPosition(joint, context.State(joint.bodyA), context.State(joint.bodyB), context.invHSqr, &reaction);
				bundle.reactions.Add(lane, reaction.linear, reaction.angular);
			}
		}

		template <typename F>
		static void SolveVelocity(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			for (int lane = 0; lane < bundle.count; lane++)
			{
				const SliderJoint joint = Get(bundle.data, lane);
				ConstraintSolvers::SolveJointVelocity(joint, context.Velocity(joint.bodyA), context.Velocity(joint.bodyB), context.h);
			}
		}
	};
}