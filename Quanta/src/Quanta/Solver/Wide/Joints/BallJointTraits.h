#pragma once

#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Solver/Wide/JointBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// The ball joint: stored wide, solved one lane at a time.
	template <>
	struct SolverConstraintTraits<BallJoint>
	{
		using Source = BallJoint;

		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = true;
		static constexpr uint32_t kWorkPerConstraint = 8;   // Relative solve cost, for splitting a color across workers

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
			int32_t swingShape[W];
			JointLimitLanes<W> swingYMin;
			JointLimitLanes<W> swingYMax;
			JointLimitLanes<W> swingZMin;
			JointLimitLanes<W> swingZMax;
			JointLimitLanes<W> twistMin;
			JointLimitLanes<W> twistMax;
			float damping[W];
			float freeDamping[W];
			float breakForce[W];
			float breakTorque[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const BallJoint& joint)
		{
			data.bodyA[lane] = (int)joint.bodyA;
			data.bodyB[lane] = (int)joint.bodyB;
			data.localAnchorA.Set(lane, joint.localAnchorA);
			data.localAnchorB.Set(lane, joint.localAnchorB);
			data.compliance[lane] = joint.compliance;
			data.swingShape[lane] = (int32_t)joint.swingShape;
			data.swingYMin.Set(lane, joint.swingYMin);
			data.swingYMax.Set(lane, joint.swingYMax);
			data.swingZMin.Set(lane, joint.swingZMin);
			data.swingZMax.Set(lane, joint.swingZMax);
			data.twistMin.Set(lane, joint.twistMin);
			data.twistMax.Set(lane, joint.twistMax);
			data.damping[lane] = joint.damping;
			data.freeDamping[lane] = joint.freeDamping;
			data.breakForce[lane] = joint.breakLimits.force;
			data.breakTorque[lane] = joint.breakLimits.torque;
		}

		template <int W>
		static BallJoint Get(const Data<W>& data, const int lane)
		{
			BallJoint joint;
			joint.bodyA = RigidbodyHandle(data.bodyA[lane]);
			joint.bodyB = RigidbodyHandle(data.bodyB[lane]);
			joint.localAnchorA = data.localAnchorA.Get(lane);
			joint.localAnchorB = data.localAnchorB.Get(lane);
			joint.compliance = data.compliance[lane];
			joint.swingShape = (BallJointDescription::SwingShape)data.swingShape[lane];
			joint.swingYMin = data.swingYMin.Get(lane);
			joint.swingYMax = data.swingYMax.Get(lane);
			joint.swingZMin = data.swingZMin.Get(lane);
			joint.swingZMax = data.swingZMax.Get(lane);
			joint.twistMin = data.twistMin.Get(lane);
			joint.twistMax = data.twistMax.Get(lane);
			joint.damping = data.damping[lane];
			joint.freeDamping = data.freeDamping[lane];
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
				const BallJoint joint = Get(bundle.data, lane);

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
				const BallJoint joint = Get(bundle.data, lane);
				ConstraintSolvers::SolveJointVelocity(joint, context.Velocity(joint.bodyA), context.Velocity(joint.bodyB), context.h);
			}
		}
	};
}