#pragma once

#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Solver/Wide/JointBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// The distance joint between two rigidbodies, or a rigidbody and the world: stored wide, solved one lane at a time.
	// TODO: Solve it wide if we detect spikes in the profiler.
	template <>
	struct SolverConstraintTraits<DistanceJoint_RigidRigid>
	{
		using Source = DistanceJoint_RigidRigid;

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
			Vector3Lanes<W> localAnchorA;
			Vector3Lanes<W> localAnchorB;
			float minDistance[W];
			float maxDistance[W];
			float compliance[W];
			float damping[W];
			float breakForce[W];
			float breakTorque[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const DistanceJoint_RigidRigid& joint)
		{
			data.bodyA[lane] = (int)joint.bodyA;
			data.bodyB[lane] = (int)joint.bodyB;
			data.localAnchorA.Set(lane, joint.localAnchorA);
			data.localAnchorB.Set(lane, joint.localAnchorB);
			data.minDistance[lane] = joint.settings.minDistance;
			data.maxDistance[lane] = joint.settings.maxDistance;
			data.compliance[lane] = joint.settings.compliance;
			data.damping[lane] = joint.settings.damping;
			data.breakForce[lane] = joint.breakLimits.force;
			data.breakTorque[lane] = joint.breakLimits.torque;
		}

		template <int W>
		static DistanceJoint_RigidRigid Get(const Data<W>& data, const int lane)
		{
			DistanceJoint_RigidRigid joint;
			joint.bodyA = RigidbodyHandle(data.bodyA[lane]);
			joint.bodyB = RigidbodyHandle(data.bodyB[lane]);
			joint.localAnchorA = data.localAnchorA.Get(lane);
			joint.localAnchorB = data.localAnchorB.Get(lane);
			joint.settings = { data.minDistance[lane], data.maxDistance[lane], data.compliance[lane], data.damping[lane] };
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
				const DistanceJoint_RigidRigid joint = Get(bundle.data, lane);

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
				const DistanceJoint_RigidRigid joint = Get(bundle.data, lane);
				ConstraintSolvers::SolveJointVelocity(joint, context.Velocity(joint.bodyA), context.Velocity(joint.bodyB), context.h);
			}
		}
	};
}