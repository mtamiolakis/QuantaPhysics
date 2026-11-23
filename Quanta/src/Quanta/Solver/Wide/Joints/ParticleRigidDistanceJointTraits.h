#pragma once

#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Solver/Wide/JointBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// The distance joint between a softbody particle and a rigidbody or the world: stored wide, solved one lane at a time.
	// TODO: Solve it wide if we detect spikes in the profiler.
	template <>
	struct SolverConstraintTraits<DistanceJoint_ParticleRigid>
	{
		using Source = DistanceJoint_ParticleRigid;

		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = true;
		static constexpr uint32_t kWorkPerConstraint = 2;   // Relative solve cost, for splitting a colour across workers

		template <int W>
		using Bundle = JointBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			int32_t softbody[W];
			int32_t particle[W];
			int32_t body[W];
			Vector3Lanes<W> localAnchor;
			float minDistance[W];
			float maxDistance[W];
			float compliance[W];
			float damping[W];
			float breakForce[W];
			float breakTorque[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const DistanceJoint_ParticleRigid& joint)
		{
			data.softbody[lane] = (int)joint.softbody;
			data.particle[lane] = joint.particle;
			data.body[lane] = (int)joint.body;
			data.localAnchor.Set(lane, joint.localAnchor);
			data.minDistance[lane] = joint.settings.minDistance;
			data.maxDistance[lane] = joint.settings.maxDistance;
			data.compliance[lane] = joint.settings.compliance;
			data.damping[lane] = joint.settings.damping;
			data.breakForce[lane] = joint.breakLimits.force;
			data.breakTorque[lane] = joint.breakLimits.torque;
		}

		template <int W>
		static DistanceJoint_ParticleRigid Get(const Data<W>& data, const int lane)
		{
			DistanceJoint_ParticleRigid joint;
			joint.softbody = SoftbodyHandle(data.softbody[lane]);
			joint.particle = data.particle[lane];
			joint.body = RigidbodyHandle(data.body[lane]);
			joint.localAnchor = data.localAnchor.Get(lane);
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
				const DistanceJoint_ParticleRigid joint = Get(bundle.data, lane);
				Particle& particle = context.Body(joint.softbody).particles[joint.particle];

				ConstraintSolvers::JointReaction reaction;
				ConstraintSolvers::SolveJointPosition(joint, particle, context.StateInAnySet(joint.body), context.invHSqr, &reaction);
				bundle.reactions.Add(lane, reaction.linear, reaction.angular);
			}
		}

		template <typename F>
		static void SolveVelocity(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			for (int lane = 0; lane < bundle.count; lane++)
			{
				const DistanceJoint_ParticleRigid joint = Get(bundle.data, lane);
				Softbody& body = context.Body(joint.softbody);
				ConstraintSolvers::SolveJointVelocity(joint, body.particles[joint.particle], body.vel[joint.particle], context.VelocityInAnySet(joint.body), context.h);
			}
		}
	};
}
