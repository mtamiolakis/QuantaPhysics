#pragma once

#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Solver/Wide/JointBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

namespace Quanta
{
	// The distance joint between two softbody particles (of the same body or of two): stored wide, solved one lane at a time.
	// TODO: Solve it wide if we detect spikes in the profiler.
	template <>
	struct SolverConstraintTraits<DistanceJoint_ParticleParticle>
	{
		using Source = DistanceJoint_ParticleParticle;

		static constexpr bool kSolvesVelocity = true;
		static constexpr bool kHasReaction = true;
		static constexpr uint32_t kWorkPerConstraint = 2;   // Relative solve cost, for splitting a colour across workers

		template <int W>
		using Bundle = JointBundle<SolverConstraintTraits, W>;

		template <int W>
		struct Data
		{
			int32_t softbodyA[W];
			int32_t particleA[W];
			int32_t softbodyB[W];
			int32_t particleB[W];
			float minDistance[W];
			float maxDistance[W];
			float compliance[W];
			float damping[W];
			float breakForce[W];
			float breakTorque[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const DistanceJoint_ParticleParticle& joint)
		{
			data.softbodyA[lane] = (int)joint.softbodyA;
			data.particleA[lane] = joint.particleA;
			data.softbodyB[lane] = (int)joint.softbodyB;
			data.particleB[lane] = joint.particleB;
			data.minDistance[lane] = joint.settings.minDistance;
			data.maxDistance[lane] = joint.settings.maxDistance;
			data.compliance[lane] = joint.settings.compliance;
			data.damping[lane] = joint.settings.damping;
			data.breakForce[lane] = joint.breakLimits.force;
			data.breakTorque[lane] = joint.breakLimits.torque;
		}

		template <int W>
		static DistanceJoint_ParticleParticle Get(const Data<W>& data, const int lane)
		{
			DistanceJoint_ParticleParticle joint;
			joint.softbodyA = SoftbodyHandle(data.softbodyA[lane]);
			joint.particleA = data.particleA[lane];
			joint.softbodyB = SoftbodyHandle(data.softbodyB[lane]);
			joint.particleB = data.particleB[lane];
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
				const DistanceJoint_ParticleParticle joint = Get(bundle.data, lane);
				Particle& a = context.Body(joint.softbodyA).particles[joint.particleA];
				Particle& b = context.Body(joint.softbodyB).particles[joint.particleB];

				ConstraintSolvers::JointReaction reaction;
				ConstraintSolvers::SolveJointPosition(joint, a, b, context.invHSqr, &reaction);
				bundle.reactions.Add(lane, reaction.linear, reaction.angular);
			}
		}

		template <typename F>
		static void SolveVelocity(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			for (int lane = 0; lane < bundle.count; lane++)
			{
				const DistanceJoint_ParticleParticle joint = Get(bundle.data, lane);
				Softbody& bodyA = context.Body(joint.softbodyA);
				Softbody& bodyB = context.Body(joint.softbodyB);
				ConstraintSolvers::SolveJointVelocity(joint, bodyA.particles[joint.particleA], bodyA.vel[joint.particleA],
					bodyB.particles[joint.particleB], bodyB.vel[joint.particleB], context.h);
			}
		}
	};
}
