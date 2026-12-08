#include "qtpch.h"
#include "XPBDSolver.h"

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>

#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Joints/JointSet.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>

#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Solver/JointSolvers.h>
#include <Quanta/Math/Math.h>

#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

#include <Quanta/Platform.h>

#include <Quanta/Solver/Wide/SolverConstraintGraph.h>

namespace Quanta
{
	namespace
	{
		constexpr int kMaxColourWorkers = 64;
		constexpr uint32_t kMinBlockItems = 16;

		// A counter every worker hits, on its own cache line.
		struct alignas(64) SyncCounter
		{
			std::atomic<uint32_t> value{ 0 };
		};

		struct ColourStage
		{
			int colour = 0;            // Passed back to solve()
			uint32_t itemCount = 0;
			uint32_t blockSize = 0;
			uint32_t blockCount = 0;
			uint32_t minBlock = kMinBlockItems;
		};

		template <int MaxStages, typename Serial, typename SolveRange>
		struct StageRun
		{
			Serial* serial = nullptr;
			SolveRange* solve = nullptr;
			int stageCount = 0;
			ColourStage stages[MaxStages];
			SyncCounter claimed[MaxStages];
			SyncCounter finished[MaxStages];
			alignas(64) std::atomic<bool> serialClaimed{ false };
			alignas(64) std::atomic<bool> serialDone{ false };

			// The first job to start runs the serial work, so a job system that runs jobs inline still makes progress.
			// Then every job walks the stages in order: claims blocks of a stage until none are left, then waits until all are done.
			static void Work(void* context)
			{
				StageRun& run = *static_cast<StageRun*>(context);

				if (!run.serialClaimed.exchange(true, std::memory_order_acq_rel))
				{
					(*run.serial)();
					run.serialDone.store(true, std::memory_order_release);
				}
				else
				{
					while (!run.serialDone.load(std::memory_order_acquire))
						QT_CPU_PAUSE();
				}

				for (int s = 0; s < run.stageCount; s++)
				{
					const ColourStage& stage = run.stages[s];

					for (;;)
					{
						const uint32_t block = run.claimed[s].value.fetch_add(1, std::memory_order_relaxed);
						if (block >= stage.blockCount)
							break;

						const uint32_t start = block * stage.blockSize;
						(*run.solve)(stage.colour, start, std::min(start + stage.blockSize, stage.itemCount));

						// Release: the next stage reads what this block moved.
						run.finished[s].value.fetch_add(1, std::memory_order_release);
					}

					while (run.finished[s].value.load(std::memory_order_acquire) < stage.blockCount)
						QT_CPU_PAUSE();
				}
			}
		};

		// Runs the stages in order on up to 'workerCount' threads, the caller included. serial() runs first, on one of them.
		// solve(colour, start, end) solves the items [start, end) of the stage with that colour.
		template <int MaxStages, typename Serial, typename SolveRange>
		void RunStages(Collections::ThreadPool& pool, const ColourStage* stages, const int stageCount, const int workerCount, Serial&& serial, SolveRange&& solve)
		{
			using Run = StageRun<MaxStages, std::remove_reference_t<Serial>, std::remove_reference_t<SolveRange>>;

			QT_ASSERT(stageCount <= MaxStages, "More solver stages than the run can hold");

			if (workerCount <= 1)
			{
				serial();
				for (int s = 0; s < stageCount; s++)
					solve(stages[s].colour, 0u, stages[s].itemCount);
				return;
			}

			Run run;
			run.serial = &serial;
			run.solve = &solve;

			// About kBlocksPerWorker blocks per worker per stage, so a fast worker can take over a slow one's share.
			const uint32_t targetBlocks = (uint32_t)(Utilities::kBlocksPerWorker * workerCount);
			for (int s = 0; s < stageCount; s++)
			{
				ColourStage stage = stages[s];
				stage.blockSize = std::max(stage.minBlock, (stage.itemCount + targetBlocks - 1) / targetBlocks);
				stage.blockCount = (stage.itemCount + stage.blockSize - 1) / stage.blockSize;
				run.stages[run.stageCount++] = stage;
			}

			// Join runs the caller's share.
			pool.Launch([](void* context, int) { Run::Work(context); }, &run, workerCount);
			pool.Join();
		}

		// Runs a pass over the bundles of the solver graph: the serial bucket first, then the colours in order.
		// bundleCount(colour) is the colour's bundles, workCount(colour) their relative cost, solve(colour, start, end) solves the bundles [start, end).
		// Colours with less work than minStageWork run right after the serial bucket on one thread: syncing the workers would cost more than they save.
		template <typename BundleCount, typename WorkCount, typename SolveRange>
		void SolveGraphColours(Collections::ThreadPool& pool, const uint32_t minWorkPerWorker, const uint32_t minWorkPerBlock, BundleCount&& bundleCount, WorkCount&& workCount, SolveRange&& solve, const uint32_t minStageWork = 0)
		{
			ColourStage stages[SolverColours::kCount];
			int stageCount = 0;
			uint32_t largestWork = 0;

			uint32_t smallColours[SolverColours::kCount];
			uint32_t smallBundles[SolverColours::kCount];
			int smallCount = 0;

			for (uint32_t colour = 0; colour < SolverColours::kCount; colour++)
			{
				const uint32_t bundles = bundleCount(colour);
				if (bundles == 0)
					continue;

				const uint32_t work = workCount(colour);
				if (work < minStageWork)
				{
					smallColours[smallCount] = colour;
					smallBundles[smallCount++] = bundles;
					continue;
				}

				const uint32_t minBundlesPerBlock = std::max(1u, (uint32_t)((uint64_t)minWorkPerBlock * bundles / work));

				stages[stageCount++] = { (int)colour, bundles, 0, 0, minBundlesPerBlock };
				largestWork = std::max(largestWork, work);
			}

			const uint32_t serialBundles = bundleCount(SolverColours::kSerial);

			const int maxWorkers = std::min(pool.GetWorkerCount(), kMaxColourWorkers);
			const int workerCount = std::clamp((int)(largestWork / minWorkPerWorker), 1, maxWorkers);

			RunStages<SolverColours::kCount>(pool, stages, stageCount, workerCount,
				[&]
				{
					if (serialBundles > 0)
						solve((int)SolverColours::kSerial, 0u, serialBundles);

					for (int i = 0; i < smallCount; i++)
						solve((int)smallColours[i], 0u, smallBundles[i]);
				}, solve);
		}

		// The body if corrections can move it. An invalid handle for the world or a kinematic body.
		RigidbodyHandle MovingBody(const RigidbodyCollection& rigidbodies, const RigidbodyHandle body)
		{
			if (!body.IsValid())
				return RigidbodyHandle();

			const RigidbodyMemoryLocation& location = rigidbodies.handleToMemoryLocation[body];
			return rigidbodies.bodySets[location.GetSetIndex()].currState[location.GetIndex()].invMass > 0.0f ? body : RigidbodyHandle();
		}

		template <typename T>
		SolverConstraintNodes NodesOf(const RigidbodyCollection& rigidbodies, const T& joint)
		{
			SolverConstraintNodes nodes;
			nodes.rigidA = MovingBody(rigidbodies, joint.bodyA);
			nodes.rigidB = MovingBody(rigidbodies, joint.bodyB);
			return nodes;
		}

		SolverConstraintNodes NodesOf(const RigidbodyCollection& rigidbodies, const DistanceJoint_ParticleRigid& joint)
		{
			SolverConstraintNodes nodes;
			nodes.rigidB = MovingBody(rigidbodies, joint.body);
			nodes.softA = joint.softbody;
			nodes.particleA = joint.particle;
			return nodes;
		}

		SolverConstraintNodes NodesOf(const RigidbodyCollection&, const DistanceJoint_ParticleParticle& joint)
		{
			SolverConstraintNodes nodes;
			nodes.softA = joint.softbodyA;
			nodes.particleA = joint.particleA;
			nodes.softB = joint.softbodyB;
			nodes.particleB = joint.particleB;
			return nodes;
		}

		// The state a contact lane solves: the dummy body for a static side and for a body outside the active set.
		RigidbodyState* ContactBody(RigidbodyCollection& rigidbodies, const OwnerHandle owner)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return DummyRigidbody();

			const RigidbodyMemoryLocation& location = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			return location.GetSetIndex() == 0 ? &rigidbodies.GetActiveSet().currState[location.GetIndex()] : DummyRigidbody();
		}

		// Calls f(joint) with the joint as its own type.
		template <typename F>
		void VisitJoint(JointCollection& joints, const JointHandle handle, F&& f)
		{
			switch (joints.handleToMemoryLocation[handle].GetJointType())
			{
			case (int)JointType::DistanceRigidRigid:       f(joints.GetInternalJoint<DistanceJoint_RigidRigid>(handle)); break;
			case (int)JointType::DistanceParticleRigid:    f(joints.GetInternalJoint<DistanceJoint_ParticleRigid>(handle)); break;
			case (int)JointType::DistanceParticleParticle: f(joints.GetInternalJoint<DistanceJoint_ParticleParticle>(handle)); break;
			case (int)JointType::FixedJoint:               f(joints.GetInternalJoint<FixedJoint>(handle)); break;
			case (int)JointType::BallJoint:                f(joints.GetInternalJoint<BallJoint>(handle)); break;
			case (int)JointType::HingeJoint:               f(joints.GetInternalJoint<HingeJoint>(handle)); break;
			case (int)JointType::SliderJoint:              f(joints.GetInternalJoint<SliderJoint>(handle)); break;
			default: break;
			}
		}
	}

	XPBDSolver::XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, ContactConstraintCollection& contactConstraints)
		: softbodyCollection(softbodies), rigidbodyCollection(rigidbodies), contactConstraintCollection(contactConstraints), jointCollection(joints),
		solverConstraints(std::make_unique<SolverConstraintGraph>())
	{}

	XPBDSolver::~XPBDSolver() = default;

	// ---- Constraint graph hooks ----

	void XPBDSolver::AddSoftbodyConstraints(const SoftbodyHandle handle)
	{
		solverConstraints->AddSoftbody(handle, softbodyCollection.GetInternalSoftbody(handle));
	}

	void XPBDSolver::RemoveSoftbodyConstraints(const SoftbodyHandle handle)
	{
		solverConstraints->RemoveSoftbody(handle);
	}

	void XPBDSolver::UpdateDistanceConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateDistanceConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::UpdateTetrahedronVolumeConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateTetrahedronVolumeConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::UpdateSoftbodyConstraints(const SoftbodyHandle handle)
	{
		solverConstraints->UpdateSoftbodyConstraints(handle, softbodyCollection.GetInternalSoftbody(handle));
	}

	void XPBDSolver::UpdateDihedralBendConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateDihedralBendConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::UpdateSegmentBendConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateSegmentBendConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::UpdateTetrahedronElasticityConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateTetrahedronElasticityConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::AddJointConstraint(const JointHandle handle)
	{
		if (jointCollection.handleToMemoryLocation[handle].GetSetIndex() != 0)
			return;

		VisitJoint(jointCollection, handle, [&](const auto& joint)
			{
				solverConstraints->AddJoint(handle, joint, NodesOf(rigidbodyCollection, joint));
			});
	}

	void XPBDSolver::RemoveJointConstraint(const JointHandle handle)
	{
		VisitJoint(jointCollection, handle, [&](const auto& joint)
			{
				using T = std::remove_cv_t<std::remove_reference_t<decltype(joint)>>;
				solverConstraints->RemoveJoint<T>(handle);
			});
	}

	void XPBDSolver::UpdateJointConstraint(const JointHandle handle)
	{
		if (jointCollection.handleToMemoryLocation[handle].GetSetIndex() != 0)
			return;

		VisitJoint(jointCollection, handle, [&](const auto& joint)
			{
				solverConstraints->UpdateJoint(handle, joint, NodesOf(rigidbodyCollection, joint));
			});
	}

	void XPBDSolver::ClearConstraints()
	{
		solverConstraints->Clear();
	}

	void XPBDSolver::ClearJointReactions(const int substeps, const float h)
	{
		reactionScale = 1.0f / (substeps * h * h); // Done here once to avoid per joint extra math
		solverConstraints->GetConstraints().ClearReactions();
	}

	void XPBDSolver::GetJointReaction(const JointHandle handle, Math::Vector3& outForce, Math::Vector3& outTorque) const
	{
		outForce = Math::Vector3::Zero();
		outTorque = Math::Vector3::Zero();

		VisitJoint(jointCollection, handle, [&](const auto& joint)
			{
				using T = std::remove_cv_t<std::remove_reference_t<decltype(joint)>>;

				if (solverConstraints->GetJointReaction<T>(handle, outForce, outTorque))
				{
					outForce = reactionScale * outForce;
					outTorque = reactionScale * outTorque;
				}
			});
	}

	void XPBDSolver::GenerateJointEvents()
	{
		solverConstraints->GetConstraints().ForEachBrokenJoint(1.0f / reactionScale, [&](const JointHandle handle) { jointCollection.AddBreakEvent(handle); });
	}

	// ---- Contact storage ----

	SolverConstraintNodes XPBDSolver::ContactNodes(const ContactOwners& owners) const
	{
		SolverConstraintNodes nodes;
		if (owners.a.GetOwnerType() == OwnerType::Rigidbody)
			nodes.rigidA = MovingBody(rigidbodyCollection, RigidbodyHandle(owners.a.GetOwnerHandle()));
		if (owners.b.GetOwnerType() == OwnerType::Rigidbody)
			nodes.rigidB = MovingBody(rigidbodyCollection, RigidbodyHandle(owners.b.GetOwnerHandle()));
		return nodes;
	}

	void XPBDSolver::AddContact(const ContactConstraintHandle handle, const RigidRigidContactConstraint& contact)
	{
		solverConstraints->AddContact(handle, contact, ContactNodes({ contact.ownerA, contact.ownerB }));
	}

	void XPBDSolver::AddContact(const ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact)
	{
		solverConstraints->AddContact(handle, contact, ContactNodes({ contact.ownerA, contact.ownerB }));
	}

	void XPBDSolver::RemoveContact(const ContactConstraintHandle handle)
	{
		solverConstraints->RemoveContact(handle);
	}

	void XPBDSolver::ReadContact(const ContactConstraintHandle handle, RigidRigidContactConstraint& outContact) const
	{
		outContact = solverConstraints->GetContact<RigidRigidContactConstraint>(handle);
	}

	void XPBDSolver::ReadContact(const ContactConstraintHandle handle, RigidRigidNonConvexContactConstraint& outContact) const
	{
		outContact = solverConstraints->GetContact<RigidRigidNonConvexContactConstraint>(handle);
	}

	bool XPBDSolver::TryUpdateContact(const ContactConstraintHandle handle, const RigidRigidContactConstraint& contact)
	{
		return solverConstraints->TryUpdateContact(handle, contact);
	}

	bool XPBDSolver::TryUpdateContact(const ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact)
	{
		return solverConstraints->TryUpdateContact(handle, contact);
	}

	void XPBDSolver::MoveContact(const ContactConstraintHandle handle, const RigidRigidContactConstraint& contact)
	{
		solverConstraints->MoveContact(handle, contact);
	}

	void XPBDSolver::MoveContact(const ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact)
	{
		solverConstraints->MoveContact(handle, contact);
	}

	bool XPBDSolver::WasContactSolved(const ContactConstraintHandle handle)
	{
		return solverConstraints->WasContactSolved(handle);
	}

	void XPBDSolver::PrepareContacts(Collections::ThreadPool& threadPool) 
	{
		SolverConstraintCollection& constraints = solverConstraints->GetConstraints();

		if (contactNodesDirty)
		{
			contactNodesDirty = false;

			const ContactConstraintSet& active = contactConstraintCollection.GetActiveSet();
			for (const ContactConstraintHandle handle : active.GetTypeSet<RigidRigidContactConstraint>().indexToHandle)
				solverConstraints->SetContactNodes(handle, ContactNodes(contactConstraintCollection.GetOwners(handle)));
			for (const ContactConstraintHandle handle : active.GetTypeSet<RigidRigidNonConvexContactConstraint>().indexToHandle)
				solverConstraints->SetContactNodes(handle, ContactNodes(contactConstraintCollection.GetOwners(handle)));
		}

		SolverColourStats stats;
		for (uint32_t colour = 0; colour <= SolverColours::kSerial; colour++)
		{
			const uint32_t bundles = constraints.ContactBundleCount(colour);
			if (bundles == 0)
				continue;

			size_t items = 0;
			constraints.ForEachContactBundle(colour, 0u, bundles, [&](const auto& bundle) { items += (size_t)bundle.count; });

			stats.items += items;
			if (colour == SolverColours::kSerial)
			{
				stats.serialItems = items;
			}
			else
			{
				stats.colours++;
				stats.largestColour = std::max(stats.largestColour, items);
			}

			Utilities::ParallelFor(threadPool, (int)bundles, 32, [&](int start, int end, int, int)
				{
					constraints.ForEachContactBundle(colour, (uint32_t)start, (uint32_t)end, [&](auto& bundle)
						{
							for (int lane = 0; lane < bundle.count; lane++)
							{
								bundle.bodiesA[lane] = ContactBody(rigidbodyCollection, bundle.ownersA[lane]);
								bundle.bodiesB[lane] = ContactBody(rigidbodyCollection, bundle.ownersB[lane]);
							}
						});
				});
		}

		colourStats = stats;
	}

	// Rigidbodies per block in the body passes: enough work per claim to cover the cost of claiming it.
	constexpr int kMinBodyBlock = 64;

	void XPBDSolver::Integrate(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool)
	{
		// Predict Softbodies.
		// Only non-sleeping bodies will move
		{
			SoftbodySet& active = softbodyCollection.GetActiveSet();
			Utilities::ParallelFor(threadPool, active.Size(), 1, [&](int start, int end, int, int)
				{
					for (int sbi = start; sbi < end; sbi++)
					{
						Predict(active.bodies[sbi], worldOptions, h);
					}
				});
		}

		{
			RigidbodySet& active = rigidbodyCollection.GetActiveSet();
			const float maxVelSqr = worldOptions.maxLinearVelocity * worldOptions.maxLinearVelocity;
			const float maxAngVelSqr = worldOptions.maxAngularVelocity * worldOptions.maxAngularVelocity;
			const float halfH = 0.5f * h;

			Utilities::ParallelFor(threadPool, active.Size(), kMinBodyBlock, [&](int start, int end, int, int)
				{
					for (int rbi = start; rbi < end; rbi++)
					{
						RigidbodyState& state = active.currState[rbi];
						RigidbodyVelocity& velocity = active.vel[rbi];

						// Kinematic bodies (infinite mass) just follow the velocity they were given.
						if (state.invMass != 0)
						{
							const RigidbodyForces& applied = active.forces[rbi];
							velocity.linearVel += h * (state.gravityScale * worldOptions.gravity + state.invMass * applied.force);

							// w += h * I^-1 * torque, with the inverse inertia diagonal in the mass frame. No torque for locked axis.
							const Math::Vector3 torque = applied.torque * ConstraintSolvers::FreeAngularAxes(state.motionLocks);
							const Math::Vector3 localTorque = state.rotation.Conjugate().Rotate(torque);
							velocity.angularVel += h * state.rotation.Rotate(localTorque * state.invInertia);

							// Apply velocity clamping
							const float velSqr = velocity.linearVel.LengthSqr();
							if (maxVelSqr < velSqr)
							{
								velocity.linearVel = worldOptions.maxLinearVelocity / sqrt(velSqr) * velocity.linearVel;
							}

							if (worldOptions.useGyroscopicTerm)
							{
								// Implicit gyroscopic term (Catto, GDC 2015): one Newton step on
								// I(w' - w) + h * w' x (I w') = 0, solved in the mass frame where I is diagonal.
								const Math::Vector3 w = state.rotation.Conjugate().Rotate(velocity.angularVel);
								const Math::Matrix3x3 I = Math::Matrix3x3::Diagonal(Math::Vector3(
									1.0f / state.invInertia.x, 1.0f / state.invInertia.y, 1.0f / state.invInertia.z));
								const Math::Vector3 Iw = I * w;

								const Math::Vector3 f = h * Math::Vector3::Cross(w, Iw);
								const Math::Matrix3x3 J = I + (Math::Matrix3x3::Skew(w) * I - Math::Matrix3x3::Skew(Iw)) * h;

								velocity.angularVel = state.rotation.Rotate(w - J.Inversed() * f);
							}

							// Apply velocity damping
							// exp(-c h), approximated by 1 / (1 + c h), which stays stable for any c and h.
							velocity.linearVel = (1.0f / (1.0f + h * state.linearDamping)) * velocity.linearVel;
							velocity.angularVel = (1.0f / (1.0f + h * state.angularDamping)) * velocity.angularVel;

							// Angular velocity clamping, after the gyroscopic term, which can only redistribute the spin.
							const float angVelSqr = velocity.angularVel.LengthSqr();
							if (maxAngVelSqr < angVelSqr)
							{
								velocity.angularVel = worldOptions.maxAngularVelocity / sqrt(angVelSqr) * velocity.angularVel;
							}

							// Zero speed for locked axis
							if (state.motionLocks != 0)
							{
								velocity.linearVel = velocity.linearVel * ConstraintSolvers::FreeLinearAxes(state.motionLocks);
								velocity.angularVel = velocity.angularVel * ConstraintSolvers::FreeAngularAxes(state.motionLocks);
							}
						}

						// Store current pose and velocity
						active.prevPose[rbi] = Math::Pose(state.position, state.rotation);
						active.prevVel[rbi] = velocity;

						// Integrate position
						state.position += h * velocity.linearVel;

						// Integrate rotation: q += h/2 * (angularVel, 0) * q
						const Math::Quaternion q = state.rotation;
						const Math::Quaternion dq = Math::Quaternion(velocity.angularVel.x, velocity.angularVel.y, velocity.angularVel.z, 0.0f) * q;

						state.rotation = Math::Quaternion(
							q.x + halfH * dq.x,
							q.y + halfH * dq.y,
							q.z + halfH * dq.z,
							q.w + halfH * dq.w).Normalized();
					}
				});
		}
	}

	void XPBDSolver::Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h)
	{
		float maxVelSqr = worldOptions.maxParticleVelocity * worldOptions.maxParticleVelocity;

		const Math::Vector3 bodyDeltaVelocity = h * (body.gravityScale * worldOptions.gravity + body.appliedAcceleration);
		const bool hasParticleForces = !body.particleForces.empty();

		for (int p = 0; p < body.particles.size(); p++)
		{
			// Store current position
			body.prevPos[p] = body.particles[p].pos;

			// Pinned particles are affected only by the velocity they have
			if (body.particles[p].invMass == 0)
			{
				body.particles[p].pos += h * body.vel[p];
				continue;
			}

			body.vel[p] += bodyDeltaVelocity;
			if (hasParticleForces)
				body.vel[p] += (h * body.particles[p].invMass) * body.particleForces[p];

			// Apply velocity clamping
			const float velSqr = body.vel[p].LengthSqr();
			if (maxVelSqr < velSqr)
			{
				body.vel[p] = worldOptions.maxParticleVelocity / sqrt(velSqr) * body.vel[p];
			}

			// Apply velocity damping
			// exp(-c h), approximated by 1 / (1 + c h), which stays stable for any c and h.
			body.vel[p] = (1.0f / (1.0f + h * body.particleDamping)) * body.vel[p];

			body.particles[p].pos += h * body.vel[p];
		}
	}

	// false: the old solve, one body per worker. For comparing performance.
	constexpr bool kUseWideSoftSolve = true;

	constexpr uint32_t kMinSoftConstraintsPerWorker = 256;   // In the largest colour
	constexpr uint32_t kMinSoftConstraintsPerBlock = 64;

	void XPBDSolver::SolveSoftbodyConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool)
	{
		SolverConstraintCollection& constraints = solverConstraints->GetConstraints();
		const SolverContext context{ 1.0f / (h * h), h, &rigidbodyCollection, &softbodyCollection };

		SolveGraphColours(threadPool, kMinSoftConstraintsPerWorker, kMinSoftConstraintsPerBlock,
			[&](const uint32_t colour) { return constraints.NonContactBundleCount(colour); },
			[&](const uint32_t colour) { return constraints.NonContactWorkCount(colour); },
			[&](const int colour, const uint32_t begin, const uint32_t end)
			{
				constraints.SolveRange<Simd::FloatW>((uint32_t)colour, begin, end, worldOptions, context);
			});
	}

	void XPBDSolver::SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, bool firstSubstep, Collections::ThreadPool& threadPool)
	{
		const float invHSqr = 1.0f / (h * h);

		// Set before the workers start, read-only while they solve.
		reversePoints = !reversePoints;

		// Rigid contacts, by colour.
		SolveContactPositions(h, firstSubstep, worldOptions.maxDepenetrationVelocity, threadPool);

		// TODO: Add softbodies to the graph
		SolveRigidParticleContacts(worldOptions, invHSqr);
		SolveRigidSegmentContacts(worldOptions, invHSqr);
		SolveRigidTriangleContacts(worldOptions, invHSqr);
		SolveParticleTriangleContacts(worldOptions, invHSqr);
		SolveParticleSegmentContacts(worldOptions, invHSqr);
		SolveParticleParticleContacts(worldOptions, invHSqr);
		SolveSegmentSegmentContacts(worldOptions, invHSqr);
	}

	XPBDSolver::RigidAccess XPBDSolver::GetRigid(RigidbodyHandle body)
	{
		if (!body.IsValid())
			return {};

		const RigidbodyMemoryLocation& memLoc = rigidbodyCollection.handleToMemoryLocation[body];
		RigidbodySet& set = rigidbodyCollection.bodySets[memLoc.GetSetIndex()];
		const uint32_t i = memLoc.GetIndex();

		return { &set.currState[i], &set.prevPose[i] };
	}

	XPBDSolver::RigidAccess XPBDSolver::GetRigid(OwnerHandle owner)
	{
		return owner.GetOwnerType() == OwnerType::Rigidbody ? GetRigid(RigidbodyHandle(owner.GetOwnerHandle())) : RigidAccess{};
	}

	void XPBDSolver::SolveRigidParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<RigidParticleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<RigidParticleContactConstraint>().constraints;

		for (RigidParticleContactConstraint& contact : contacts)
		{
			Softbody& body = softbodyCollection.GetInternalSoftbody(contact.softbody);
			Particle& particle = body.particles[contact.particle];

			// The rigid body, if the collider has one. A static collider's point is already in world space.
			const RigidAccess rigidAccess = GetRigid(contact.rigidOwner);
			RigidbodyState* rigid = rigidAccess.state;
			const Math::Pose* rigidPrev = rigidAccess.prevPose;

			// ---- Normal: push the particle out of the surface, by its radius ----
			const Vector3 onRigid = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const float depth = contact.particleRadius - Vector3::Dot(particle.pos - onRigid, contact.normal);

			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			if (rigid != nullptr)
			{
				// The body moves against the normal, the particle along it.
				const ConstraintSolvers::CorrectionArm arm = ConstraintSolvers::LinearArm(rigid, onRigid - rigid->position, contact.normal);
				contact.correctionLambda = ConstraintSolvers::CorrectAlong(*rigid, arm, particle, contact.normal, depth, 0.0f, invHSqr);
			}
			else
			{
				// Against a static collider only the particle moves.
				if (particle.invMass <= 0.0f)
					continue;

				particle.pos += depth * contact.normal;
				contact.correctionLambda = depth / particle.invMass;
			}
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: undo the slide since the start of the substep, clamped ----
			const Vector3 onRigidNow = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const Vector3 onRigidBefore = rigidPrev != nullptr ? rigidPrev->LocalToWorld(contact.localPointRigid) : contact.localPointRigid;

			const Vector3 slide = (particle.pos - body.prevPos[contact.particle]) - (onRigidNow - onRigidBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;

			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const ConstraintSolvers::CorrectionArm arm = ConstraintSolvers::LinearArm(rigid, rigid != nullptr ? onRigidNow - rigid->position : Vector3::Zero(), t);
			const float w = particle.invMass + arm.w;
			if (w < 1e-12f)
				continue;

			// Stick while undoing it all takes no more than staticFriction * the push; otherwise slide with kineticFriction * the push.
			const float lambdaTangent = slideLength / w;
			const float staticLimit = contact.material.staticFriction * contact.correctionLambda;
			const float kineticLimit = contact.material.kineticFriction * contact.correctionLambda;

			const float undo = lambdaTangent <= staticLimit ? slideLength : (kineticLimit / lambdaTangent) * slideLength;

			if (rigid != nullptr)
				// A negative error along t: the particle moves back against t, the body along it.
				ConstraintSolvers::CorrectAlong(*rigid, arm, particle, t, -undo, 0.0f, invHSqr);
			else
				particle.pos -= undo * t;
		}
	}

	void XPBDSolver::SolveRigidSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<RigidSegmentContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<RigidSegmentContactConstraint>().constraints;

		for (RigidSegmentContactConstraint& contact : contacts)
		{
			Softbody& body = softbodyCollection.GetInternalSoftbody(contact.softbody);

			// The rigid body, if the collider has one. A static collider's point is already in world space.
			const RigidAccess rigidAccess = GetRigid(contact.rigidOwner);
			RigidbodyState* rigid = rigidAccess.state;
			const Math::Pose* rigidPrev = rigidAccess.prevPose;

			Particle* p[2] = { &body.particles[contact.particles[0]], &body.particles[contact.particles[1]] };
			const float b[2] = { 1.0f - contact.t, contact.t };

			// How easily the point on the segment moves: each end by its weight squared.
			const float wSegment = b[0] * b[0] * p[0]->invMass + b[1] * b[1] * p[1]->invMass;

			// ---- Normal ----
			const Vector3 onSegment = b[0] * p[0]->pos + b[1] * p[1]->pos;
			const Vector3 onRigid = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;

			const float depth = contact.segmentRadius - Vector3::Dot(onSegment - onRigid, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const ConstraintSolvers::CorrectionArm arm = ConstraintSolvers::LinearArm(rigid, rigid != nullptr ? onRigid - rigid->position : Vector3::Zero(), contact.normal);
			const float w = wSegment + arm.w;
			if (w < 1e-12f)
				continue;

			const float lambda = depth / w;
			for (int k = 0; k < 2; k++)
				p[k]->pos += (lambda * b[k] * p[k]->invMass) * contact.normal;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyArm(*rigid, arm, contact.normal, -lambda);

			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the slide of the segment point against the rigid point, since the start of the substep ----
			const Vector3 segmentNow = b[0] * p[0]->pos + b[1] * p[1]->pos;
			const Vector3 segmentBefore = b[0] * body.prevPos[contact.particles[0]] + b[1] * body.prevPos[contact.particles[1]];
			const Vector3 rigidNow = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const Vector3 rigidBefore = rigidPrev != nullptr ? rigidPrev->LocalToWorld(contact.localPointRigid) : contact.localPointRigid;

			const Vector3 slide = (segmentNow - segmentBefore) - (rigidNow - rigidBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 tangent = tangentSlide / slideLength;
			const ConstraintSolvers::CorrectionArm armT = ConstraintSolvers::LinearArm(rigid, rigid != nullptr ? rigidNow - rigid->position : Vector3::Zero(), tangent);
			const float wT = wSegment + armT.w;
			if (wT < 1e-12f)
				continue;

			// Stick while undoing it all takes no more than staticFriction * the push. Otherwise slide with kineticFriction * the push.
			const float lambdaTangent = slideLength / wT;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			for (int k = 0; k < 2; k++)
				p[k]->pos -= (limit * b[k] * p[k]->invMass) * tangent;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyArm(*rigid, armT, tangent, limit);
		}
	}

	void XPBDSolver::SolveRigidTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<RigidTriangleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<RigidTriangleContactConstraint>().constraints;

		for (RigidTriangleContactConstraint& contact : contacts)
		{
			Softbody& body = softbodyCollection.GetInternalSoftbody(contact.softbody);

			// The rigid body, if the collider has one. A static collider's point is already in world space.
			const RigidAccess rigidAccess = GetRigid(contact.rigidOwner);
			RigidbodyState* rigid = rigidAccess.state;
			const Math::Pose* rigidPrev = rigidAccess.prevPose;

			Particle* p[3] = { &body.particles[contact.particles[0]], &body.particles[contact.particles[1]], &body.particles[contact.particles[2]] };
			const Vector3& b = contact.barycentric;

			// How easily the point on the triangle moves: each corner by its weight squared.
			const float wTriangle = b[0] * b[0] * p[0]->invMass + b[1] * b[1] * p[1]->invMass + b[2] * b[2] * p[2]->invMass;

			// ---- Normal ----
			const Vector3 onTriangle = b[0] * p[0]->pos + b[1] * p[1]->pos + b[2] * p[2]->pos;
			const Vector3 onRigid = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;

			const float depth = contact.triangleContactRadius - Vector3::Dot(onTriangle - onRigid, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const ConstraintSolvers::CorrectionArm arm = ConstraintSolvers::LinearArm(rigid, rigid != nullptr ? onRigid - rigid->position : Vector3::Zero(), contact.normal);
			const float w = wTriangle + arm.w;
			if (w < 1e-12f)
				continue;

			const float lambda = depth / w;
			for (int k = 0; k < 3; k++)
				p[k]->pos += (lambda * b[k] * p[k]->invMass) * contact.normal;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyArm(*rigid, arm, contact.normal, -lambda);

			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the slide of the triangle point against the rigid point, since the start of the substep ----
			const Vector3 triNow = b[0] * p[0]->pos + b[1] * p[1]->pos + b[2] * p[2]->pos;
			const Vector3 triBefore = b[0] * body.prevPos[contact.particles[0]] + b[1] * body.prevPos[contact.particles[1]] + b[2] * body.prevPos[contact.particles[2]];
			const Vector3 rigidNow = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const Vector3 rigidBefore = rigidPrev != nullptr ? rigidPrev->LocalToWorld(contact.localPointRigid) : contact.localPointRigid;

			const Vector3 slide = (triNow - triBefore) - (rigidNow - rigidBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const ConstraintSolvers::CorrectionArm armT = ConstraintSolvers::LinearArm(rigid, rigid != nullptr ? rigidNow - rigid->position : Vector3::Zero(), t);
			const float wT = wTriangle + armT.w;
			if (wT < 1e-12f)
				continue;

			// Stick while undoing it all takes no more than staticFriction * the push. Otherwise slide with kineticFriction * the push.
			const float lambdaTangent = slideLength / wT;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			for (int k = 0; k < 3; k++)
				p[k]->pos -= (limit * b[k] * p[k]->invMass) * t;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyArm(*rigid, armT, t, limit);
		}
	}

	void XPBDSolver::SolveParticleTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<ParticleTriangleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<ParticleTriangleContactConstraint>().constraints;

		for (ParticleTriangleContactConstraint& contact : contacts)
		{
			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& triangleBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			Particle& p = particleBody.particles[contact.particleA];
			Particle* c[3] = { &triangleBody.particles[contact.particlesB[0]], &triangleBody.particles[contact.particlesB[1]], &triangleBody.particles[contact.particlesB[2]] };
			const Vector3& b = contact.barycentricB;

			// ---- Normal ----
			const Vector3 onTriangle = b[0] * c[0]->pos + b[1] * c[1]->pos + b[2] * c[2]->pos;
			const float depth = contact.distance - Vector3::Dot(p.pos - onTriangle, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const float wTriangle = b[0] * b[0] * c[0]->invMass + b[1] * b[1] * c[1]->invMass + b[2] * b[2] * c[2]->invMass;
			const float w = p.invMass + wTriangle;
			if (w == 0.0f)
				continue;

			const float lambda = depth / w;
			p.pos += (lambda * p.invMass) * contact.normal;
			for (int k = 0; k < 3; k++)
				c[k]->pos -= (lambda * b[k] * c[k]->invMass) * contact.normal;

			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the particle's slide over the triangle point since the start of the substep ----
			const Vector3 triNow = b[0] * c[0]->pos + b[1] * c[1]->pos + b[2] * c[2]->pos;
			const Vector3 triBefore = b[0] * triangleBody.prevPos[contact.particlesB[0]] + b[1] * triangleBody.prevPos[contact.particlesB[1]] + b[2] * triangleBody.prevPos[contact.particlesB[2]];

			const Vector3 slide = (p.pos - particleBody.prevPos[contact.particleA]) - (triNow - triBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			p.pos -= (limit * p.invMass) * t;
			for (int k = 0; k < 3; k++)
				c[k]->pos += (limit * b[k] * c[k]->invMass) * t;
		}
	}

	void XPBDSolver::SolveParticleSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<ParticleSegmentContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<ParticleSegmentContactConstraint>().constraints;

		for (ParticleSegmentContactConstraint& contact : contacts)
		{
			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& segmentBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			Particle& p = particleBody.particles[contact.particleA];
			Particle* e[2] = { &segmentBody.particles[contact.particlesB[0]], &segmentBody.particles[contact.particlesB[1]] };
			const float b[2] = { 1.0f - contact.t, contact.t };

			// ---- Normal ----
			const Vector3 onSegment = b[0] * e[0]->pos + b[1] * e[1]->pos;
			const float depth = contact.distance - Vector3::Dot(p.pos - onSegment, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const float wSegment = b[0] * b[0] * e[0]->invMass + b[1] * b[1] * e[1]->invMass;
			const float w = p.invMass + wSegment;
			if (w < 1e-12f)
				continue;

			const float lambda = depth / w;
			p.pos += (lambda * p.invMass) * contact.normal;
			for (int k = 0; k < 2; k++)
				e[k]->pos -= (lambda * b[k] * e[k]->invMass) * contact.normal;

			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the particle's slide over the segment point since the start of the substep ----
			const Vector3 segmentNow = b[0] * e[0]->pos + b[1] * e[1]->pos;
			const Vector3 segmentBefore = b[0] * segmentBody.prevPos[contact.particlesB[0]] + b[1] * segmentBody.prevPos[contact.particlesB[1]];

			const Vector3 slide = (p.pos - particleBody.prevPos[contact.particleA]) - (segmentNow - segmentBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 tangent = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			p.pos -= (limit * p.invMass) * tangent;
			for (int k = 0; k < 2; k++)
				e[k]->pos += (limit * b[k] * e[k]->invMass) * tangent;
		}
	}

	void XPBDSolver::SolveParticleParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<ParticleParticleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<ParticleParticleContactConstraint>().constraints;

		for (ParticleParticleContactConstraint& contact : contacts)
		{
			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);
			Particle& a = bodyA.particles[contact.particleA];
			Particle& b = bodyB.particles[contact.particleB];

			// ---- Normal: push them apart along the line between them ----
			const Vector3 d = a.pos - b.pos;
			const float length = d.Length();
			if (length >= contact.distance || length < 1e-9f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const Vector3 n = d / length;                   // From B towards A
			contact.normal = n;
			const float w = a.invMass + b.invMass;
			if (w < 1e-12f)
				continue;

			const float lambda = (contact.distance - length) / w;
			a.pos += (lambda * a.invMass) * n;
			b.pos -= (lambda * b.invMass) * n;
			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the relative slide since the start of the substep, clamped ----
			const Vector3 slide = (a.pos - bodyA.prevPos[contact.particleA]) - (b.pos - bodyB.prevPos[contact.particleB]);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, n) * n;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			a.pos -= (limit * a.invMass) * t;
			b.pos += (limit * b.invMass) * t;
		}
	}

	void XPBDSolver::SolveSegmentSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<SegmentSegmentContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<SegmentSegmentContactConstraint>().constraints;

		for (SegmentSegmentContactConstraint& contact : contacts)
		{
			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			Particle* pA[2] = { &bodyA.particles[contact.particlesA[0]], &bodyA.particles[contact.particlesA[1]] };
			Particle* pB[2] = { &bodyB.particles[contact.particlesB[0]], &bodyB.particles[contact.particlesB[1]] };
			const float a[2] = { 1.0f - contact.s, contact.s };
			const float b[2] = { 1.0f - contact.t, contact.t };

			// ---- Normal ----
			const Vector3 onA = a[0] * pA[0]->pos + a[1] * pA[1]->pos;
			const Vector3 onB = b[0] * pB[0]->pos + b[1] * pB[1]->pos;
			const float depth = contact.distance - Vector3::Dot(onA - onB, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			// How easily each point moves: each end by its weight squared.
			const float w = a[0] * a[0] * pA[0]->invMass + a[1] * a[1] * pA[1]->invMass
				+ b[0] * b[0] * pB[0]->invMass + b[1] * b[1] * pB[1]->invMass;
			if (w < 1e-12f)
				continue;

			const float lambda = depth / w;
			for (int k = 0; k < 2; k++)
			{
				pA[k]->pos += (lambda * a[k] * pA[k]->invMass) * contact.normal;
				pB[k]->pos -= (lambda * b[k] * pB[k]->invMass) * contact.normal;
			}

			contact.correctionLambda = lambda;
			contact.totalCorrectionLambda += contact.correctionLambda;

			// ---- Friction: the relative slide of the two points since the start of the substep ----
			const Vector3 onANow = a[0] * pA[0]->pos + a[1] * pA[1]->pos;
			const Vector3 onBNow = b[0] * pB[0]->pos + b[1] * pB[1]->pos;
			const Vector3 onABefore = a[0] * bodyA.prevPos[contact.particlesA[0]] + a[1] * bodyA.prevPos[contact.particlesA[1]];
			const Vector3 onBBefore = b[0] * bodyB.prevPos[contact.particlesB[0]] + b[1] * bodyB.prevPos[contact.particlesB[1]];

			const Vector3 slide = (onANow - onABefore) - (onBNow - onBBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 tangent = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			for (int k = 0; k < 2; k++)
			{
				pA[k]->pos -= (limit * a[k] * pA[k]->invMass) * tangent;
				pB[k]->pos += (limit * b[k] * pB[k]->invMass) * tangent;
			}
		}
	}

	void XPBDSolver::UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool)
	{
		// Softbodies.
		{
			SoftbodySet& active = softbodyCollection.GetActiveSet();
			Utilities::ParallelFor(threadPool, active.Size(), 1, [&](int start, int end, int, int)
				{
					for (int sbi = start; sbi < end; sbi++)
					{
						UpdateVelocities(active.bodies[sbi], worldOptions, h);
					}
				});
		}

		// Rigidbodies.
		{
			RigidbodySet& active = rigidbodyCollection.GetActiveSet();
			const float invH = 1.0f / h;

			Utilities::ParallelFor(threadPool, active.Size(), kMinBodyBlock, [&](int start, int end, int, int)
				{
					for (int rbi = start; rbi < end; rbi++)
					{
						const RigidbodyState& state = active.currState[rbi];

						// Final rotation of this substep. Computed here once per body & used in the velocity pass for every contact and joint of this body.
						active.invInertiaWorld[rbi] = ConstraintSolvers::WorldInverseInertia(state);

						// Kinematic bodies keep the velocity they were given.
						if (state.invMass == 0)
							continue;

						const Math::Pose& prev = active.prevPose[rbi];
						RigidbodyVelocity& velocity = active.vel[rbi];

						// Linear velocity
						velocity.linearVel = invH * (state.position - prev.position);

						// Angular velocity
						const Math::Quaternion dq = state.rotation * prev.rotation.Conjugate();
						const float dw = std::abs(dq.w) < 1e-6f ? (dq.w < 0.0f ? -1e-6f : 1e-6f) : dq.w;   // a half turn in one substep: never in practice
						const float scale = 2.0f * invH / dw;
						velocity.angularVel = Math::Vector3(scale * dq.x, scale * dq.y, scale * dq.z);

						// Zero out locked axis
						if (state.motionLocks != 0)
						{
							velocity.linearVel = velocity.linearVel * ConstraintSolvers::FreeLinearAxes(state.motionLocks);
							velocity.angularVel = velocity.angularVel * ConstraintSolvers::FreeAngularAxes(state.motionLocks);
						}
					}
				});
		}
	}

	void XPBDSolver::UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h)
	{
		const float invH = 1.0f / h;
		const float damping = std::max(0.0f, 1.0f - body.particleDamping * h);
		const float scale = damping * invH;

		for (int p = 0; p < body.particles.size(); p++)
		{
			// Pinned particles continue with the same velocity they have
			if (body.particles[p].invMass == 0)
				continue;

			body.vel[p] = scale * (body.particles[p].pos - body.prevPos[p]);
		}
	}

	// --- Constraint Position Solve ---

	constexpr uint32_t kMinContactWorkPerWorker = 32;   // In the largest colour
	constexpr uint32_t kMinContactStageWork = 160;       // Smaller colours run on one thread
	constexpr uint32_t kMinContactWorkPerBlock = 32;

	void XPBDSolver::SolveContactPositions(float h, bool firstSubstep, float maxDepenetrationVelocity, Collections::ThreadPool& threadPool)
	{
		QT_PROFILE_SCOPE("Coloured Positions");

		SolverConstraintCollection& constraints = solverConstraints->GetConstraints();
		const SolverContext context{ 1.0f / (h * h), h, &rigidbodyCollection, &softbodyCollection, reversePoints, 0.0f, firstSubstep, maxDepenetrationVelocity * h };

		SolveGraphColours(threadPool, kMinContactWorkPerWorker, kMinContactWorkPerBlock,
			[&](const uint32_t colour) { return constraints.ContactBundleCount(colour); },
			[&](const uint32_t colour) { return constraints.ContactWorkCount(colour); },
			[&](const int colour, const uint32_t begin, const uint32_t end)
			{
				constraints.SolveContactRange<Simd::FloatW>((uint32_t)colour, begin, end, context);
			}, kMinContactStageWork);
	}

	// --- Constraint Velocity Solve ---

	constexpr uint32_t kMinVelocityWorkerItems = 128;   // Velocity items are cheap: barriers cost more than the work at low counts
	constexpr uint32_t kMinVelocityStageWork = 32;      // Smaller colours run on one thread

	// Solve all velocities
	void XPBDSolver::SolveVelocities(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool)
	{
		SolveGraphVelocities(h, threadPool);
		SolveContactVelocities(h, worldOptions.restitutionThreshold, threadPool);
		SolveSoftContactVelocities();
	}

	void XPBDSolver::SolveContactVelocities(float h, float restitutionThreshold, Collections::ThreadPool& threadPool)
	{
		QT_PROFILE_SCOPE("Coloured Velocities");

		SolverConstraintCollection& constraints = solverConstraints->GetConstraints();
		const SolverContext context{ 1.0f / (h * h), h, &rigidbodyCollection, &softbodyCollection, reversePoints, restitutionThreshold };

		SolveGraphColours(threadPool, kMinVelocityWorkerItems, kMinBlockItems,
			[&](const uint32_t colour) { return constraints.ContactBundleCount(colour); },
			[&](const uint32_t colour) { return constraints.ContactBundleCount(colour) * (uint32_t)Simd::kWidth; },
			[&](const int colour, const uint32_t begin, const uint32_t end)
			{
				constraints.SolveContactVelocityRange<Simd::FloatW>((uint32_t)colour, begin, end, context);
			}, kMinVelocityStageWork);
	}

	void XPBDSolver::SolveGraphVelocities(float h, Collections::ThreadPool& threadPool)
	{
		SolverConstraintCollection& constraints = solverConstraints->GetConstraints();
		const SolverContext context{ 1.0f / (h * h), h, &rigidbodyCollection, &softbodyCollection };

		SolveGraphColours(threadPool, kMinVelocityWorkerItems, kMinBlockItems,
			[&](const uint32_t colour) { return constraints.VelocityBundleCount(colour); },
			[&](const uint32_t colour) { return constraints.VelocityBundleCount(colour) * (uint32_t)Simd::kWidth; },
			[&](const int colour, const uint32_t begin, const uint32_t end)
			{
				constraints.SolveVelocityRange<Simd::FloatW>((uint32_t)colour, begin, end, context);
			});
	}

	void XPBDSolver::SolveSoftContactVelocities()
	{
		using Math::Vector3;

		ContactConstraintSet& activeContactConstraintSet = contactConstraintCollection.GetActiveSet();

		// Pushing a particle out of an overlap moves it 'depth' within one substep, which UpdateVelocities turns into a speed of depth / h:
		// at small h, a few millimetres become metres per second. Like the rigid contacts' velocity pass (here without restitution),
		// remove the normal velocity of every contact that was pushed apart this substep: the push fixes the overlap without launching anything.

		for (const ParticleTriangleContactConstraint& contact : activeContactConstraintSet.GetTypeSet<ParticleTriangleContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& triangleBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const Vector3& b = contact.barycentricB;
			const uint32_t* c = contact.particlesB;

			const float wP = particleBody.particles[contact.particleA].invMass;
			const float wC[3] = { triangleBody.particles[c[0]].invMass, triangleBody.particles[c[1]].invMass, triangleBody.particles[c[2]].invMass };
			const float w = wP + b[0] * b[0] * wC[0] + b[1] * b[1] * wC[1] + b[2] * b[2] * wC[2];
			if (w < 1e-12f)
				continue;

			const Vector3 vTriangle = b[0] * triangleBody.vel[c[0]] + b[1] * triangleBody.vel[c[1]] + b[2] * triangleBody.vel[c[2]];
			const float vn = Vector3::Dot(particleBody.vel[contact.particleA] - vTriangle, contact.normal);
			const float lambda = -vn / w;

			particleBody.vel[contact.particleA] += (lambda * wP) * contact.normal;
			for (int k = 0; k < 3; k++)
				triangleBody.vel[c[k]] -= (lambda * b[k] * wC[k]) * contact.normal;
		}

		for (const ParticleSegmentContactConstraint& contact : activeContactConstraintSet.GetTypeSet<ParticleSegmentContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& segmentBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const float b[2] = { 1.0f - contact.t, contact.t };
			const uint32_t* e = contact.particlesB;

			const float wP = particleBody.particles[contact.particleA].invMass;
			const float wE[2] = { segmentBody.particles[e[0]].invMass, segmentBody.particles[e[1]].invMass };
			const float w = wP + b[0] * b[0] * wE[0] + b[1] * b[1] * wE[1];
			if (w < 1e-12f)
				continue;

			const Vector3 vSegment = b[0] * segmentBody.vel[e[0]] + b[1] * segmentBody.vel[e[1]];
			const float vn = Vector3::Dot(particleBody.vel[contact.particleA] - vSegment, contact.normal);
			const float lambda = -vn / w;

			particleBody.vel[contact.particleA] += (lambda * wP) * contact.normal;
			for (int k = 0; k < 2; k++)
				segmentBody.vel[e[k]] -= (lambda * b[k] * wE[k]) * contact.normal;
		}

		for (const ParticleParticleContactConstraint& contact : activeContactConstraintSet.GetTypeSet<ParticleParticleContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const float wA = bodyA.particles[contact.particleA].invMass;
			const float wB = bodyB.particles[contact.particleB].invMass;
			const float w = wA + wB;
			if (w < 1e-12f)
				continue;

			// The direction the position pass pushed along.
			const Vector3& n = contact.normal;
			const float vn = Vector3::Dot(bodyA.vel[contact.particleA] - bodyB.vel[contact.particleB], n);
			const float lambda = -vn / w;

			bodyA.vel[contact.particleA] += (lambda * wA) * n;
			bodyB.vel[contact.particleB] -= (lambda * wB) * n;
		}
	
		for (const SegmentSegmentContactConstraint& contact : activeContactConstraintSet.GetTypeSet<SegmentSegmentContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const uint32_t* iA = contact.particlesA;
			const uint32_t* iB = contact.particlesB;
			const float a[2] = { 1.0f - contact.s, contact.s };
			const float b[2] = { 1.0f - contact.t, contact.t };
			const float wA[2] = { bodyA.particles[iA[0]].invMass, bodyA.particles[iA[1]].invMass };
			const float wB[2] = { bodyB.particles[iB[0]].invMass, bodyB.particles[iB[1]].invMass };

			const float w = a[0] * a[0] * wA[0] + a[1] * a[1] * wA[1] + b[0] * b[0] * wB[0] + b[1] * b[1] * wB[1];
			if (w < 1e-12f)
				continue;

			const Vector3 vA = a[0] * bodyA.vel[iA[0]] + a[1] * bodyA.vel[iA[1]];
			const Vector3 vB = b[0] * bodyB.vel[iB[0]] + b[1] * bodyB.vel[iB[1]];
			const float lambda = -Vector3::Dot(vA - vB, contact.normal) / w;

			for (int k = 0; k < 2; k++)
			{
				bodyA.vel[iA[k]] += (lambda * a[k] * wA[k]) * contact.normal;
				bodyB.vel[iB[k]] -= (lambda * b[k] * wB[k]) * contact.normal;
			}
		}
	}
}
