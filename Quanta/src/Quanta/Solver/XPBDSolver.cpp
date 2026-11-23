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

#include <Quanta/Solver/ConstraintGraph.h>

#include <Quanta/Platform.h>

#include <Quanta/Solver/Wide/SolverConstraintGraph.h>

namespace Quanta
{
	// How far a body turned since a contact was detected.
	static Math::Vector3 TurnSince(const RigidbodyState& body, const Math::Quaternion& atDetection)
	{
		const Math::Quaternion dq = body.rotation * atDetection.Conjugate();
		const float scale = dq.w >= 0.0f ? 2.0f : -2.0f;
		return Math::Vector3(scale * dq.x, scale * dq.y, scale * dq.z);
	}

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

		// solve(colour, start, end) solves the items [start, end) of a colour.
		template <typename SolveRange>
		void SolveColours(const ConstraintGraph& graph, Collections::ThreadPool& pool, const uint32_t minWorkerItems, SolveRange&& solve)
		{
			ColourStage stages[ConstraintGraph::kColourCount];
			int stageCount = 0;
			uint32_t largest = 0;

			for (int c = 0; c < ConstraintGraph::kColourCount; c++)
			{
				const uint32_t count = (uint32_t)graph.colours[c].Size();
				if (count == 0)
					continue;

				stages[stageCount++] = { c, count, 0, 0, kMinBlockItems };
				largest = std::max(largest, count);
			}

			const uint32_t serialCount = (uint32_t)graph.colours[ConstraintGraph::kSerial].Size();

			const int maxWorkers = std::min(pool.GetWorkerCount(), kMaxColourWorkers);
			const int workerCount = std::clamp((int)(largest / minWorkerItems), 1, maxWorkers);

			// The items that fit no colour first.
			RunStages<ConstraintGraph::kColourCount>(pool, stages, stageCount, workerCount,
				[&] { if (serialCount > 0) solve(ConstraintGraph::kSerial, 0u, serialCount); }, solve);
		}
	
		// Runs a pass over the bundles of the solver graph: the serial bucket first, then the colours in order.
		// bundleCount(colour) is the colour's bundles, workCount(colour) their relative cost, solve(colour, start, end) solves the bundles [start, end).
		template <typename BundleCount, typename WorkCount, typename SolveRange>
		void SolveGraphColours(Collections::ThreadPool& pool, const uint32_t minWorkPerWorker, const uint32_t minWorkPerBlock, BundleCount&& bundleCount, WorkCount&& workCount, SolveRange&& solve)
		{
			ColourStage stages[SolverColours::kCount];
			int stageCount = 0;
			uint32_t largestWork = 0;

			for (uint32_t colour = 0; colour < SolverColours::kCount; colour++)
			{
				const uint32_t bundles = bundleCount(colour);
				if (bundles == 0)
					continue;

				const uint32_t work = workCount(colour);
				const uint32_t minBundlesPerBlock = std::max(1u, (uint32_t)((uint64_t)minWorkPerBlock * bundles / work));

				stages[stageCount++] = { (int)colour, bundles, 0, 0, minBundlesPerBlock };
				largestWork = std::max(largestWork, work);
			}

			const uint32_t serialBundles = bundleCount(SolverColours::kSerial);

			const int maxWorkers = std::min(pool.GetWorkerCount(), kMaxColourWorkers);
			const int workerCount = std::clamp((int)(largestWork / minWorkPerWorker), 1, maxWorkers);

			RunStages<SolverColours::kCount>(pool, stages, stageCount, workerCount,
				[&] { if (serialBundles > 0) solve((int)SolverColours::kSerial, 0u, serialBundles); }, solve);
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
		SolverJointNodes NodesOf(const RigidbodyCollection& rigidbodies, const T& joint)
		{
			SolverJointNodes nodes;
			nodes.rigidA = MovingBody(rigidbodies, joint.bodyA);
			nodes.rigidB = MovingBody(rigidbodies, joint.bodyB);
			return nodes;
		}

		SolverJointNodes NodesOf(const RigidbodyCollection& rigidbodies, const DistanceJoint_ParticleRigid& joint)
		{
			SolverJointNodes nodes;
			nodes.rigidB = MovingBody(rigidbodies, joint.body);
			nodes.softA = joint.softbody;
			nodes.particleA = joint.particle;
			return nodes;
		}

		SolverJointNodes NodesOf(const RigidbodyCollection&, const DistanceJoint_ParticleParticle& joint)
		{
			SolverJointNodes nodes;
			nodes.softA = joint.softbodyA;
			nodes.particleA = joint.particleA;
			nodes.softB = joint.softbodyB;
			nodes.particleB = joint.particleB;
			return nodes;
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

	void XPBDSolver::UpdateVolumeConstraint(const SoftbodyHandle handle, const int constraintHandle)
	{
		solverConstraints->UpdateVolumeConstraint(handle, softbodyCollection.GetInternalSoftbody(handle), constraintHandle);
	}

	void XPBDSolver::UpdateSoftbodyConstraints(const SoftbodyHandle handle)
	{
		solverConstraints->UpdateSoftbodyConstraints(handle, softbodyCollection.GetInternalSoftbody(handle));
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

						// Gravity only acts on dynamic bodies.
						// Kinematic bodies (infinite mass) just follow the velocity they were given.
						if (state.invMass != 0)
						{
							velocity.linearVel += h * state.gravityScale * worldOptions.gravity;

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

		Math::Vector3 gravityForce = h * body.gravityScale * worldOptions.gravity;

		for (int p = 0; p < body.particles.size(); p++)
		{
			if (body.particles[p].invMass == 0)
				continue;

			body.vel[p] += gravityForce;

			// Apply velocity clamping
			const float velSqr = body.vel[p].LengthSqr();
			if (maxVelSqr < velSqr)
			{
				body.vel[p] = worldOptions.maxParticleVelocity / sqrt(velSqr) * body.vel[p];
			}

			// Apply velocity damping
			// exp(-c h), approximated by 1 / (1 + c h), which stays stable for any c and h.
			body.vel[p] = (1.0f / (1.0f + h * body.particleDamping)) * body.vel[p];

			// Store current position
			body.prevPos[p] = body.particles[p].pos;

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
			[&](const uint32_t colour) { return constraints.BundleCount(colour); },
			[&](const uint32_t colour) { return constraints.WorkCount(colour); },
			[&](const int colour, const uint32_t begin, const uint32_t end)
			{
				constraints.SolveRange<Simd::FloatW>((uint32_t)colour, begin, end, worldOptions, context);
			});
	}

	void XPBDSolver::SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, const ConstraintGraph& graph, Collections::ThreadPool& threadPool)
	{
		const float invHSqr = 1.0f / (h * h);

		// Set before the workers start, read-only while they solve.
		reversePoints = !reversePoints;

		// Rigid joints and rigid contacts, by colour.
		SolveColouredPositions(graph, threadPool, invHSqr);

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

		return { &set.currState[i], &set.vel[i], &set.prevVel[i], &set.prevPose[i], &set.invInertiaWorld[i] };
	}

	XPBDSolver::RigidAccess XPBDSolver::GetRigid(OwnerHandle owner)
	{
		return owner.GetOwnerType() == OwnerType::Rigidbody ? GetRigid(RigidbodyHandle(owner.GetOwnerHandle())) : RigidAccess{};
	}

	XPBDSolver::RigidAccess XPBDSolver::GetRigid(RigidbodySet& active, int32_t index)
	{
		if (index < 0)
			return {};

		return { &active.currState[index], &active.vel[index], &active.prevVel[index], &active.prevPose[index], &active.invInertiaWorld[index] };
	}

	ConstraintSolvers::VelocityBody XPBDSolver::RigidAccess::Velocity() const
	{
		return { state, vel, invInertiaWorld };
	}

	ConstraintSolvers::VelocityBody XPBDSolver::RigidAccess::PrevVelocity() const
	{
		return { state, prevVel, invInertiaWorld };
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

	// Patch friction (Per contact manifold, applied at the middle of the contact points).
	template<typename T>
	void XPBDSolver::ApplyStaticFriction(T& contact, RigidbodyState* bodyA, RigidbodyState* bodyB, const float invHSqr)
	{
		using Math::Vector3;

		// The anchors of the touching points now, and their centres.
		Vector3 anchorsA[4], anchorsB[4];
		Vector3 centreA = Vector3::Zero(), centreB = Vector3::Zero(), normal = Vector3::Zero();
		float lambdaSum = 0.0f;
		int count = 0;

		for (int i = 0; i < contact.pointCount; i++)
		{
			const RigidRigidContactPoint& point = contact.points[i];
			if (point.correctionLambda <= 0.0f)
				continue;

			anchorsA[i] = bodyA != nullptr ? ConstraintSolvers::LocalToWorldPoint(*bodyA, point.anchorA) : point.anchorA;
			anchorsB[i] = bodyB != nullptr ? ConstraintSolvers::LocalToWorldPoint(*bodyB, point.anchorB) : point.anchorB;
			centreA += anchorsA[i];
			centreB += anchorsB[i];
			normal += PointNormal(contact, i);
			lambdaSum += point.correctionLambda;
			count++;
		}

		if (count == 0)
			return;

		centreA = (1.0f / count) * centreA;
		centreB = (1.0f / count) * centreB;
		const Vector3 n = normal.Normalized();

		// Along the surface only: how far A slid over B since anchoring.
		const Vector3 gap = centreA - centreB;
		const Vector3 gapTangent = gap - Vector3::Dot(gap, n) * n;
		const float gapLength = gapTangent.Length();

		const float maxLambda = contact.material.staticFriction * lambdaSum;
		bool stuck = true;

		if (gapLength >= 1e-7f)
		{
			// The correction it takes to close the gap, compared to what the normal push allows.
			const Vector3 t = gapTangent / gapLength;
			const Vector3 rA = bodyA != nullptr ? centreA - bodyA->position : Vector3::Zero();
			const Vector3 rB = bodyB != nullptr ? centreB - bodyB->position : Vector3::Zero();
			const ConstraintSolvers::CorrectionArm armA = ConstraintSolvers::LinearArm(bodyA, rA, t);
			const ConstraintSolvers::CorrectionArm armB = ConstraintSolvers::LinearArm(bodyB, rB, t);

			const float w = armA.w + armB.w;
			if (w < 1e-12f)
				return;

			if (gapLength / w < maxLambda)
			{
				// Stick: pull the centres back together, with the arms already computed.
				ConstraintSolvers::CorrectAlong(bodyA, armA, bodyB, armB, t, gapLength, 0.0f, invHSqr);
			}
			else
			{
				// Slip: every touching point's B anchor moves under A's, so the next substep measures only its own slide.
				for (int i = 0; i < contact.pointCount; i++)
				{
					RigidRigidContactPoint& point = contact.points[i];
					if (point.correctionLambda <= 0.0f)
						continue;

					const Vector3 newB = anchorsB[i] + gapTangent;
					point.anchorB = bodyB != nullptr ? bodyB->rotation.Conjugate().Rotate(newB - bodyB->position) : newB;
				}

				stuck = false;
			}
		}

		// Twist: how far A's anchors turned about the normal around their centre, relative to B's.
		// Held up to the same budget, at the patch's radius.
		if (stuck && count > 1)
		{
			float cross = 0.0f, radiusSqr = 0.0f;
			for (int i = 0; i < contact.pointCount; i++)
			{
				if (contact.points[i].correctionLambda <= 0.0f)
					continue;

				const Vector3 dA = anchorsA[i] - centreA;
				const Vector3 dB = anchorsB[i] - centreB;
				cross += Vector3::Dot(n, Vector3::Cross(dB, dA));
				radiusSqr += dB.LengthSqr();
			}

			if (radiusSqr > 1e-9f)
			{
				const float angle = cross / radiusSqr;
				const float radius = std::sqrt(radiusSqr / count);
				ConstraintSolvers::ApplyAngularCorrection(bodyA, bodyB, angle * n, 0.0f, invHSqr, maxLambda * radius);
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
					}
				});
		}
	}

	void XPBDSolver::UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h)
	{
		const float invH = 1.0f / h;
		const float damping = std::max(0.0f, 1.0f - body.particleDamping * h);
		const float scale = damping * invH;

		float largestSqr = 0.0f;
		for (int p = 0; p < body.particles.size(); p++)
		{
			const Math::Vector3 v = scale * (body.particles[p].pos - body.prevPos[p]);
			body.vel[p] = v;

			largestSqr = std::max(largestSqr, v.LengthSqr());
		}

		//body.largestParticleVelocity = std::sqrt(largestSqr);
	}

	// --- Constraint Position Solve ---

	// Solving by color
	constexpr uint32_t kMinPositionWorkerItems = 32;    // Per worker, in the largest colour.
	void XPBDSolver::SolveColouredPositions(const ConstraintGraph& graph, Collections::ThreadPool& pool, float invHSqr)
	{
		QT_PROFILE_SCOPE("Coloured Positions");

		RigidbodySet& bodies = rigidbodyCollection.bodySets[0];
		ContactConstraintSet& contactSet = contactConstraintCollection.GetActiveSet();

		SolveColours(graph, pool, kMinPositionWorkerItems,[&](int colour, uint32_t start, uint32_t end)
			{
				graph.colours[colour].ForRange(start, end, [&](auto tag, const ConstraintGraph::Item* first, const ConstraintGraph::Item* last)
					{
						using T = typename decltype(tag)::Type;

						std::vector<T>& contacts = contactSet.GetTypeSet<T>().constraints;
						for (const ConstraintGraph::Item* item = first; item != last; item++)
							this->SolveContactPosition(contacts[item->index], GetRigid(bodies, item->bodyA), GetRigid(bodies, item->bodyB), invHSqr);
					});
			});
	}


	template<typename T>
	void XPBDSolver::SolveContactPosition(T& contact, const RigidAccess& a, const RigidAccess& b, float invHSqr)
	{
		using namespace Quanta::Math;

		// A static collider has no body: its points are already in world space.
		RigidbodyState* bodyA = a.state;  const Math::Pose* prevA = a.prevPose;
		RigidbodyState* bodyB = b.state;  const Math::Pose* prevB = b.prevPose;
		const Vector3 turnA = bodyA != nullptr ? TurnSince(*bodyA, contact.rotationA) : Vector3::Zero();
		const Vector3 turnB = bodyB != nullptr ? TurnSince(*bodyB, contact.rotationB) : Vector3::Zero();

		// Solve contacts, in alternating order: with one pass, the point solved last tilts the body its way.
		for (int k = 0; k < contact.pointCount; k++)
		{
			const int i = reversePoints ? contact.pointCount - 1 - k : k;
			RigidRigidContactPoint& point = contact.points[i];

			// The contact moves with the centers of mass, at the offsets it was detected at.
			const Vector3 pA = bodyA != nullptr ? bodyA->position + point.offsetA : point.offsetA;
			const Vector3 pB = bodyB != nullptr ? bodyB->position + point.offsetB : point.offsetB;

			// The depth also follows the turning, to first order.
			const Vector3 turnedA = pA + Vector3::Cross(turnA, point.offsetA);
			const Vector3 turnedB = pB + Vector3::Cross(turnB, point.offsetB);

			const Vector3 n = PointNormal(contact, i);

			// How far they overlap along the normal. A contact only pushes, never pulls.
			const float depth = Vector3::Dot(turnedA - turnedB, n);
			if (depth < 1e-6f)
			{
				point.correctionLambda = 0.0f;
				continue;
			}

			// A moves against the normal, B along it, split by their generalized inverse masses.
			// The offsets are from the centers of mass; a static side doesn't move, so its arm is zero.
			const Vector3 rA = bodyA != nullptr ? point.offsetA : Vector3::Zero();
			const Vector3 rB = bodyB != nullptr ? point.offsetB : Vector3::Zero();

			point.correctionLambda = ConstraintSolvers::CorrectAlong(
				bodyA, ConstraintSolvers::LinearArm(bodyA, rA, n),
				bodyB, ConstraintSolvers::LinearArm(bodyB, rB, n),
				n, depth, 0.0f, invHSqr);

			// Mark the contact as solved, if we applied correction
			if (point.correctionLambda > 0.0f)
				point.flags |= (uint8_t)RigidRigidContactPointFlags::Solved;
		}

		ApplyStaticFriction(contact, bodyA, bodyB, invHSqr);
	}

	// --- Constraint Velocity Solve ---

	constexpr uint32_t kMinVelocityWorkerItems = 128;   // Velocity items are cheap: barriers cost more than the work at low counts

	// Solve all velocities
	void XPBDSolver::SolveVelocities(const PhysicsWorldOptions& worldOptions, float h, const ConstraintGraph& graph, Collections::ThreadPool& threadPool)
	{
		// Below this approach speed a contact doesn't bounce: it's resting, and bouncing would make it jitter.
		const float restingSpeed = 2.0f * worldOptions.gravity.Length() * h;

		SolveGraphVelocities(h, threadPool);
		SolveColouredVelocities(graph, threadPool, h, restingSpeed);
		SolveSoftContactVelocities();
	}

	// Solving by color
	void XPBDSolver::SolveColouredVelocities(const ConstraintGraph& graph, Collections::ThreadPool& pool, float h, float restingSpeed)
	{
		QT_PROFILE_SCOPE("Coloured Velocities");

		RigidbodySet& bodies = rigidbodyCollection.bodySets[0];
		ContactConstraintSet& contactSet = contactConstraintCollection.GetActiveSet();
		const float invH = 1.0f / h;

		SolveColours(graph, pool, kMinVelocityWorkerItems, [&](int colour, uint32_t start, uint32_t end)
			{
				graph.colours[colour].ForRange(start, end, [&](auto tag, const ConstraintGraph::Item* first, const ConstraintGraph::Item* last)
					{
						using T = typename decltype(tag)::Type;

						std::vector<T>& contacts = contactSet.GetTypeSet<T>().constraints;
						for (const ConstraintGraph::Item* item = first; item != last; item++)
							this->SolveContactVelocity(contacts[item->index], GetRigid(bodies, item->bodyA), GetRigid(bodies, item->bodyB), invH, restingSpeed);
					});
			});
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


	template<typename T>
	void XPBDSolver::SolveContactVelocity(T& contact, const RigidAccess& a, const RigidAccess& b, float invH, float restingSpeed)
	{
		using Math::Vector3;
		using ConstraintSolvers::VelocityBody;

		// Contacts that didn't push this substep do nothing here: skip them before looking up the bodies.
		bool touched = false;
		for (int i = 0; i < contact.pointCount; i++)
			touched |= contact.points[i].correctionLambda > 0.0f;

		if (!touched)
			return;

		// The bodies (not bodies for a static collider).
		const VelocityBody va = a.Velocity(), prevA = a.PrevVelocity();
		const VelocityBody vb = b.Velocity(), prevB = b.PrevVelocity();
		const bool leverOnA = va.IsBody() && va.state->invMass > 0.0f;

		float totalLambda = 0.0f;   // Normal corrections of the touching points
		float leverSqr = 0.0f;      // Squared distance from the rolling body's center to the contact
		Vector3 rollingNormal = Vector3::Zero();

		for (int i = 0; i < contact.pointCount; i++)
		{
			const RigidRigidContactPoint& point = contact.points[i];

			// Only contacts that touched in this substep.
			if (point.correctionLambda <= 0.0f)
				continue;

			const Vector3& n = PointNormal(contact, i);

			// The offsets are from the centers of mass. A static side's offset is a world point and isn't needed.
			const Vector3 rA = va.IsBody() ? point.offsetA : Vector3::Zero();
			const Vector3 rB = vb.IsBody() ? point.offsetB : Vector3::Zero();

			totalLambda += point.correctionLambda;
			leverSqr = std::max(leverSqr, (leverOnA ? rA : rB).LengthSqr());
			rollingNormal += point.correctionLambda * n;

			// Relative velocity at the contact now, and the normal part the bodies arrived with. Positive: approaching.
			const Vector3 v = va.PointVelocity(rA) - vb.PointVelocity(rB);
			const float vnBefore = Vector3::Dot(prevA.PointVelocity(rA) - prevB.PointVelocity(rB), n);

			const float vn = Vector3::Dot(v, n);
			const Vector3 vt = v - vn * n;

			// Friction along the surface, up to what the normal push allows.
			const float slideSpeed = vt.Length();
			if (slideSpeed > 1e-6f)
			{
				const Vector3 t = vt / slideSpeed;
				const float wt = va.InverseMass(rA, t) + vb.InverseMass(rB, t);

				if (wt > 1e-12f)
				{
					const float frictionImpulse = std::min(contact.material.kineticFriction * point.correctionLambda * invH, slideSpeed / wt);
					ConstraintSolvers::ApplyVelocityImpulse(va, rA, vb, rB, -frictionImpulse * t);
				}
			}

			// Along the normal: cancel the approach, plus restitution. The change is along n, so it uses n's inverse mass.
			const float e = vnBefore <= restingSpeed ? 0.0f : contact.material.restitution;
			const float dvn = -vn + std::min(-e * vnBefore, 0.0f);
			if (std::abs(dvn) < 1e-9f)
				continue;

			const float wn = va.InverseMass(rA, n) + vb.InverseMass(rB, n);
			if (wn < 1e-12f)
				continue;

			ConstraintSolvers::ApplyVelocityImpulse(va, rA, vb, rB, (dvn / wn) * n);
		}

		// Rolling resistance: slow the relative rolling, up to what the surfaces allow.
		if (totalLambda > 0.0f && contact.material.rollingResistance > 0.0f)
		{
			// Rolling only: spin around the normal is left alone.
			const Vector3 wRel = va.AngularVelocity() - vb.AngularVelocity();
			const Vector3 nRoll = rollingNormal.Normalized();
			const Vector3 rolling = wRel - Vector3::Dot(wRel, nRoll) * nRoll;

			const float rollingSpeed = rolling.Length();
			if (rollingSpeed > 1e-6f)
			{
				const Vector3 axis = rolling / rollingSpeed;

				// How easily the two bodies turn around this axis.
				const float kA = va.InverseMassAngular(axis);
				const float kB = vb.InverseMassAngular(axis);

				if (kA + kB > 1e-12f)
				{
					// The angular impulse that would stop the rolling, and the most the contact allows.
					const float stop = rollingSpeed / (kA + kB);
					const float allowed = contact.material.rollingResistance * (totalLambda * invH) * std::sqrt(leverSqr);
					const Vector3 impulse = std::min(stop, allowed) * axis;

					va.ApplyAngularImpulse(-impulse);
					vb.ApplyAngularImpulse(impulse);
				}
			}
		}
	}
}
