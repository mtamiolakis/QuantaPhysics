#include <qtpch.h>

#include "PhysicsWorld.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Profiler/Profiler.h>
#include <Quanta/Diagnostics/Validation.h>
#include <Quanta/Diagnostics/Log.h>
#include <Quanta/Diagnostics/Version.h>
#include <Quanta/Simd/SimdConfig.h>
#include <Quanta/Forces/ForceFieldEvaluation.h>
#include <Quanta/Collisions/ColliderElements.h>

#include <thread>

namespace
{
#if defined(QT_SIMD_AVX512)
	constexpr const char* kSimdName = "AVX-512";
#elif defined(QT_SIMD_AVX2)
	constexpr const char* kSimdName = "AVX2";
#elif defined(QT_SIMD_SSE4)
	constexpr const char* kSimdName = "SSE4.1";
#elif defined(QT_SIMD_NEON)
	constexpr const char* kSimdName = "NEON";
#else
	constexpr const char* kSimdName = "scalar";
#endif
}


namespace Quanta
{
	namespace
	{
		// A contact anchor in world space: local to a rigidbody, already in world space for a static side.
		Math::Vector3 AnchorToWorld(const RigidbodyCollection& rigidbodies, const OwnerHandle owner, const Math::Vector3& anchor)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return anchor;

			const RigidbodyState& state = rigidbodies.GetInternalBodyState(RigidbodyHandle(owner.GetOwnerHandle()));
			return state.position + state.rotation.Rotate(anchor);
		}

		// The contact's points, with normals from its A to its B.
		template <typename T>
		int FillContactPoints(const T& contact, const RigidbodyCollection& rigidbodies, const float invH, ContactPointInfo* outPoints, const int capacity)
		{
			const int count = std::min(contact.pointCount, capacity);

			for (int i = 0; i < count; i++)
			{
				const RigidRigidContactPoint& point = contact.points[i];
				const Math::Vector3 onA = AnchorToWorld(rigidbodies, contact.ownerA, point.anchorA);
				const Math::Vector3 onB = AnchorToWorld(rigidbodies, contact.ownerB, point.anchorB);
				const Math::Vector3& normal = PointNormal(contact, i);

				ContactPointInfo& info = outPoints[i];
				info = {};
				info.position = 0.5f * (onA + onB);
				info.normal = normal;
				info.separation = Math::Vector3::Dot(onB - onA, normal);
				info.normalImpulse = point.totalCorrectionLambda * invH;
			}

			return count;
		}

		bool IsMeshShape(const ShapeHandle& shape)
		{
			const ShapeType type = shape.GetShapeType();
			return type == ShapeType::TriangleMesh || type == ShapeType::HeightField;
		}

		float SoftShapeRadius(const ShapeCollection& shapes, const ShapeHandle& shape)
		{
			float radius = 0.0f;
			shapes.VisitDynamic(shape, [&](const auto& soft) { radius = soft.GetRadius(); });
			return radius;
		}

		int SoftPointCount(const SoftContactConstraint& record)
		{
			int count = 0;
			for (const ContactRange& range : record.ranges)
				count += (int)range.count;
			return count;
		}

		// -- Soft features --
		ContactFeature ParticleFeature(const uint32_t particle)
		{
			return { ShapeFeature::SoftParticle, (int)particle, Math::Vector3(1.0f, 0.0f, 0.0f) };
		}

		ContactFeature SegmentFeature(const uint32_t segment, const float t)
		{
			return { ShapeFeature::SoftSegment, (int)segment, Math::Vector3(1.0f - t, t, 0.0f) };
		}

		Math::Vector3 OnSegment(const Softbody& body, const uint32_t(&particles)[2], const float t)
		{
			return (1.0f - t) * body.particles[particles[0]].pos + t * body.particles[particles[1]].pos;
		}

		// A soft contact against a rigid shape in world space, with the normal from the rigid shape towards the soft one.
		struct RigidSoftPoint
		{
			Math::Vector3 onRigid;
			Math::Vector3 onSoft;
			Math::Vector3 normal;
			float totalCorrectionLambda;
			ContactFeature softFeature;
			uint32_t rigidTriangle;
		};

		RigidSoftPoint ReadRigidSoft(const RigidParticleContactConstraint& c, const RigidbodyCollection& rigidbodies, const Softbody& body)
		{
			const Math::Vector3 center = body.particles[c.particle].pos;
			return { AnchorToWorld(rigidbodies, c.rigidOwner, c.localPointRigid), center - c.particleRadius * c.normal, c.normal, c.totalCorrectionLambda,
				ParticleFeature(c.particle), c.rigidTriangle };
		}

		RigidSoftPoint ReadRigidSoft(const RigidSegmentContactConstraint& c, const RigidbodyCollection& rigidbodies, const Softbody& body)
		{
			const Math::Vector3 center = OnSegment(body, c.particles, c.t);
			return { AnchorToWorld(rigidbodies, c.rigidOwner, c.localPointRigid), center - c.segmentRadius * c.normal, c.normal, c.totalCorrectionLambda,
				SegmentFeature(c.segment, c.t), c.rigidTriangle };
		}

		RigidSoftPoint ReadRigidSoft(const RigidTriangleContactConstraint& c, const RigidbodyCollection& rigidbodies, const Softbody& body)
		{
			const Math::Vector3 center = c.barycentric.x * body.particles[c.particles[0]].pos +
				c.barycentric.y * body.particles[c.particles[1]].pos +
				c.barycentric.z * body.particles[c.particles[2]].pos;
			return { AnchorToWorld(rigidbodies, c.rigidOwner, c.localPointRigid), center - c.triangleContactRadius * c.normal, c.normal, c.totalCorrectionLambda,
				{ ShapeFeature::SoftTriangle, (int)c.triangle, c.barycentric }, c.rigidTriangle };
		}

		// The record's points of element type T, from the rigid collider to the soft one.
		template <typename T>
		int FillRigidSoftPoints(const PhysicsWorld& world, const ColliderHandle mesh, const ContactConstraintSet& set, const SoftContactConstraint& record,
			const RigidbodyCollection& rigidbodies, const SoftbodyCollection& softbodies, const float invH, ContactPointInfo* outPoints, const int capacity)
		{
			const ContactRange range = record.ranges[SoftElementTypeIndex(T::Type)];
			const std::vector<T>& elements = set.GetTypeSet<T>().constraints;

			const int count = std::min((int)range.count, capacity);
			for (int n = 0; n < count; n++)
			{
				const T& c = elements[range.first + n];
				const RigidSoftPoint p = ReadRigidSoft(c, rigidbodies, softbodies.GetInternalSoftbody(c.softbody));

				ContactPointInfo& info = outPoints[n];
				info = {};
				info.position = 0.5f * (p.onRigid + p.onSoft);
				info.normal = p.normal;
				info.separation = Math::Vector3::Dot(p.onSoft - p.onRigid, p.normal);
				info.normalImpulse = p.totalCorrectionLambda * invH;
				info.featureB = p.softFeature;

				// A mesh side names the triangle the point is on.
				if (mesh.IsValid())
				{
					info.featureA.feature = ShapeFeature::Triangle;
					info.featureA.index = (int)p.rigidTriangle;

					Math::Vector3 corners[3];
					if (GetColliderElementTriangle(world, mesh, ShapeFeature::Triangle, info.featureA.index, corners[0], corners[1], corners[2]))
						Math::ClosestPointOnTriangle(p.onRigid, corners[0], corners[1], corners[2], info.featureA.barycentric);
				}
			}

			return count;
		}
	
		// A soft-soft contact in world space, from the element's B side to its A side.
		// The centers are on the elements' cores: surface points are offset by each side's radius.
		struct SoftSoftPoint
		{
			SoftbodyHandle bodyA;
			Math::Vector3 centerA;
			Math::Vector3 centerB;
			Math::Vector3 normal;
			float totalCorrectionLambda;
			ContactFeature featureA;
			ContactFeature featureB;
		};

		SoftSoftPoint ReadSoftSoft(const ParticleParticleContactConstraint& c, const SoftbodyCollection& softbodies)
		{
			const Math::Vector3 centerA = softbodies.GetInternalSoftbody(c.bodyA).particles[c.particleA].pos;
			const Math::Vector3 centerB = softbodies.GetInternalSoftbody(c.bodyB).particles[c.particleB].pos;

			// The stored normal is only set while penetrating: take it from the centers.
			const Math::Vector3 d = centerA - centerB;
			const float length = d.Length();
			const Math::Vector3 normal = length > 1e-6f ? d / length : c.normal;

			return { c.bodyA, centerA, centerB, normal, c.totalCorrectionLambda, ParticleFeature(c.particleA), ParticleFeature(c.particleB) };
		}

		SoftSoftPoint ReadSoftSoft(const ParticleSegmentContactConstraint& c, const SoftbodyCollection& softbodies)
		{
			const Math::Vector3 centerA = softbodies.GetInternalSoftbody(c.bodyA).particles[c.particleA].pos;
			const Math::Vector3 centerB = OnSegment(softbodies.GetInternalSoftbody(c.bodyB), c.particlesB, c.t);
			return { c.bodyA, centerA, centerB, c.normal, c.totalCorrectionLambda, ParticleFeature(c.particleA), SegmentFeature(c.segmentB, c.t) };
		}

		SoftSoftPoint ReadSoftSoft(const ParticleTriangleContactConstraint& c, const SoftbodyCollection& softbodies)
		{
			const Softbody& bodyB = softbodies.GetInternalSoftbody(c.bodyB);
			const Math::Vector3 centerA = softbodies.GetInternalSoftbody(c.bodyA).particles[c.particleA].pos;
			const Math::Vector3 centerB = c.barycentricB.x * bodyB.particles[c.particlesB[0]].pos +
				c.barycentricB.y * bodyB.particles[c.particlesB[1]].pos +
				c.barycentricB.z * bodyB.particles[c.particlesB[2]].pos;
			return { c.bodyA, centerA, centerB, c.normal, c.totalCorrectionLambda,
				ParticleFeature(c.particleA),{ ShapeFeature::SoftTriangle, (int)c.triangleB, c.barycentricB } };
		}

		SoftSoftPoint ReadSoftSoft(const SegmentSegmentContactConstraint& c, const SoftbodyCollection& softbodies)
		{
			const Math::Vector3 centerA = OnSegment(softbodies.GetInternalSoftbody(c.bodyA), c.particlesA, c.s);
			const Math::Vector3 centerB = OnSegment(softbodies.GetInternalSoftbody(c.bodyB), c.particlesB, c.t);
			return { c.bodyA, centerA, centerB, c.normal, c.totalCorrectionLambda, SegmentFeature(c.segmentA, c.s), SegmentFeature(c.segmentB, c.t) };
		}

		// The record's points of element type T, from the pair's first collider to its second.
		// An element's A side can belong to either collider: its owner says which.
		template <typename T>
		int FillSoftSoftPoints(const ContactConstraintSet& set, const SoftContactConstraint& record, const SoftbodyCollection& softbodies,
			const OwnerHandle firstOwner, const float firstRadius, const float secondRadius, const float invH, ContactPointInfo* outPoints, const int capacity)
		{
			const ContactRange range = record.ranges[SoftElementTypeIndex(T::Type)];
			const std::vector<T>& elements = set.GetTypeSet<T>().constraints;

			const int count = std::min((int)range.count, capacity);
			for (int n = 0; n < count; n++)
			{
				const SoftSoftPoint p = ReadSoftSoft(elements[range.first + n], softbodies);
				const bool aIsFirst = OwnerHandle(p.bodyA) == firstOwner;

				// Surface points: each center pushed by its own radius towards the other side.
				const float radiusA = aIsFirst ? firstRadius : secondRadius;
				const float radiusB = aIsFirst ? secondRadius : firstRadius;
				const Math::Vector3 onA = p.centerA - radiusA * p.normal;
				const Math::Vector3 onB = p.centerB + radiusB * p.normal;

				// p.normal goes from B to A: flip it when A is the first collider.
				const Math::Vector3 normal = aIsFirst ? -p.normal : p.normal;
				const Math::Vector3& onFirst = aIsFirst ? onA : onB;
				const Math::Vector3& onSecond = aIsFirst ? onB : onA;

				ContactPointInfo& info = outPoints[n];
				info = {};
				info.position = 0.5f * (onFirst + onSecond);
				info.normal = normal;
				info.separation = Math::Vector3::Dot(onSecond - onFirst, normal);
				info.normalImpulse = p.totalCorrectionLambda * invH;
				info.featureA = aIsFirst ? p.featureA : p.featureB;
				info.featureB = aIsFirst ? p.featureB : p.featureA;
			}

			return count;
		}
	}

	PhysicsWorld::PhysicsWorld()
		:PhysicsWorld::PhysicsWorld(PhysicsWorldConfiguration::Default(), PhysicsWorldOptions::Default())
	{}

	PhysicsWorld::PhysicsWorld(const PhysicsWorldConfiguration& config, const PhysicsWorldOptions& options)
		:config(config), softbodies(config.initialSoftbodyAllocationSize), rigidbodies(config.initialRigidbodyAllocationSize), joints(), shapes(), colliders(), surfaceMaterials(), broadPhase(), narrowPhase(), solver(softbodies, rigidbodies, joints, contactConstraints), options(options), threadPool(config.workerCount, config.jobSystem)
	{
		ValidateConfiguration();
		ValidateOptions();

		// Sleeping bodies leave the solver's constraints, and waking bodies come back.
		SoftbodyActivityHooks softbodyHooks;
		softbodyHooks.context = &solver;
		softbodyHooks.onSleep = [](void* context, SoftbodyHandle handle) { static_cast<XPBDSolver*>(context)->RemoveSoftbodyConstraints(handle); };
		softbodyHooks.onWake = [](void* context, SoftbodyHandle handle) { static_cast<XPBDSolver*>(context)->AddSoftbodyConstraints(handle); };
		activityManager.SetSoftbodyHooks(softbodyHooks);

		JointHooks jointHooks;
		jointHooks.context = &solver;
		jointHooks.onActivated = [](void* context, JointHandle handle) { static_cast<XPBDSolver*>(context)->AddJointConstraint(handle); };
		jointHooks.onDeactivating = [](void* context, JointHandle handle) { static_cast<XPBDSolver*>(context)->RemoveJointConstraint(handle); };
		joints.SetHooks(jointHooks);

		// Awake rigid contacts live in the solver's lanes.
		contactConstraints.SetSolverStorage(&solver);

#ifdef QT_ENABLE_DIAGNOSTICS
		QT_LOG_INFO("Quanta %s (%s), %d worker threads", GetVersionString(), kSimdName, config.workerCount);

		const unsigned int hardwareThreads = std::thread::hardware_concurrency();   // 0 when unknown
		if (hardwareThreads > 0 && (unsigned int)config.workerCount > hardwareThreads)
			QT_LOG_WARNING("workerCount (%d) is above the %u hardware threads: the extra workers compete for cores and slow the step down", config.workerCount, hardwareThreads);
#endif
	}

	// --- Time Stepping ---
	void PhysicsWorld::TimeStep(float dt)
	{
		QT_ASSERT(Validation::IsNonNegative(dt), "The time step must be finite and not negative");

		if (dt <= 0)
		{
			return;
		}

		lastTimeStep = dt;

		// After the early return: every path from here reaches QT_STEP_END().
		QT_STEP_START();

		// Compute substep number and substep time.
		int subSteps = std::max(options.solverSubsteps, 1);
		float h = dt / subSteps;

		// Before solving do bookeeping:
		// - Wake all bodies, queued for waking up
		// - Apply body updates, including to the bodies just woken
		{
			QT_PROFILE_SCOPE("PreSolve: Apply Changes");
			contactCache.ClearContactEvents();
			joints.ClearEvents();

			activityManager.WakeMarked(rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints);

			softbodies.ApplyPendingChanges([&](const SoftbodyHandle handle) { solver.UpdateSoftbodyConstraints(handle); });
			joints.FlushDirty([&](const JointHandle handle) { solver.UpdateJointConstraint(handle); });

			colliders.RefreshDirtyRigidbodyColliders(rigidbodies, shapes, broadPhase, options.broadPhaseMargin, options.speculativeDistance, dt);
			colliders.RefreshDirtySoftbodyColliders(softbodies, shapes, broadPhase, options.broadPhaseMargin, options.softSpeculativeDistance, dt);
		}

		// Apply all forces of the force fields.
		{
			QT_PROFILE_SCOPE("Force Fields");
			ApplyForceFields(*this);
		}

		// Find broad phase pairs
		{
			QT_PROFILE_SCOPE("Broad Phase");
			broadPhase.GeneratePairs(options.collisionMatrix, collisionFilter, threadPool);
		}

		{
			QT_PROFILE_SCOPE("Narrow - Generate Rigid Contacts");
			// Build contact lists
			contactCache.SetReuseTolerance(options.contactReuseDistance, options.contactReuseAngle);
			narrowPhase.GenerateRigidContacts(broadPhase, colliders, surfaceMaterials, shapes, rigidbodies, softbodies, contactCache, contactConstraints, options.speculativeDistance, dt, threadPool);
			contactCache.FlushRigid(contactConstraints, colliders);
		}

		{
			QT_PROFILE_SCOPE("Narrow - Prepare Soft");
			// Updates the softbody shapes' trees: each primitive's leaf covers where it may go during this step.
			narrowPhase.PrepareCandidateDynamicShapeColliders(options, broadPhase, colliders, shapes, softbodies, dt, threadPool);
		}

		{
			QT_PROFILE_SCOPE("Narrow - Generate Soft Contacts");
			narrowPhase.GenerateSoftContacts(broadPhase, colliders, surfaceMaterials, shapes, rigidbodies, softbodies, contactCache, contactConstraints, options.softSpeculativeDistance, dt, threadPool);
			contactCache.FlushSoft(contactConstraints, colliders);
		}

		{
			QT_PROFILE_SCOPE("Wake Bodies");

			// Woken softbodies have no contacts yet: they had no pairs while asleep. Their new contacts may wake more islands.
			while (options.enableSleeping && activityManager.WakeBodies(rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints))
			{
				broadPhase.GeneratePairs(options.collisionMatrix, collisionFilter, threadPool);
				narrowPhase.PrepareCandidateDynamicShapeColliders(options, broadPhase, colliders, shapes, softbodies, dt, threadPool);
				narrowPhase.GenerateSoftContacts(broadPhase, colliders, surfaceMaterials, shapes, rigidbodies, softbodies, contactCache, contactConstraints, options.softSpeculativeDistance, dt, threadPool);
				contactCache.FlushSoft(contactConstraints, colliders);
			}
		}

		{
			QT_PROFILE_SCOPE("Build Colours");
			solver.PrepareContacts(threadPool);
		}

		// Clears the recorded joint reaction forces before a new step
		solver.ClearJointReactions(subSteps, h);

		// Solver loop
		for (int n = 0; n < subSteps; n++)
		{
			{
				QT_PROFILE_SCOPE("Integrate");
				solver.Integrate(options, h, threadPool);
			}

			{
				QT_PROFILE_SCOPE("Solve Softbody Constraints");

				// Solve constraints
				solver.SolveSoftbodyConstraints(options, h, threadPool);
			}

			{
				QT_PROFILE_SCOPE("Solve Constraints");
				solver.SolveConstraints(options, h, n == 0, threadPool);
			}

			{
				QT_PROFILE_SCOPE("Velocity Update");
				solver.UpdateVelocities(options, h, threadPool);
			}

			{
				QT_PROFILE_SCOPE("Solve Velocities");
				solver.SolveVelocities(options, h, threadPool);
			}
		}

		{
			QT_PROFILE_SCOPE("Clear Forces");
			rigidbodies.GetActiveSet().ClearForces();
			softbodies.GetActiveSet().ClearForces();
		}

		// Joint break events.
		{
			QT_PROFILE_SCOPE("Joint Breaks");
			solver.GenerateJointEvents();
		}

		// Contact events, from what touched during the substeps.
		{
			QT_PROFILE_SCOPE("Contact Events");
			contactCache.GenerateContactEvents(contactConstraints, this, threadPool);
		}

		// Update colliders (bounds & world positions)
		{
			QT_PROFILE_SCOPE("Update Colliders");
			colliders.UpdateActiveRigidbodyColliders(rigidbodies, shapes, broadPhase, options.broadPhaseMargin, options.speculativeDistance, dt, threadPool);

			colliders.UpdateActiveSoftbodyColliders(softbodies, shapes, broadPhase, options.broadPhaseMargin, options.softSpeculativeDistance, dt, threadPool);
		}

		// Detect trigger events
		// We do not detect trigger events in the narrow pass,
		// since users find it more convenient to receive callbacks
		// on the main thread and not on worker threads. Additionally,
		// testing for trigger events after solving we only test once, and we send
		// the events based on the updated states of the colliders.
		{
			QT_PROFILE_SCOPE("Triggers");
			triggers.Update(*this, threadPool);
		}

		// Sleep Bodies
		if (options.enableSleeping)
		{
			{
				QT_PROFILE_SCOPE("Update Sleep Candidates");
				activityManager.UpdateSleepCandidates(rigidbodies, softbodies, dt, threadPool);
			}

			{
				QT_PROFILE_SCOPE("Sleep Bodies");
				activityManager.SleepBodies(rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints);
			}
		}

		QT_STEP_END();
	}

	// --- Softbodies ---
	SoftbodyHandle PhysicsWorld::Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
	{
		Validate(desc, spawnPose);

		const SoftbodyHandle handle = softbodies.Add(desc, spawnPose);
		solver.AddSoftbodyConstraints(handle);
		return handle;
	}

	void PhysicsWorld::Remove(const SoftbodyHandle handle)
	{
		QT_ASSERT(softbodies.SoftbodyExists(handle), "Removing a softbody that doesn't exist");

		// Before removing the body, remove all attached joints, if any.
		std::vector<JointHandle> attachedJoints = softbodies.GetAttachedJoints(handle);

		for (int j = (int)attachedJoints.size() - 1; j >= 0; j--)
		{
			if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
				joints.Remove(attachedJoints[j], softbodies, rigidbodies, collisionFilter);
		}

		// Remove body colliders if any.
		std::vector<ColliderHandle> attachedColliders = softbodies.GetAttachedColliders(handle);
		for (int c = (int)attachedColliders.size() - 1; c >= 0; c--)
		{
			const ColliderHandle col = attachedColliders[c];

			// Remove from triggers
			triggers.OnColliderRemoved(col);

			// Remove contacts
			contactCache.RemovePairsOf(col, contactConstraints);

			colliders.Remove(col, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);
		}

		// Wake island
		MarkToWake(handle);

		// Out of the solver before its particles are freed.
		solver.RemoveSoftbodyConstraints(handle);

		// Remove the body itself.
		softbodies.Remove(handle);
	}

	// --- Contacts ---
	int PhysicsWorld::ReadContactPoints(const ContactConstraintHandle handle, const ColliderHandle a, const ColliderHandle b, ContactPointInfo* outPoints, const int capacity) const
	{
		const float invH = (float)std::max(options.solverSubsteps, 1) / lastTimeStep;

		int count = 0;
		switch (contactConstraints.GetType(handle))
		{
		case ContactConstraintType::RigidRigid:
		{

			count = FillContactPoints(contactConstraints.ReadContactConstraint<RigidRigidContactConstraint>(handle), rigidbodies, invH, outPoints, capacity);
			break;

		}
		case ContactConstraintType::RigidRigidNonConvex:
		{

			const RigidRigidNonConvexContactConstraint contact = contactConstraints.ReadContactConstraint<RigidRigidNonConvexContactConstraint>(handle);
			count = FillContactPoints(contact, rigidbodies, invH, outPoints, capacity);

			// The mesh side names the triangle each point is on.
			const ColliderPair pair(a, b);
			const bool meshIsA = IsMeshShape(colliders.GetInternalCollider(pair.First()).shape);
			const ColliderHandle mesh = meshIsA ? pair.First() : pair.Second();
			for (int i = 0; i < count; i++)
			{
				ContactFeature& feature = meshIsA ? outPoints[i].featureA : outPoints[i].featureB;
				feature.feature = ShapeFeature::Triangle;
				feature.index = (int)contact.points[i].triangle;

				Math::Vector3 corners[3];
				if (GetColliderElementTriangle(*this, mesh, ShapeFeature::Triangle, feature.index, corners[0], corners[1], corners[2]))
					Math::ClosestPointOnTriangle(outPoints[i].position, corners[0], corners[1], corners[2], feature.barycentric);
			}
			break;
		}
		case ContactConstraintType::Soft:
		{
			count = ReadSoftContactPoints(handle, ColliderPair(a, b), outPoints, capacity);
			break;
		}

		default:
			break;
		}

		// Contacts are stored with the lower handle as A: flip to go from a to b.
		if (b < a)
		{
			for (int i = 0; i < count; i++)
			{
				outPoints[i].normal = -outPoints[i].normal;
				std::swap(outPoints[i].featureA, outPoints[i].featureB);
			}
		}

		return count;
	}

	int PhysicsWorld::ReadSoftContactPoints(const ContactConstraintHandle handle, const ColliderPair pair, ContactPointInfo* outPoints, const int capacity) const
	{
		const SoftContactConstraint& record = contactConstraints.GetInternalContactConstraint<SoftContactConstraint>(handle);
		const ContactConstraintSet& set = contactConstraints.GetSetOf(handle);

		const Collider& first = colliders.GetInternalCollider(pair.First());
		const Collider& second = colliders.GetInternalCollider(pair.Second());
		const bool firstIsSoft = first.owner.GetOwnerType() == OwnerType::Softbody;
		const bool secondIsSoft = second.owner.GetOwnerType() == OwnerType::Softbody;

		const float invH = (float)std::max(options.solverSubsteps, 1) / lastTimeStep;

		// Both soft: the points are already from the first collider to the second.
		if (firstIsSoft && secondIsSoft)
		{
			const float firstRadius = SoftShapeRadius(shapes, first.shape);
			const float secondRadius = SoftShapeRadius(shapes, second.shape);

			int count = 0;
			count += FillSoftSoftPoints<ParticleParticleContactConstraint>(set, record, softbodies, first.owner, firstRadius, secondRadius, invH, outPoints + count, capacity - count);
			count += FillSoftSoftPoints<ParticleSegmentContactConstraint>(set, record, softbodies, first.owner, firstRadius, secondRadius, invH, outPoints + count, capacity - count);
			count += FillSoftSoftPoints<ParticleTriangleContactConstraint>(set, record, softbodies, first.owner, firstRadius, secondRadius, invH, outPoints + count, capacity - count);
			count += FillSoftSoftPoints<SegmentSegmentContactConstraint>(set, record, softbodies, first.owner, firstRadius, secondRadius, invH, outPoints + count, capacity - count);
			return count;
		}

		const ColliderHandle rigid = firstIsSoft ? pair.Second() : pair.First();
		const ColliderHandle mesh = IsMeshShape(colliders.GetInternalCollider(rigid).shape) ? rigid : ColliderHandle();

		int count = 0;
		count += FillRigidSoftPoints<RigidParticleContactConstraint>(*this, mesh, set, record, rigidbodies, softbodies, invH, outPoints + count, capacity - count);
		count += FillRigidSoftPoints<RigidSegmentContactConstraint>(*this, mesh, set, record, rigidbodies, softbodies, invH, outPoints + count, capacity - count);
		count += FillRigidSoftPoints<RigidTriangleContactConstraint>(*this, mesh, set, record, rigidbodies, softbodies, invH, outPoints + count, capacity - count);

		// Filled from the rigid collider to the soft one: flip to go from the first to the second.
		if (firstIsSoft)
		{
			for (int i = 0; i < count; i++)
			{
				outPoints[i].normal = -outPoints[i].normal;
				std::swap(outPoints[i].featureA, outPoints[i].featureB);
			}
		}

		return count;
	}

	int PhysicsWorld::GetContactPointCount(const ColliderHandle a, const ColliderHandle b) const
	{
		if (a == b || !colliders.ColliderExists(a) || !colliders.ColliderExists(b))
			return 0;

		ContactConstraintHandle handle;
		if (!contactCache.TryGetContact(ColliderPair(a, b), handle))
			return 0;

		switch (contactConstraints.GetType(handle))
		{
		case ContactConstraintType::RigidRigid:
			return contactConstraints.ReadContactConstraint<RigidRigidContactConstraint>(handle).pointCount;
		case ContactConstraintType::RigidRigidNonConvex:
			return contactConstraints.ReadContactConstraint<RigidRigidNonConvexContactConstraint>(handle).pointCount;
		case ContactConstraintType::Soft:
			return SoftPointCount(contactConstraints.GetInternalContactConstraint<SoftContactConstraint>(handle));
		default:
			return 0;
		}
	}

	int PhysicsWorld::GetContactPoints(const ColliderHandle a, const ColliderHandle b, ContactPointInfo* outPoints, const int capacity) const
	{
		QT_ASSERT(capacity >= 0 && (outPoints != nullptr || capacity == 0), "The output needs room for 'capacity' points");

		if (capacity <= 0 || a == b || !colliders.ColliderExists(a) || !colliders.ColliderExists(b))
			return 0;

		ContactConstraintHandle handle;
		if (!contactCache.TryGetContact(ColliderPair(a, b), handle))
			return 0;

		return ReadContactPoints(handle, a, b, outPoints, capacity);
	}

	// --- Trigger elements ---
	template <typename F>
	void PhysicsWorld::ForEachTriggerElement(const ColliderHandle trigger, const ColliderHandle visitor, F&& f) const
	{
		if (trigger == visitor || !colliders.ColliderExists(trigger) || !colliders.ColliderExists(visitor))
			return;

		const Collider& t = colliders.colliders[trigger];
		const Collider& v = colliders.colliders[visitor];
		QT_ASSERT(t.GetIsTrigger(), "GetTriggerElements needs a trigger collider");

		// TODO: Add mesh and heightfields with the feature element Triangle
		if (!t.GetIsTrigger() || v.owner.GetOwnerType() != OwnerType::Softbody)
			return;

		const Math::Pose& pose = colliders.worldPose[trigger];
		const auto visit = [&](const auto& shape)
			{
				shapes.VisitDynamic(v.shape, [&](const auto& dynamic)
					{
						using Dynamic = std::decay_t<decltype(dynamic)>;

						if constexpr (Dynamic::kHasTriangles)
							OverlapTriangles(shape, pose, dynamic, [&](uint32_t i) { return f(TriggerElement{ ShapeFeature::SoftTriangle, (int)i }); });
						else if constexpr (Dynamic::kHasSegments)
							OverlapSegments(shape, pose, dynamic, [&](uint32_t i) { return f(TriggerElement{ ShapeFeature::SoftSegment, (int)i }); });
						else
							OverlapPoints(shape, pose, dynamic, [&](uint32_t p) { return f(TriggerElement{ ShapeFeature::SoftParticle, (int)dynamic.PointParticle(p) }); });
					});
			};

		switch (t.shape.GetShapeType())
		{
		case ShapeType::Sphere:  visit(shapes.Get<Sphere>(t.shape)); break;
		case ShapeType::Box:     visit(shapes.Get<Box>(t.shape)); break;
		case ShapeType::Capsule: visit(shapes.Get<Capsule>(t.shape)); break;
		default: break;
		}
	}

	int PhysicsWorld::GetTriggerElementCount(const ColliderHandle trigger, const ColliderHandle visitor) const
	{
		int count = 0;
		ForEachTriggerElement(trigger, visitor, [&](const TriggerElement&) { count++; return true; });
		return count;
	}

	int PhysicsWorld::GetTriggerElements(const ColliderHandle trigger, const ColliderHandle visitor, TriggerElement* outElements, const int capacity) const
	{
		QT_ASSERT(capacity >= 0 && (outElements != nullptr || capacity == 0), "The output needs room for 'capacity' elements");

		if (capacity <= 0)
			return 0;

		int count = 0;
		ForEachTriggerElement(trigger, visitor, [&](const TriggerElement& e)
			{
				outElements[count++] = e;
				return count < capacity;
			});
		return count;
	}

	void PhysicsWorld::GetTriggerElements(const ColliderHandle trigger, const ColliderHandle visitor, std::vector<TriggerElement>& outElements) const
	{
		outElements.clear();
		ForEachTriggerElement(trigger, visitor, [&](const TriggerElement& e) { outElements.push_back(e); return true; });
	}

	// --- Generic ---
	void Quanta::PhysicsWorld::Clear()
	{
		// Solver constraints first: they point into the bodies' particles.
		solver.ClearConstraints();

		// Bodies
		softbodies.Clear();
		rigidbodies.Clear();

		// Collisions
		shapes.Clear();
		colliders.Clear();
		triggers.Clear();
		collisionFilter.Clear();
		surfaceMaterials.Clear();
		broadPhase.Clear();
		contactCache.Clear();
		contactConstraints.Clear();

		// Forces
		forceFields.Clear();

		// Joints
		joints.Clear();

		// Sleeping
		activityManager.Clear();
	}
}