#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Collections/StridedSpan.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	class SoftbodyCollection;

	struct SoftPhysicsMaterialDescription;

	struct Softbody;
	struct Particle;
	struct DistanceConstraint;
	struct TetrahedronVolumeConstraint;
	struct DihedralBendConstraint;
	struct SegmentBendConstraint;
	struct TetrahedronElasticityConstraint;
	struct SphereDescription;
	struct BoxDescription;
	struct CapsuleDescription;
	struct JointHandle;
	struct FluidFlow;
	class PhysicsWorld;

	/**
	 * @brief Reads and changes one particle of a softbody. Get one from SoftbodyRef::GetParticleRef.
	 *
	 * A ref pairs the body's handle and the particle's index with the world. It's cheap to copy and doesn't own the particle.
	 * When the particle doesn't exist, getters return a default value (zero or `false`) and setters do nothing.
	 * Changing the particle wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API ParticleRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetParticleBody() const;

		Particle& GetInternalParticle() const;

	public:
		/**
		 * @brief Creates a ref to the particle. Prefer SoftbodyRef::GetParticleRef.
		 * @param bodyHandle The softbody's handle.
		 * @param particleIndex The particle's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		ParticleRef(SoftbodyHandle bodyHandle, int particleIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing particle. */
		bool IsValid() const;

		/** @brief Returns whether the particle is pinned. */
		bool IsPinned() const;

		/**
		 * @brief Pins or unpins the particle.
		 *
		 * A pinned particle ignores forces and constraints and only moves with MovePinned.
		 * Pinning stops it. Unpinning gives it back its mass and keeps its velocity.
		 *
		 * @param pinned `true` to pin, `false` to unpin.
		 */
		void SetPinned(bool pinned) const;

		/** @brief Gets the particle's mass. Pinned particles keep theirs for when they're unpinned. */
		float GetMass() const;

		/**
		 * @brief Sets the particle's mass.
		 * @param mass The mass. Must be positive.
		 */
		void SetMass(float mass) const;

		/** @brief Gets the particle's position, in world space. */
		Math::Vector3 GetPosition() const;

		/**
		 * @brief Moves the particle to the position without giving it velocity.
		 *
		 * Queries see the new position after the next step.
		 *
		 * @param position The position, in world space.
		 */
		void SetPosition(const Math::Vector3& position) const;

		/** @brief Gets the particle's velocity, in world space. */
		Math::Vector3 GetVelocity() const;

		/**
		 * @brief Sets the particle's velocity.
		 * @param velocity The velocity, in world space.
		 */
		void SetVelocity(const Math::Vector3& velocity) const;

		/**
		 * @brief Moves a pinned particle to the target over the next step.
		 *
		 * Sets the velocity that reaches the target in `dt`. The velocity is kept afterwards,
		 * so call it every step while the particle follows a path.
		 *
		 * @param target The target position, in world space.
		 * @param dt The next step's time step.
		 * @pre The particle is pinned.
		 */
		void MovePinned(const Math::Vector3& target, float dt) const;

		/**
		 * @brief Applies a force to the particle during the next step. Ignored on pinned particles.
		 * @param force The force, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		/**
		 * @brief Applies an impulse to the particle, changing its velocity at once. Ignored on pinned particles.
		 * @param impulse The impulse, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyImpulse(const Math::Vector3& impulse, bool wake = true) const;
	};

	/**
	 * @brief Reads and changes one distance constraint of a softbody. Get one from SoftbodyRef::GetDistanceConstraintRef.
	 *
	 * A distance constraint keeps two particles at their rest distance.
	 * When the constraint doesn't exist, getters return a default value (-1 for indices, 0 otherwise) and setters do nothing.
	 * Changing the constraint wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API DistanceConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		DistanceConstraint& GetInternalConstraint() const;

	public:
		/**
		 * @brief Creates a ref to the constraint. Prefer SoftbodyRef::GetDistanceConstraintRef.
		 * @param bodyHandle The softbody's handle.
		 * @param constraintIndex The constraint's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing constraint. */
		bool IsValid() const;

		/** @brief Gets the index of the body material the constraint uses. */
		int GetMaterialIndex() const;

		/**
		 * @brief Makes the constraint use another of the body's materials.
		 * @param newMaterialIndex The material's index.
		 * @pre The index is less than SoftbodyRef::GetMaterialCount.
		 */
		void SetMaterial(int newMaterialIndex) const;

		/** @brief Gets the index of the first particle. */
		int GetParticleAIndex() const;

		/** @brief Gets the index of the second particle. */
		int GetParticleBIndex() const;

		/** @brief Gets the distance the constraint keeps the particles at. */
		float GetRestDistance() const;

		/**
		 * @brief Sets the distance the constraint keeps the particles at.
		 * @param restDistance The distance. Can't be negative.
		 */
		void SetRestDistance(float restDistance) const;
	};

	/**
	 * @brief Reads and changes one volume constraint of a softbody. Get one from SoftbodyRef::GetTetrahedronVolumeConstraintRef.
	 *
	 * A volume constraint keeps a tetrahedron of four particles at its rest volume.
	 * When the constraint doesn't exist, getters return a default value (-1 for indices, 0 otherwise) and setters do nothing.
	 * Changing the constraint wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API TetrahedronVolumeConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		TetrahedronVolumeConstraint& GetInternalConstraint() const;

	public:
		/**
		 * @brief Creates a ref to the constraint. Prefer SoftbodyRef::GetTetrahedronVolumeConstraintRef.
		 * @param bodyHandle The softbody's handle.
		 * @param constraintIndex The constraint's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		TetrahedronVolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing constraint. */
		bool IsValid() const;

		/** @brief Gets the index of the body material the constraint uses. */
		int GetMaterialIndex() const;

		/**
		 * @brief Makes the constraint use another of the body's materials.
		 * @param newMaterialIndex The material's index.
		 * @pre The index is less than SoftbodyRef::GetMaterialCount.
		 */
		void SetMaterial(int newMaterialIndex) const;

		/** @brief Gets the index of the tetrahedron's first particle. */
		int GetParticleAIndex() const;

		/** @brief Gets the index of the tetrahedron's second particle. */
		int GetParticleBIndex() const;

		/** @brief Gets the index of the tetrahedron's third particle. */
		int GetParticleCIndex() const;

		/** @brief Gets the index of the tetrahedron's fourth particle. */
		int GetParticleDIndex() const;

		/** @brief Gets the volume the constraint keeps the tetrahedron at. */
		float GetRestVolume() const;

		/**
		 * @brief Sets the volume the constraint keeps the tetrahedron at.
		 * @param restVolume The volume. Must be finite.
		 */
		void SetRestVolume(float restVolume) const;
	};

	/**
	 * @brief Reads and changes one dihedral bend constraint of a softbody. Get one from SoftbodyRef::GetDihedralBendConstraintRef.
	 *
	 * A dihedral bend constraint keeps two triangles that share an edge at their rest angle. Cloth uses it to resist folding.
	 * When the constraint doesn't exist, getters return a default value (-1 for indices, 0 otherwise) and setters do nothing.
	 * Changing the constraint wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API DihedralBendConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		DihedralBendConstraint& GetInternalConstraint() const;

	public:
		/**
		 * @brief Creates a ref to the constraint. Prefer SoftbodyRef::GetDihedralBendConstraintRef.
		 * @param bodyHandle The softbody's handle.
		 * @param constraintIndex The constraint's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		DihedralBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing constraint. */
		bool IsValid() const;

		/** @brief Gets the index of the body material the constraint uses. */
		int GetMaterialIndex() const;

		/**
		 * @brief Makes the constraint use another of the body's materials.
		 * @param newMaterialIndex The material's index.
		 * @pre The index is less than SoftbodyRef::GetMaterialCount.
		 */
		void SetMaterial(int newMaterialIndex) const;

		/** @brief Gets the index of the first particle on the shared edge. */
		int GetParticleAIndex() const;

		/** @brief Gets the index of the second particle on the shared edge. */
		int GetParticleBIndex() const;

		/** @brief Gets the index of the first triangle's opposite corner. */
		int GetParticleCIndex() const;

		/** @brief Gets the index of the second triangle's opposite corner. */
		int GetParticleDIndex() const;

		/** @brief Gets the signed angle between the triangles at rest, in radians. 0 is flat. */
		float GetRestAngle() const;

		/**
		 * @brief Sets the signed angle between the triangles at rest.
		 * @param restAngle The angle, in radians, in [-pi, pi]. 0 is flat.
		 */
		void SetRestAngle(float restAngle) const;
	};

	/**
	 * @brief Reads and changes one segment bend constraint of a softbody. Get one from SoftbodyRef::GetSegmentBendConstraintRef.
	 *
	 * A segment bend constraint keeps two segments that share a particle at their rest bend. Ropes use it to resist bending.
	 * When the constraint doesn't exist, getters return a default value (-1 for indices, 0 otherwise) and setters do nothing.
	 * Changing the constraint wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API SegmentBendConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		SegmentBendConstraint& GetInternalConstraint() const;

	public:
		/**
		 * @brief Creates a ref to the constraint. Prefer SoftbodyRef::GetSegmentBendConstraintRef.
		 * @param bodyHandle The softbody's handle.
		 * @param constraintIndex The constraint's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		SegmentBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing constraint. */
		bool IsValid() const;

		/** @brief Gets the index of the body material the constraint uses. */
		int GetMaterialIndex() const;

		/**
		 * @brief Makes the constraint use another of the body's materials.
		 * @param newMaterialIndex The material's index.
		 * @pre The index is less than SoftbodyRef::GetMaterialCount.
		 */
		void SetMaterial(int newMaterialIndex) const;

		/** @brief Gets the index of the first end particle. */
		int GetParticleAIndex() const;

		/** @brief Gets the index of the middle particle, shared by the two segments. */
		int GetParticleBIndex() const;

		/** @brief Gets the index of the second end particle. */
		int GetParticleCIndex() const;

		/** @brief Gets the middle particle's distance from the three particles' center at rest. 0 is straight. */
		float GetRestHeight() const;

		/**
		 * @brief Sets the middle particle's distance from the three particles' center at rest.
		 * @param restHeight The distance. Can't be negative. 0 is straight.
		 */
		void SetRestHeight(float restHeight) const;
	};

	/**
	 * @brief Reads and changes one elasticity constraint of a softbody. Get one from SoftbodyRef::GetTetrahedronElasticityConstraintRef.
	 *
	 * An elasticity constraint makes a tetrahedron of four particles resist stretching, shearing and compression from its rest shape.
	 * When the constraint doesn't exist, getters return a default value (-1 for indices, 0 or identity otherwise) and setters do nothing.
	 * Changing the constraint wakes its body.
	 * @ingroup Softbodies
	 */
	class QUANTA_API TetrahedronElasticityConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		TetrahedronElasticityConstraint& GetInternalConstraint() const;

	public:
		/**
		 * @brief Creates a ref to the constraint. Prefer SoftbodyRef::GetTetrahedronElasticityConstraintRef.
		 * @param bodyHandle The softbody's handle.
		 * @param constraintIndex The constraint's index in the body.
		 * @param physicsWorld The world the softbody is in.
		 */
		TetrahedronElasticityConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing constraint. */
		bool IsValid() const;

		/** @brief Gets the index of the body material the constraint uses. */
		int GetMaterialIndex() const;

		/**
		 * @brief Makes the constraint use another of the body's materials.
		 * @param newMaterialIndex The material's index.
		 * @pre The index is less than SoftbodyRef::GetMaterialCount.
		 */
		void SetMaterial(int newMaterialIndex) const;

		/** @brief Gets the index of the tetrahedron's first particle. */
		int GetParticleAIndex() const;

		/** @brief Gets the index of the tetrahedron's second particle. */
		int GetParticleBIndex() const;

		/** @brief Gets the index of the tetrahedron's third particle. */
		int GetParticleCIndex() const;

		/** @brief Gets the index of the tetrahedron's fourth particle. */
		int GetParticleDIndex() const;

		/** @brief Gets the tetrahedron's volume at rest. */
		float GetRestVolume() const;

		/** @brief Gets the inverse of the rest edge matrix `[b - a, c - a, d - a]`. */
		Math::Matrix3x3 GetInvRestEdges() const;

		/**
		 * @brief Sets the rest shape from the four corners' positions.
		 *
		 * Only the shape matters: any position or rotation of the corners gives the same result.
		 *
		 * @param a The first corner.
		 * @param b The second corner.
		 * @param c The third corner.
		 * @param d The fourth corner.
		 * @pre The corners don't lie on one plane.
		 */
		void SetRestShape(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& d) const;
	};

	/**
	 * @brief Reads and changes a softbody in a world. Get one from PhysicsWorld::GetSoftbodyRef.
	 *
	 * A ref pairs the body's handle with its world. It's cheap to copy and doesn't own the body.
	 * When the body doesn't exist, getters return a default value (0 or `false`) and setters do nothing.
	 * Changing the body wakes it, if needed.
	 * @ingroup Softbodies
	 */
	class QUANTA_API SoftbodyRef
	{
		friend class ParticleRef;

	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;

		Softbody& GetInternalBody() const;

		// False when the call should be ignored: asleep without 'wake'. Otherwise wakes the body if needed.
		bool AcceptsForce(bool wake) const;

	public:
		/** @brief Creates an invalid ref. */
		SoftbodyRef();

		/**
		 * @brief Creates a ref to the softbody. Prefer PhysicsWorld::GetSoftbodyRef.
		 * @param handle The softbody's handle.
		 * @param physicsWorld The world the softbody is in.
		 */
		SoftbodyRef(SoftbodyHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing softbody. */
		bool IsValid() const;

		/** @brief Gets the softbody's handle. */
		const SoftbodyHandle& GetHandle() const;

		/** @brief Gets the damping of the particles' velocity. */
		float GetDamping() const;

		/**
		 * @brief Sets the damping of the particles' velocity.
		 * @param damping The damping. Can't be negative.
		 */
		void SetDamping(float damping) const;

		/** @brief Gets the multiplier on the world's gravity for this body. */
		float GetGravityScale() const;

		/**
		 * @brief Sets the multiplier on the world's gravity for this body.
		 * @param gravityScale The multiplier. 0 turns gravity off, negative values reverse it.
		 */
		void SetGravityScale(float gravityScale) const;

		/** @brief Stops every particle where it is. */
		void StopMotion() const;

		/**
		 * @brief Moves every pinned particle by a rigid transform over the next step.
		 *
		 * Like ParticleRef::MovePinned for each pinned particle. To follow a pose, pass `newPose * oldPose.Inverse()`.
		 *
		 * @param transform The movement, in world space.
		 * @param dt The next step's time step.
		 */
		void MovePinnedParticles(const Math::Pose& transform, float dt) const;

		/**
		 * @brief Moves the given pinned particles by a rigid transform over the next step.
		 *
		 * Like ParticleRef::MovePinned for each particle. To follow a pose, pass `newPose * oldPose.Inverse()`.
		 *
		 * @param particles The particles' indices.
		 * @param transform The movement, in world space.
		 * @param dt The next step's time step.
		 * @pre The particles exist and are pinned.
		 */
		void MovePinnedParticles(Collections::Span<uint32_t> particles, const Math::Pose& transform, float dt) const;

		/** @brief Gets the number of particles. */
		int GetParticleCount() const;

		/** @brief Gets the number of distance constraints. */
		int GetDistanceConstraintCount() const;

		/** @brief Gets the number of tetrahedron volume constraints. */
		int GetTetrahedronVolumeConstraintCount() const;

		/** @brief Gets the number of dihedral bend constraints. */
		int GetDihedralBendConstraintCount() const;

		/** @brief Gets the number of segment bend constraints. */
		int GetSegmentBendConstraintCount() const;

		/** @brief Gets the number of tetrahedron elasticity constraints. */
		int GetTetrahedronElasticityConstraintCount() const;

		// ---- Sleeping ----

		/**
		 * @brief Returns whether the body has been still for its sleep time.
		 *
		 * It falls asleep once every body in its island is a candidate.
		 */
		bool IsSleepCandidate() const;

		/** @brief Returns whether the body is asleep. */
		bool IsSleeping() const;

		/** @brief Wakes the body, and the bodies it touches or is joined to, at the start of the next step. */
		void WakeUp() const;

		/** @brief Gets the speed below which the body may fall asleep. */
		float GetSleepVelocityThreshold() const;

		/**
		 * @brief Sets the speed below which the body may fall asleep.
		 * @param threshold The particles' average speed. Can't be negative.
		 */
		void SetSleepVelocityThreshold(float threshold) const;

		/** @brief Gets how long the body must stay below its sleep speed to become a sleep candidate, in seconds. */
		float GetSleepTime() const;

		/**
		 * @brief Sets how long the body must stay below its sleep speed to become a sleep candidate.
		 * @param sleepTime The time, in seconds. Can't be negative.
		 */
		void SetSleepTime(float sleepTime) const;

		// ---- Particles and constraints ----

		/**
		 * @brief Gets the particles' positions, in world space, in the description's order.
		 * @return The positions, valid until the next step, or until the body is removed, put to sleep or woken.
		 */
		Collections::StridedSpan<Math::Vector3> GetParticlePositions() const;

		/**
		 * @brief Gets a ref to one of the body's particles.
		 * @param index The particle's index.
		 * @pre The index is less than GetParticleCount.
		 */
		ParticleRef GetParticleRef(int index) const;

		/**
		 * @brief Gets a ref to one of the body's distance constraints.
		 * @param index The constraint's index.
		 * @pre The index is less than GetDistanceConstraintCount.
		 */
		DistanceConstraintRef GetDistanceConstraintRef(int index) const;

		/**
		 * @brief Gets a ref to one of the body's tetrahedron volume constraints.
		 * @param index The constraint's index.
		 * @pre The index is less than GetTetrahedronVolumeConstraintCount.
		 */
		TetrahedronVolumeConstraintRef GetTetrahedronVolumeConstraintRef(int index) const;

		/**
		 * @brief Gets a ref to one of the body's dihedral bend constraints.
		 * @param index The constraint's index.
		 * @pre The index is less than GetDihedralBendConstraintCount.
		 */
		DihedralBendConstraintRef GetDihedralBendConstraintRef(int index) const;

		/**
		 * @brief Gets a ref to one of the body's segment bend constraints.
		 * @param index The constraint's index.
		 * @pre The index is less than GetSegmentBendConstraintCount.
		 */
		SegmentBendConstraintRef GetSegmentBendConstraintRef(int index) const;

		/**
		 * @brief Gets a ref to one of the body's tetrahedron elasticity constraints.
		 * @param index The constraint's index.
		 * @pre The index is less than GetTetrahedronElasticityConstraintCount.
		 */
		TetrahedronElasticityConstraintRef GetTetrahedronElasticityConstraintRef(int index) const;

		// ---- Materials ----

		/** @brief Gets the number of materials the body's constraints use. */
		int GetMaterialCount() const;

		/**
		 * @brief Gets one of the body's materials.
		 * @param index The material's index.
		 * @pre The index is less than GetMaterialCount.
		 */
		SoftPhysicsMaterialDescription GetMaterial(int index) const;

		/**
		 * @brief Changes one of the body's materials, and so every constraint that uses it.
		 * @param index The material's index.
		 * @param material The new material.
		 * @pre The index is less than GetMaterialCount, and the material is valid.
		 */
		void SetMaterial(int index, const SoftPhysicsMaterialDescription& material) const;

		// ---- Attachments and geometry ----

		/**
		 * @brief Gets the joints attached to the body.
		 * @return The joints, valid until one is added to or removed from the body.
		 */
		Collections::Span<JointHandle> GetAttachedJoints() const;

		/**
		 * @brief Gets the colliders attached to the body.
		 * @return The colliders, valid until one is added to or removed from the body.
		 */
		Collections::Span<ColliderHandle> GetAttachedColliders() const;

		/** @brief Computes the bounding box around the body's particles, in world space. */
		Math::Bounds ComputeBounds() const;

		// ---- Forces ----

		/**
		 * @brief Applies a force to the whole body during the next step, spread over its particles by mass.
		 *
		 * Forces add up until the step, then are cleared: apply it every step to keep pushing. Pinned particles ignore it.
		 *
		 * @param force The force, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		/** @brief Gets the force applied to the whole body so far for the next step, in world space. */
		Math::Vector3 GetAppliedForce() const;

		/**
		 * @brief Applies an impulse to the whole body, spread over its particles by mass. Changes their velocity at once.
		 * @param impulse The impulse, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyImpulse(const Math::Vector3& impulse, bool wake = true) const;

		/**
		 * @brief Applies a fluid's drag and lift to the body's colliders during the next step.
		 * @param flow The fluid.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;

		// ---- Queries ----

		/**
		 * @brief Finds the particles inside a sphere.
		 * @param shape The sphere.
		 * @param pose The sphere's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices. Not cleared first.
		 * @return The number of particles appended.
		 */
		int QueryParticles(const SphereDescription& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;

		/**
		 * @brief Finds the particles inside a box.
		 * @param shape The box.
		 * @param pose The box's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices. Not cleared first.
		 * @return The number of particles appended.
		 */
		int QueryParticles(const BoxDescription& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;

		/**
		 * @brief Finds the particles inside a capsule.
		 * @param shape The capsule.
		 * @param pose The capsule's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices. Not cleared first.
		 * @return The number of particles appended.
		 */
		int QueryParticles(const CapsuleDescription& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;

		/**
		 * @brief Finds the particles inside a sphere, without allocating.
		 * @param shape The sphere.
		 * @param pose The sphere's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices.
		 * @param capacity The size of `out`. The search stops once it's full.
		 * @return The number of particles written.
		 */
		int QueryParticles(const SphereDescription& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;

		/**
		 * @brief Finds the particles inside a box, without allocating.
		 * @param shape The box.
		 * @param pose The box's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices.
		 * @param capacity The size of `out`. The search stops once it's full.
		 * @return The number of particles written.
		 */
		int QueryParticles(const BoxDescription& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;

		/**
		 * @brief Finds the particles inside a capsule, without allocating.
		 * @param shape The capsule.
		 * @param pose The capsule's pose, in world space.
		 * @param particleRadius The particles' radius. 0 tests their centers.
		 * @param[out] out Receives the particles' indices.
		 * @param capacity The size of `out`. The search stops once it's full.
		 * @return The number of particles written.
		 */
		int QueryParticles(const CapsuleDescription& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;
	};
}
