#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/ActivityManager/BodyActivity.h>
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

	struct Sphere;
	struct Box;
	struct Capsule;

	struct JointHandle;

	struct BodyActivity;
	struct FluidFlow;

	class PhysicsWorld;

	class QUANTA_API ParticleRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetParticleBody() const;

		Particle& GetInternalParticle() const;

	public:
		ParticleRef(SoftbodyHandle bodyHandle, int particleIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		bool IsPinned() const;

		// Use 0 for pinning the particle in place.
		void SetInvMass(float invMass) const;

		float GetInvMass() const;

		Math::Vector3 GetPosition() const;

		// Moves the particle at the given 'position'. Queries see the new position after the next step.
		void SetPosition(const Math::Vector3& position) const;

		Math::Vector3 GetVelocity() const;

		void SetVelocity(const Math::Vector3& velocity) const;

		// Only for pinned particles.
		// Sets the velocity that moves the particle to the target over the next step of dt.
		// The velocity is kept afterwards, so call it every step while the particle should follow a path.
		void MovePinned(const Math::Vector3& target, float dt) const;

		// Applies 'force' (N, world space) to this particle for the next step. Ignored if the particle is pinned.
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		// Changes this particle's velocity as if 'impulse' (N·s, world space) was applied. Ignored if the particle is pinned.
		void ApplyImpulse(const Math::Vector3& impulse, bool wake = true) const;
	};

	class QUANTA_API DistanceConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		DistanceConstraint& GetInternalConstraint() const;

	public:
		DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		float GetRestDistance() const;

		void SetRestDistance(float restDistance) const;
	};

	class QUANTA_API TetrahedronVolumeConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		TetrahedronVolumeConstraint& GetInternalConstraint() const;

	public:
		TetrahedronVolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		int GetParticleCIndex() const;

		int GetParticleDIndex() const;

		float GetRestVolume() const;

		void SetRestVolume(float restVolume) const;
	};

	class QUANTA_API DihedralBendConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		DihedralBendConstraint& GetInternalConstraint() const;

	public:
		DihedralBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		int GetParticleCIndex() const;

		int GetParticleDIndex() const;

		float GetRestAngle() const;

		void SetRestAngle(float restAngle) const;
	};

	class QUANTA_API SegmentBendConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		SegmentBendConstraint& GetInternalConstraint() const;

	public:
		SegmentBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		// The middle particle, shared by the two segments.
		int GetParticleBIndex() const;

		int GetParticleCIndex() const;

		// The middle particle's distance from the three particles' centroid at rest: 0 is straight.
		float GetRestHeight() const;

		void SetRestHeight(float restHeight) const;
	};

	class QUANTA_API TetrahedronElasticityConstraintRef
	{
	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;
		int index;

		Softbody& GetConstraintBody() const;

		TetrahedronElasticityConstraint& GetInternalConstraint() const;

	public:
		TetrahedronElasticityConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		int GetParticleCIndex() const;

		int GetParticleDIndex() const;

		float GetRestVolume() const;

		// Inverse of the rest edge matrix [b - a, c - a, d - a].
		Math::Matrix3x3 GetInvRestEdges() const;

		// Sets the rest shape from the corners' rest positions (any rigid placement gives the same shape). Ignored for a flat tetrahedron.
		void SetRestShape(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& d) const;
	};

	class QUANTA_API SoftbodyRef
	{
		friend class ParticleRef;

	private:
		SoftbodyHandle handle;
		PhysicsWorld* physicsWorld;

		Softbody& GetInternalBody() const;

		BodyActivity& GetInternalActivity() const;

		// False when the call should be ignored: asleep without 'wake'. Otherwise wakes the body if needed.
		bool AcceptsForce(bool wake) const;

	public:
		SoftbodyRef();

		SoftbodyRef(SoftbodyHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		const SoftbodyHandle& GetHandle() const;

		float GetDamping() const;

		void SetDamping(float damping) const;

		float GetGravityScale() const;

		void SetGravityScale(float gravityScale) const;
		
		void StopMotion() const;

		// Moves every pinned particle by the given rigid transform over the next step of dt (same as ParticleRef::MovePinned, but acts on all particles).
		// To follow a pose: transform = newPose * oldPose.Inverse().
		void MovePinnedParticles(const Math::Pose& transform, float dt) const;

		// Moves the given pinned particles by the given rigid transform over the next step of dt (same as ParticleRef::MovePinned, but acts on all particles).
		// To follow a pose: transform = newPose * oldPose.Inverse().
		void MovePinnedParticles(Collections::Span<uint32_t> particles, const Math::Pose& transform, float dt) const;

		int ParticleCount() const;

		int DistanceConstraintCount() const;

		int TetrahedronVolumeConstraintCount() const;

		int DihedralBendConstraintCount() const;

		int SegmentBendConstraintCount() const;

		int TetrahedronElasticityConstraintCount() const;

		// --- Sleeping ---

		// Returns true if this body is under the required threshold to sleep.
		bool IsSleepCandidate() const;

		bool IsSleeping() const;

		// Wakes up this body, if asleep, at the next time step.
		void WakeUp() const;

		float GetSleepVelocityThreshold() const;

		void SetSleepVelocityThreshold(float threshold) const;

		// Gets the time this body's particles must be under the threshold in order to become a sleep candidate.
		float GetSleepTime() const;

		// Sets the time this body's particles must be under the threshold in order to become a sleep candidate.
		void SetSleepTime(float sleepTime) const;

		// Used to get the internal particle array (current positions and inverse masses).
		// Particles here may be reordered to increase performance.
		// Use the GetParticleRef(int) function to get a particle
		// based on the initial index of it.
		const Particle* GetInternalParticles() const;

		// Used to get the internal particle positions array.
		// Particles here may be reordered to increase performance.
		// Use the GetParticleRef(int) function to get a particle
		// based on the initial index of it.
		const Math::Vector3* GetInternalPrevParticlePositions() const;

		// Used to get the internal distance constraint array.
		// Distance Constraints here may be reordered to increase performance.
		// Use the GetDistanceConstraintRef(int) function to get a distance constraint
		// based on the initial index of it.
		const DistanceConstraint* GetInternalDistanceConstraints() const;

		// Used to get the internal volume constraint array.
		// Volume Constraints here may be reordered to increase performance.
		// Use the GetTetrahedronVolumeConstraintRef(int) function to get a volume constraint
		// based on the initial index of it.
		const TetrahedronVolumeConstraint* GetInternalTetrahedronVolumeConstraints() const;

		/// <summary>
		/// Gets a reference to a particle.
		/// </summary>
		/// <param name="index">The volume constraint index.</param>
		/// <returns>The reference to the volume constraint.</returns>
		ParticleRef GetParticleRef(int index) const;

		/// <summary>
		/// Gets a reference to a distance constraint.
		/// </summary>
		/// <param name="index">The distance constraint index.</param>
		/// <returns>The reference to the distance constraint.</returns>
		DistanceConstraintRef GetDistanceConstraintRef(int index) const;

		/// <summary>
		/// Gets a reference to a volume constraint.
		/// </summary>
		/// <param name="index">The volume constraint index.</param>
		/// <returns>The reference to the volume constraint.</returns>
		TetrahedronVolumeConstraintRef GetTetrahedronVolumeConstraintRef(int index) const;

		/// <summary>
		/// Gets a reference to a dihedral bend constraint.
		/// </summary>
		/// <param name="index">The dihedral bend constraint index.</param>
		/// <returns>The reference to the dihedral bend constraint.</returns>
		DihedralBendConstraintRef GetDihedralBendConstraintRef(int index) const;

		/// <summary>
		/// Gets a reference to a segment bend constraint.
		/// </summary>
		/// <param name="index">The segment bend constraint index.</param>
		/// <returns>The reference to the segment bend constraint.</returns>
		SegmentBendConstraintRef GetSegmentBendConstraintRef(int index) const;

		/// <summary>
		/// Gets a reference to a tetrahedron elasticity constraint.
		/// </summary>
		/// <param name="index">The tetrahedron elasticity constraint index.</param>
		/// <returns>The reference to the tetrahedron elasticity constraint.</returns>
		TetrahedronElasticityConstraintRef GetTetrahedronElasticityConstraintRef(int index) const;

		/// <summary>
		/// Gets the number of materials this body has.
		/// </summary>
		/// <returns>The number of materials.</returns>
		int GetMaterialCount() const;

		/// <summary>
		/// Gets the physics material with the given index.
		/// </summary>
		/// <param name="index">The material index.</param>
		/// <returns>The material description.</returns>
		SoftPhysicsMaterialDescription GetMaterial(int index) const;

		/// <summary>
		/// Sets the physics material with the given index.
		/// </summary>
		/// <param name="index">The material index.</param>
		/// <param name="material">The new material description.</param>
		void SetMaterial(int index, const SoftPhysicsMaterialDescription& material) const;
	
		// The joints attached to the body: empty if the reference is invalid.
		// Valid until a joint is added to or removed from the body.
		Collections::Span<JointHandle> GetAttachedJoints() const;

		// The colliders attached to the body: empty if the reference is invalid.
		// Valid until a collider is added to or removed from the body.
		Collections::Span<ColliderHandle> GetAttachedColliders() const;

		/// <summary>
		/// Computes the body's bounds.
		/// </summary>
		/// <returns>The bounds.</returns>
		Math::Bounds ComputeBounds() const;

		/// <summary>
		/// Computes the body's surface triangles: the tetrahedron faces that aren't shared with another tetrahedron.
		/// Wound outwards: (b - a) x (c - a) points out of the body.
		/// </summary>
		/// <param name="outTriangles">Receives 3 particle indices per triangle. It is not cleared first.</param>
		void ComputeSurfaceTriangles(std::vector<uint32_t>& outTriangles) const;

		/// <summary>
		/// Computes the particles the given triangles use, each once, in index order.
		/// </summary>
		/// <param name="triangles">3 particle indices per triangle, e.g. from ComputeSurfaceTriangles.</param>
		/// <param name="outParticles">Receives the particle indices. It is not cleared first.</param>
		void ComputeTriangleParticles(const std::vector<uint32_t>& triangles, std::vector<uint32_t>& outParticles) const;

		/// <summary>
		/// Computes the average edge length of the given triangles, at the particles' current positions.
		/// </summary>
		/// <param name="triangles">3 particle indices per triangle, e.g. from ComputeSurfaceTriangles.</param>
		float ComputeAverageEdgeLength(const std::vector<uint32_t>& triangles) const;

		// --- Forces ---

		// Applies 'force' (N, world space) to the whole body for the next step, spread over its particles by mass.
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		// The force applied to the whole body so far for the next step.
		Math::Vector3 GetAppliedForce() const;

		// Changes the whole body's velocity as if 'impulse' (N·s, world space) was applied, spread over its particles by mass.
		void ApplyImpulse(const Math::Vector3& impulse, bool wake = true) const;

		// Applies the fluid's drag and lift to this body's colliders for the next step.
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;

		// --- Queries ---

		// Appends the indices of the particles inside the shape, each grown by 'particleRadius'.
		// Returns the number added.
		int QueryParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;
		int QueryParticles(const Box& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;
		int QueryParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const;

		// Writes up to 'capacity' indices of the particles inside the shape, each grown by 'particleRadius'.
		// Returns the number written.
		int QueryParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;
		int QueryParticles(const Box& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;
		int QueryParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, int capacity) const;
	};
}