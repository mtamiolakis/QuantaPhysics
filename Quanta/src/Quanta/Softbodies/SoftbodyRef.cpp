#include "qtpch.h"

#include "SoftbodyRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>

#include <Quanta//Softbodies/Softbody.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/JointHandle.h>

#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>

#include <Quanta/Collisions/Overlap/Overlap.h>

#include <Quanta/Utilities/SoftbodyUtilities.h>
#include <Quanta/Forces/FluidForce.h>

namespace Quanta
{
	namespace
	{
		// False when the call should be ignored: asleep without 'wake'. Otherwise wakes the body if needed.
		bool AcceptsForce(PhysicsWorld& world, SoftbodyHandle handle, bool wake)
		{
			if (world.softbodies.IsSoftbodySleeping(handle))
			{
				if (!wake)
					return false;
				world.MarkToWake(handle);
			}
			return true;
		}
	}

	// ========= Softbody Ref ===========

	SoftbodyRef::SoftbodyRef()
		: handle(0), physicsWorld(nullptr)
	{}

	SoftbodyRef::SoftbodyRef(SoftbodyHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	Softbody& SoftbodyRef::GetInternalBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	BodyActivity& SoftbodyRef::GetInternalActivity() const
	{
		return physicsWorld->softbodies.GetInternalActivity(handle);
	}

	const SoftbodyHandle& Quanta::SoftbodyRef::GetHandle() const
	{
		return handle;
	}

	bool SoftbodyRef::IsValid() const
	{
		return physicsWorld!= nullptr && physicsWorld->softbodies.SoftbodyExists(handle);
	}

	float SoftbodyRef::GetDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalBody().particleDamping;
	}

	void SoftbodyRef::SetDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The particle damping can't be negative");

		if (!IsValid())
			return;

		GetInternalBody().particleDamping = damping;
	}

	float SoftbodyRef::GetGravityScale() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalBody().gravityScale;
	}

	void SoftbodyRef::SetGravityScale(float gravityScale) const
	{
		QT_ASSERT(Validation::IsFinite(gravityScale), "The gravity scale must be finite");

		if (!IsValid())
			return;

		GetInternalBody().gravityScale = gravityScale;

		WakeUp();
	}

	void SoftbodyRef::StopMotion() const
	{
		if (!IsValid())
			return;

		GetInternalBody().StopMotion();
	}

	void SoftbodyRef::MovePinnedParticles(const Math::Pose& transform, const float dt) const
	{
		QT_ASSERT(Validation::IsValidPose(transform), "The transform must be finite, with a non-zero rotation");
		QT_ASSERT(dt > 0.0f, "The time step must be positive");

		if (!IsValid() || dt <= 0.0f)
			return;

		Softbody& body = GetInternalBody();
		const float invDt = 1.0f / dt;
		bool any = false;

		for (size_t p = 0; p < body.particles.size(); p++)
		{
			if (body.particles[p].invMass != 0.0f)
				continue;

			const Math::Vector3& pos = body.particles[p].pos;
			body.vel[p] = (transform.LocalToWorld(pos) - pos) * invDt;
			any = true;
		}

		if (!any)
			return;

		body.collidersDirty = true;
		physicsWorld->MarkToWake(handle);
	}

	void SoftbodyRef::MovePinnedParticles(Collections::Span<uint32_t> particles, const Math::Pose& transform, const float dt) const
	{
		QT_ASSERT(Validation::IsValidPose(transform), "The transform must be finite, with a non-zero rotation");
		QT_ASSERT(dt > 0.0f, "The time step must be positive");

		if (!IsValid() || dt <= 0.0f)
			return;

		Softbody& body = GetInternalBody();
		const float invDt = 1.0f / dt;

		for (const uint32_t p : particles)
		{
			QT_ASSERT(p < body.particles.size(), "Moving a particle that doesn't exist");
			QT_ASSERT(p >= body.particles.size() || body.particles[p].invMass == 0.0f, "MovePinnedParticles needs pinned particles");

			if (p >= body.particles.size() || body.particles[p].invMass != 0.0f)
				continue;

			const Math::Vector3& pos = body.particles[p].pos;
			body.vel[p] = (transform.LocalToWorld(pos) - pos) * invDt;
		}

		body.collidersDirty = true;
		physicsWorld->MarkToWake(handle);
	}

	int SoftbodyRef::ParticleCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().ParticleCount();
	}

	int SoftbodyRef::DistanceConstraintCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().DistanceConstraintCount();
	}

	int SoftbodyRef::TetrahedronVolumeConstraintCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().TetrahedronVolumeConstraintCount();
	}

	int SoftbodyRef::DihedralBendConstraintCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().DihedralBendConstraintCount();
	}

	int SoftbodyRef::SegmentBendConstraintCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().SegmentBendConstraintCount();
	}

	int SoftbodyRef::TetrahedronElasticityConstraintCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().TetrahedronElasticityConstraintCount();
	}

	// --- Sleeping ---

	bool SoftbodyRef::IsSleepCandidate() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->IsSleepCandidate(handle);
	}

	bool SoftbodyRef::IsSleeping() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->IsSleeping(handle);
	}

	void SoftbodyRef::WakeUp() const
	{
		if (!IsValid())
			return;

		physicsWorld->MarkToWake(handle);
	}

	float SoftbodyRef::GetSleepVelocityThreshold() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalActivity().sleepVelocityThreshold;
	}

	void SoftbodyRef::SetSleepVelocityThreshold(float threshold) const
	{
		QT_ASSERT(Validation::IsNonNegative(threshold), "The sleep velocity threshold can't be negative");

		if (!IsValid())
			return;

		GetInternalActivity().sleepVelocityThreshold = threshold;

		WakeUp();
	}

	float SoftbodyRef::GetSleepTime() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalActivity().sleepTime;
	}

	void SoftbodyRef::SetSleepTime(float sleepTime) const
	{
		QT_ASSERT(Validation::IsNonNegative(sleepTime), "The sleep time can't be negative");

		if (!IsValid())
			return;

		GetInternalActivity().sleepTime = sleepTime;

		WakeUp();
	}

	const Particle* SoftbodyRef::GetInternalParticles() const
	{
		if (!IsValid())
			return nullptr;

		return GetInternalBody().particles.data();
	}

	const Math::Vector3* SoftbodyRef::GetInternalPrevParticlePositions() const
	{
		if (!IsValid())
			return nullptr;

		return GetInternalBody().prevPos.data();
	}

	const DistanceConstraint* SoftbodyRef::GetInternalDistanceConstraints() const
	{
		if (!IsValid())
			return nullptr;

		return GetInternalBody().distanceConstraints.data();
	}

	const TetrahedronVolumeConstraint* SoftbodyRef::GetInternalTetrahedronVolumeConstraints() const
	{
		if (!IsValid())
			return nullptr;

		return GetInternalBody().tetrahedronVolumeConstraints.data();
	}

	ParticleRef SoftbodyRef::GetParticleRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)ParticleCount()), "Particle index out of range");

		return ParticleRef(handle, index, physicsWorld);
	}

	DistanceConstraintRef SoftbodyRef::GetDistanceConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)DistanceConstraintCount()), "Distance constraint index out of range");

		return DistanceConstraintRef(handle, index, physicsWorld);
	}

	TetrahedronVolumeConstraintRef SoftbodyRef::GetTetrahedronVolumeConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)TetrahedronVolumeConstraintCount()), "Tetrahedron volume constraint index out of range");

		return TetrahedronVolumeConstraintRef(handle, index, physicsWorld);
	}

	DihedralBendConstraintRef SoftbodyRef::GetDihedralBendConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)DihedralBendConstraintCount()), "Dihedral bend constraint index out of range");

		return DihedralBendConstraintRef(handle, index, physicsWorld);
	}

	SegmentBendConstraintRef SoftbodyRef::GetSegmentBendConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)SegmentBendConstraintCount()), "Segment bend constraint index out of range");

		return SegmentBendConstraintRef(handle, index, physicsWorld);
	}

	TetrahedronElasticityConstraintRef SoftbodyRef::GetTetrahedronElasticityConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)TetrahedronElasticityConstraintCount()), "Tetrahedron elasticity constraint index out of range");

		return TetrahedronElasticityConstraintRef(handle, index, physicsWorld);
	}

	int SoftbodyRef::GetMaterialCount() const
	{
		if (!IsValid())
			return 0;

		return GetInternalBody().physicsMaterials.size();
	}

	SoftPhysicsMaterialDescription SoftbodyRef::GetMaterial(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)GetMaterialCount()), "Material index out of range");

		if (!IsValid() || !Validation::IsIndex(index, (size_t)GetMaterialCount()))
			return SoftPhysicsMaterialDescription::Default();

		return GetInternalBody().physicsMaterials[index];
	}

	void SoftbodyRef::SetMaterial(int index, const SoftPhysicsMaterialDescription& material) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)GetMaterialCount()), "Material index out of range");
		QT_ASSERT(Validation::IsNonNegative(material.distanceConstraintCompliance) && Validation::IsNonNegative(material.tetrahedronVolumeConstraintCompliance)
			&& Validation::IsNonNegative(material.dihedralBendConstraintCompliance) && Validation::IsNonNegative(material.segmentBendConstraintCompliance),
			"A soft physics material's compliances can't be negative");
		QT_ASSERT(material.tetrahedronElasticityYoungModulus > 0.0f && material.tetrahedronElasticityPoissonRatio > 0.0f && material.tetrahedronElasticityPoissonRatio < 0.5f
			&& Validation::IsNonNegative(material.tetrahedronElasticityHydrostaticDamping) && Validation::IsNonNegative(material.tetrahedronElasticityDeviatoricDamping),
			"A soft physics material's tetrahedron elasticity needs a positive Young's modulus, a Poisson ratio in (0, 0.5) and damping that isn't negative");

		if (!IsValid() || !Validation::IsIndex(index, (size_t)GetMaterialCount()))
			return;

		GetInternalBody().physicsMaterials[index] = material;
		GetInternalBody().materialsChanged = true;

		WakeUp();
	}

	Collections::Span<JointHandle> SoftbodyRef::GetAttachedJoints() const
	{
		if (!IsValid())
			return {};

		return physicsWorld->softbodies.GetAttachedJoints(handle);
	}

	Collections::Span<ColliderHandle> SoftbodyRef::GetAttachedColliders() const
	{
		if (!IsValid())
			return {};

		return physicsWorld->softbodies.GetAttachedColliders(handle);
	}

	Math::Bounds SoftbodyRef::ComputeBounds() const
	{
		if (!IsValid())
			return Math::Bounds();

		Softbody& body = GetInternalBody();

		return body.ComputeBounds();
	}

	void SoftbodyRef::ComputeSurfaceTriangles(std::vector<uint32_t>& outTriangles) const
	{
		if (!IsValid())
			return;

		Utilities::ComputeSurfaceTriangles(GetInternalBody().GetView(), outTriangles);
	}

	void SoftbodyRef::ComputeTriangleParticles(const std::vector<uint32_t>& triangles, std::vector<uint32_t>& outParticles) const
	{
		if (!IsValid())
			return;

		Utilities::ComputeTriangleParticles(triangles, GetInternalBody().particles.size(), outParticles);
	}

	float SoftbodyRef::ComputeAverageEdgeLength(const std::vector<uint32_t>& triangles) const
	{
		if (!IsValid())
			return 0.0f;

		return Utilities::ComputeAverageEdgeLength(GetInternalBody().GetView(), triangles);
	}

	// --- Forces ---

	void SoftbodyRef::ApplyForce(const Math::Vector3& force, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(force), "The force must be finite");

		if (!IsValid() || !AcceptsForce(*physicsWorld, handle, wake))
			return;

		Softbody& body = GetInternalBody();
		const float mass = body.ComputeFreeMass();
		if (mass <= 0.0f)
			return;

		body.appliedForce += force;
		body.appliedAcceleration += (1.0f / mass) * force;
	}

	Math::Vector3 SoftbodyRef::GetAppliedForce() const
	{
		return IsValid() ? GetInternalBody().appliedForce : Math::Vector3::Zero();
	}

	void SoftbodyRef::ApplyImpulse(const Math::Vector3& impulse, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(impulse), "The impulse must be finite");

		if (!IsValid() || !AcceptsForce(*physicsWorld, handle, wake))
			return;

		Softbody& body = GetInternalBody();
		const float mass = body.ComputeFreeMass();
		if (mass <= 0.0f)
			return;

		const Math::Vector3 deltaVelocity = (1.0f / mass) * impulse;
		for (size_t p = 0; p < body.particles.size(); p++)
			if (body.particles[p].invMass > 0.0f)
				body.vel[p] += deltaVelocity;

		body.collidersDirty = true;
	}

	void SoftbodyRef::ApplyFluidForce(const FluidFlow& flow, bool wake) const
	{
		if (!IsValid())
			return;

		for (const ColliderHandle collider : GetInternalBody().attachedColliders)
			Quanta::ApplyFluidForce(*physicsWorld, collider, flow, wake);
	}

	// Calls onHit(index) for each particle of the body inside the shape, grown by the radius, while it returns true.
	template <typename T, typename F>
	static void VisitBodyParticles(const Softbody& body, const T& shape, const Math::Pose& pose, float particleRadius, F&& onHit)
	{
		// Cheap rejection: only particles inside the shape's bounds, grown by the radius, can be inside it.
		Math::Bounds bounds = shape.ComputeBounds(pose);
		bounds.min -= particleRadius;
		bounds.max += particleRadius;

		for (uint32_t i = 0; i < (uint32_t)body.particles.size(); i++)
		{
			const Math::Vector3& p = body.particles[i].pos;
			if (!bounds.Contains(p))
				continue;

			if (TestOverlap(shape, pose, p, particleRadius) && !onHit(i))
				return;
		}
	}

	// Appends the particles inside the shape. Returns how many it added.
	template <typename T>
	static int QueryBodyParticles(const Softbody& body, const T& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out)
	{
		const size_t before = out.size();
		VisitBodyParticles(body, shape, pose, particleRadius, [&](const uint32_t i)
			{
				out.push_back(i);
				return true;
			});
		return (int)(out.size() - before);
	}

	// Writes up to 'capacity' particles inside the shape, stopping once full. Returns how many it wrote.
	template <typename T>
	static int QueryBodyParticles(const Softbody& body, const T& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, const int capacity)
	{
		QT_ASSERT(capacity >= 0 && (out != nullptr || capacity == 0), "QueryParticles needs a buffer for 'capacity' particles");

		if (capacity <= 0)
			return 0;

		int count = 0;
		VisitBodyParticles(body, shape, pose, particleRadius, [&](const uint32_t i)
			{
				out[count++] = i;
				return count < capacity;
			});
		return count;
	}

	int SoftbodyRef::QueryParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
	}

	int SoftbodyRef::QueryParticles(const Box& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
	}

	int SoftbodyRef::QueryParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
	}

	int SoftbodyRef::QueryParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, const int capacity) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out, capacity);
	}

	int SoftbodyRef::QueryParticles(const Box& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, const int capacity) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out, capacity);
	}

	int SoftbodyRef::QueryParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, uint32_t* out, const int capacity) const
	{
		if (!IsValid())
			return 0;

		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out, capacity);
	}

	// ========= Particle Ref ===========

	Softbody& ParticleRef::GetParticleBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	Particle& ParticleRef::GetInternalParticle() const
	{
		Softbody& body = GetParticleBody();
		return body.particles[index];
	}

	ParticleRef::ParticleRef(SoftbodyHandle bodyHandle, int particleIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(particleIndex)
	{}

	bool ParticleRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && index < GetParticleBody().ParticleCount();
	}

	bool ParticleRef::IsPinned() const
	{
		return IsValid() && GetInternalParticle().invMass == 0.0f;
	}

	void ParticleRef::SetInvMass(float invMass) const
	{
		QT_ASSERT(Validation::IsNonNegative(invMass), "The inverse mass can't be negative (0 pins the particle)");

		if (!IsValid())
			return;

		// A newly pinned particle stops where it is.
		Softbody& body = GetParticleBody();
		if (invMass == 0.0f)
			body.vel[index] = Math::Vector3::Zero();

		body.particles[index].invMass = invMass;

		physicsWorld->MarkToWake(handle);
	}

	float ParticleRef::GetInvMass() const
	{
		return IsValid() ? GetInternalParticle().invMass : 0.0f;
	}

	Math::Vector3 ParticleRef::GetPosition() const
	{
		return IsValid() ? GetInternalParticle().pos : Math::Vector3::Zero();
	}

	void ParticleRef::SetPosition(const Math::Vector3& position) const
	{
		QT_ASSERT(Validation::IsFinite(position), "The position must be finite");

		if (!IsValid())
			return;

		// The previous position moves too, so no velocity is derived from the pos delta
		Softbody& body = GetParticleBody();
		body.particles[index].pos = position;
		body.prevPos[index] = position;
		body.collidersDirty = true;

		physicsWorld->MarkToWake(handle);
	}

	Math::Vector3 ParticleRef::GetVelocity() const
	{
		return IsValid() ? GetParticleBody().vel[index] : Math::Vector3::Zero();
	}

	void ParticleRef::SetVelocity(const Math::Vector3& velocity) const
	{
		QT_ASSERT(Validation::IsFinite(velocity), "The velocity must be finite");

		if (!IsValid())
			return;

		Softbody& body = GetParticleBody();
		body.vel[index] = velocity;
		body.collidersDirty = true;

		physicsWorld->MarkToWake(handle);
	}

	void ParticleRef::MovePinned(const Math::Vector3& target, const float dt) const
	{
		QT_ASSERT(Validation::IsFinite(target), "The target must be finite");
		QT_ASSERT(dt > 0.0f, "The time step must be positive");
		QT_ASSERT(!IsValid() || IsPinned(), "MovePinned needs a pinned particle");

		if (!IsValid() || !IsPinned() || dt <= 0.0f)
			return;

		Softbody& body = GetParticleBody();
		body.vel[index] = (target - body.particles[index].pos) * (1.0f / dt);
		body.collidersDirty = true;

		physicsWorld->MarkToWake(handle);
	}

	void ParticleRef::ApplyForce(const Math::Vector3& force, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(force), "The force must be finite");

		if (!IsValid() || GetInternalParticle().invMass == 0.0f || !AcceptsForce(*physicsWorld, handle, wake))
			return;

		GetParticleBody().AddParticleForce(index, force);
	}

	void ParticleRef::ApplyImpulse(const Math::Vector3& impulse, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(impulse), "The impulse must be finite");

		if (!IsValid() || GetInternalParticle().invMass == 0.0f || !AcceptsForce(*physicsWorld, handle, wake))
			return;

		Softbody& body = GetParticleBody();
		body.vel[index] += GetInternalParticle().invMass * impulse;
		body.collidersDirty = true;
	}

	// ========= Distance Constraint Ref ===========

	Softbody& DistanceConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	DistanceConstraint& DistanceConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.distanceConstraints[body.distanceConstraintHandleToIndex[index]];
	}

	DistanceConstraintRef::DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}

	bool DistanceConstraintRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && (size_t)index < GetConstraintBody().distanceConstraintHandleToIndex.size();
	}

	int DistanceConstraintRef::GetMaterialIndex() const
	{
		if (!IsValid())
			return -1;

		Softbody& body = GetConstraintBody();

		return body.distanceConstraintHandleToMaterialIndex[index];
	}

	void DistanceConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();
		if (!Validation::IsIndex(newMaterialIndex, body.physicsMaterials.size()))
			return;

		body.distanceConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].distanceConstraintCompliance;
		physicsWorld->solver.UpdateDistanceConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	int DistanceConstraintRef::GetParticleAIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().a : -1;
	}

	int DistanceConstraintRef::GetParticleBIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().b : -1;
	}

	float DistanceConstraintRef::GetRestDistance() const
	{
		return IsValid() ? GetInternalConstraint().restDistance : 0.0f;
	}

	void DistanceConstraintRef::SetRestDistance(float restDistance) const
	{
		QT_ASSERT(Validation::IsNonNegative(restDistance), "The rest distance can't be negative");

		if (!IsValid())
			return;

		GetInternalConstraint().restDistance = restDistance;
		physicsWorld->solver.UpdateDistanceConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	// ========= Volume Constraint Ref ===========

	Softbody& TetrahedronVolumeConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	TetrahedronVolumeConstraint& TetrahedronVolumeConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.tetrahedronVolumeConstraints[body.tetrahedronVolumeConstraintHandleToIndex[index]];
	}

	TetrahedronVolumeConstraintRef::TetrahedronVolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}
	
	bool TetrahedronVolumeConstraintRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && (size_t)index < GetConstraintBody().tetrahedronVolumeConstraintHandleToIndex.size();
	}

	int TetrahedronVolumeConstraintRef::GetMaterialIndex() const
	{
		if (!IsValid())
			return -1;

		Softbody& body = GetConstraintBody();

		return body.tetrahedronVolumeConstraintHandleToMaterialIndex[index];
	}

	void TetrahedronVolumeConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();
		if (!Validation::IsIndex(newMaterialIndex, body.physicsMaterials.size()))
			return;

		body.tetrahedronVolumeConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].tetrahedronVolumeConstraintCompliance * 36.0f; // The internal compliance is multiplied by 36 to match the volume * 6 constraint.
		physicsWorld->solver.UpdateTetrahedronVolumeConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	int TetrahedronVolumeConstraintRef::GetParticleAIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().a : -1;
	}

	int TetrahedronVolumeConstraintRef::GetParticleBIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().b : -1;
	}

	int TetrahedronVolumeConstraintRef::GetParticleCIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().c : -1;
	}

	int TetrahedronVolumeConstraintRef::GetParticleDIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().d : -1;
	}

	float TetrahedronVolumeConstraintRef::GetRestVolume() const
	{
		return IsValid() ? GetInternalConstraint().restVolume6 / 6.0f : 0.0f;
	}

	void TetrahedronVolumeConstraintRef::SetRestVolume(float restVolume) const
	{
		QT_ASSERT(Validation::IsFinite(restVolume), "The rest volume must be finite");

		if (!IsValid())
			return;

		GetInternalConstraint().restVolume6 = restVolume * 6.0f;
		physicsWorld->solver.UpdateTetrahedronVolumeConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	// ========= Dihedral Bend Constraint Ref ===========

	Softbody& DihedralBendConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	DihedralBendConstraint& DihedralBendConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.dihedralConstraints[body.dihedralConstraintHandleToIndex[index]];
	}

	DihedralBendConstraintRef::DihedralBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}

	bool DihedralBendConstraintRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && (size_t)index < GetConstraintBody().dihedralConstraintHandleToIndex.size();
	}

	int DihedralBendConstraintRef::GetMaterialIndex() const
	{
		if (!IsValid())
			return -1;

		Softbody& body = GetConstraintBody();

		return body.dihedralConstraintHandleToMaterialIndex[index];
	}

	void DihedralBendConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();
		if (!Validation::IsIndex(newMaterialIndex, body.physicsMaterials.size()))
			return;

		body.dihedralConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].dihedralBendConstraintCompliance;
		physicsWorld->solver.UpdateDihedralBendConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	int DihedralBendConstraintRef::GetParticleAIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().a : -1;
	}

	int DihedralBendConstraintRef::GetParticleBIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().b : -1;
	}

	int DihedralBendConstraintRef::GetParticleCIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().c : -1;
	}

	int DihedralBendConstraintRef::GetParticleDIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().d : -1;
	}

	float DihedralBendConstraintRef::GetRestAngle() const
	{
		return IsValid() ? GetInternalConstraint().restAngle : 0.0f;
	}

	void DihedralBendConstraintRef::SetRestAngle(float restAngle) const
	{
		QT_ASSERT(Validation::IsFinite(restAngle) && std::abs(restAngle) <= Math::kPi + 1e-4f, "The rest angle must be in [-pi, pi]");

		if (!IsValid())
			return;

		GetInternalConstraint().restAngle = restAngle;
		physicsWorld->solver.UpdateDihedralBendConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	// ========= Segment Bend Constraint Ref ===========

	Softbody& SegmentBendConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	SegmentBendConstraint& SegmentBendConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.segmentBendConstraints[body.segmentBendConstraintHandleToIndex[index]];
	}

	SegmentBendConstraintRef::SegmentBendConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}

	bool SegmentBendConstraintRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && (size_t)index < GetConstraintBody().segmentBendConstraintHandleToIndex.size();
	}

	int SegmentBendConstraintRef::GetMaterialIndex() const
	{
		if (!IsValid())
			return -1;

		return (int)GetConstraintBody().segmentBendConstraintHandleToMaterialIndex[index];
	}

	void SegmentBendConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();
		if (!Validation::IsIndex(newMaterialIndex, body.physicsMaterials.size()))
			return;

		body.segmentBendConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].segmentBendConstraintCompliance;
		physicsWorld->solver.UpdateSegmentBendConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	int SegmentBendConstraintRef::GetParticleAIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().a : -1;
	}

	int SegmentBendConstraintRef::GetParticleBIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().b : -1;
	}

	int SegmentBendConstraintRef::GetParticleCIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().c : -1;
	}

	float SegmentBendConstraintRef::GetRestHeight() const
	{
		return IsValid() ? GetInternalConstraint().restHeight : 0.0f;
	}

	void SegmentBendConstraintRef::SetRestHeight(float restHeight) const
	{
		QT_ASSERT(Validation::IsFinite(restHeight) && Validation::IsNonNegative(restHeight), "The rest height must be finite and not negative");

		if (!IsValid())
			return;

		GetInternalConstraint().restHeight = restHeight;
		physicsWorld->solver.UpdateSegmentBendConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	// ========= Tetrahedron Elasticity Constraint Ref ===========

	Softbody& TetrahedronElasticityConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	TetrahedronElasticityConstraint& TetrahedronElasticityConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.tetrahedronElasticityConstraints[body.tetrahedronElasticityConstraintHandleToIndex[index]];
	}

	TetrahedronElasticityConstraintRef::TetrahedronElasticityConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}

	bool TetrahedronElasticityConstraintRef::IsValid() const
	{
		if (physicsWorld == nullptr || !physicsWorld->softbodies.SoftbodyExists(handle))
			return false;

		return index >= 0 && (size_t)index < GetConstraintBody().tetrahedronElasticityConstraintHandleToIndex.size();
	}

	int TetrahedronElasticityConstraintRef::GetMaterialIndex() const
	{
		if (!IsValid())
			return -1;

		return (int)GetConstraintBody().tetrahedronElasticityConstraintHandleToMaterialIndex[index];
	}

	void TetrahedronElasticityConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();
		if (!Validation::IsIndex(newMaterialIndex, body.physicsMaterials.size()))
			return;

		body.tetrahedronElasticityConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		Softbody::ApplyTetrahedronElasticityMaterial(GetInternalConstraint(), body.physicsMaterials[newMaterialIndex]);
		physicsWorld->solver.UpdateTetrahedronElasticityConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}

	int TetrahedronElasticityConstraintRef::GetParticleAIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().a : -1;
	}

	int TetrahedronElasticityConstraintRef::GetParticleBIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().b : -1;
	}

	int TetrahedronElasticityConstraintRef::GetParticleCIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().c : -1;
	}

	int TetrahedronElasticityConstraintRef::GetParticleDIndex() const
	{
		return IsValid() ? (int)GetInternalConstraint().d : -1;
	}

	float TetrahedronElasticityConstraintRef::GetRestVolume() const
	{
		return IsValid() ? GetInternalConstraint().restVolume : 0.0f;
	}

	Math::Matrix3x3 TetrahedronElasticityConstraintRef::GetInvRestEdges() const
	{
		return IsValid() ? GetInternalConstraint().invRestEdges : Math::Matrix3x3::Identity();
	}

	void TetrahedronElasticityConstraintRef::SetRestShape(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& d) const
	{
		QT_ASSERT(Validation::IsFinite(a) && Validation::IsFinite(b) && Validation::IsFinite(c) && Validation::IsFinite(d), "The rest positions must be finite");

		if (!IsValid())
			return;

		const TetrahedronElasticityConstraintDescription rest = TetrahedronElasticityConstraintDescription::FromRestPositions(0, 1, 2, 3, a, b, c, d);

		QT_ASSERT(rest.restVolume > 0.0f, "The rest shape is flat");
		if (!(rest.restVolume > 0.0f))
			return;

		Softbody& body = GetConstraintBody();
		TetrahedronElasticityConstraint& constraint = GetInternalConstraint();

		constraint.invRestEdges = rest.invRestEdges;
		constraint.restVolume = rest.restVolume;

		// The compliances depend on the rest volume.
		Softbody::ApplyTetrahedronElasticityMaterial(constraint, body.physicsMaterials[body.tetrahedronElasticityConstraintHandleToMaterialIndex[index]]);
		physicsWorld->solver.UpdateTetrahedronElasticityConstraint(handle, index);

		physicsWorld->MarkToWake(handle);
	}
}