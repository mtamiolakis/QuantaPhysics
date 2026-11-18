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

namespace Quanta
{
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

	int SoftbodyRef::ParticleCount() const
	{
		return GetInternalBody().ParticleCount();
	}

	int SoftbodyRef::DistanceConstraintCount() const
	{
		return GetInternalBody().DistanceConstraintCount();
	}

	int SoftbodyRef::VolumeConstraintCount() const
	{
		return GetInternalBody().VolumeConstraintCount();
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
		return GetInternalBody().particles.data();
	}

	const Math::Vector3* SoftbodyRef::GetInternalPrevParticlePositions() const
	{
		return GetInternalBody().prevPos.data();
	}

	const DistanceConstraint* SoftbodyRef::GetInternalDistanceConstraints() const
	{
		return GetInternalBody().distanceConstraints.data();
	}

	const VolumeConstraint* SoftbodyRef::GetInternalVolumeConstraints() const
	{
		return GetInternalBody().volumeConstraints.data();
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

	VolumeConstraintRef SoftbodyRef::GetVolumeConstraintRef(int index) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)VolumeConstraintCount()), "Volume constraint index out of range");

		return VolumeConstraintRef(handle, index, physicsWorld);
	}

	int SoftbodyRef::GetMaterialCount() const
	{
		return GetInternalBody().physicsMaterials.size();
	}

	SoftPhysicsMaterialDescription SoftbodyRef::GetMaterial(int index) const
	{
		return GetInternalBody().physicsMaterials[index];
	}

	void SoftbodyRef::SetMaterial(int index, const SoftPhysicsMaterialDescription& material) const
	{
		QT_ASSERT(!IsValid() || Validation::IsIndex(index, (size_t)GetMaterialCount()), "Material index out of range");
		QT_ASSERT(Validation::IsNonNegative(material.distanceConstraintCompliance) && Validation::IsNonNegative(material.volumeConstraintCompliance), "A soft physics material's compliances can't be negative");

		GetInternalBody().physicsMaterials[index] = material;
		GetInternalBody().materialsChanged = true;

		WakeUp();
	}

	const std::vector<JointHandle>& SoftbodyRef::GetAttachedJoints() const
	{
		return GetInternalBody().attachedJoints;
	}

	Math::Bounds SoftbodyRef::ComputeBounds() const
	{
		Softbody& body = GetInternalBody();

		return body.ComputeBounds();
	}

	void SoftbodyRef::ComputeSurfaceTriangles(std::vector<uint32_t>& outTriangles) const
	{
		Utilities::ComputeSurfaceTriangles(GetInternalBody().GetView(), outTriangles);
	}

	void SoftbodyRef::ComputeTriangleParticles(const std::vector<uint32_t>& triangles, std::vector<uint32_t>& outParticles) const
	{
		Utilities::ComputeTriangleParticles(triangles, GetInternalBody().particles.size(), outParticles);
	}

	float SoftbodyRef::ComputeAverageEdgeLength(const std::vector<uint32_t>& triangles) const
	{
		return Utilities::ComputeAverageEdgeLength(GetInternalBody().GetView(), triangles);
	}

	// The particles of the body inside the shape, each grown by the radius.Appends to out, returns how many it added.
	template <typename T>
	static int QueryBodyParticles(const Softbody& body, const T& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out)
	{
		// Cheap rejection: only particles inside the shape's bounds, grown by the radius, can be inside it.
		Math::Bounds bounds = shape.ComputeBounds(pose);
		bounds.min -= particleRadius;
		bounds.max += particleRadius;

		const size_t before = out.size();
		for (uint32_t i = 0; i < (uint32_t)body.particles.size(); i++)
		{
			const Math::Vector3& p = body.particles[i].pos;
			if (!bounds.Contains(p))
				continue;

			if (TestOverlap(shape, pose, p, particleRadius))
				out.push_back(i);
		}

		return (int)(out.size() - before);
	}

	int SoftbodyRef::QueryParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
	}

	int SoftbodyRef::QueryParticles(const Box& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
	}

	int SoftbodyRef::QueryParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, std::vector<uint32_t>& out) const
	{
		return QueryBodyParticles(GetInternalBody(), shape, pose, particleRadius, out);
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
		Softbody& body = GetParticleBody();
		return body.ParticleCount() > index;
	}

	void ParticleRef::SetInvMass(float invMass) const
	{
		QT_ASSERT(IsValid(), "Particle index out of range");
		QT_ASSERT(Validation::IsNonNegative(invMass), "The inverse mass can't be negative (0 pins the particle)");

		GetInternalParticle().invMass = invMass;

		physicsWorld->MarkToWake(handle);
	}

	float ParticleRef::GetInvMass() const
	{
		return GetInternalParticle().invMass;
	}

	// ========= Distance Constraint Ref ===========

	Softbody& DistanceConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	DistanceConstraint& DistanceConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.distanceConstraints[body.distanceConstraintHandleToMaterialIndex[index]];
	}

	DistanceConstraintRef::DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}

	bool DistanceConstraintRef::IsValid() const
	{
		Softbody& body = GetConstraintBody();
		return body.distanceConstraintHandleToMemoryLocation.size() > index;
	}

	int DistanceConstraintRef::GetMaterialIndex() const
	{
		Softbody& body = GetConstraintBody();

		return body.distanceConstraintHandleToMaterialIndex[index];
	}

	void DistanceConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();

		body.distanceConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].distanceConstraintCompliance;

		physicsWorld->MarkToWake(handle);
	}

	int DistanceConstraintRef::GetParticleAIndex() const
	{
		return GetInternalConstraint().a;
	}

	int DistanceConstraintRef::GetParticleBIndex() const
	{
		return GetInternalConstraint().b;
	}

	void DistanceConstraintRef::SetParticleAIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().a = index;
		physicsWorld->MarkToWake(handle);
	}

	void DistanceConstraintRef::SetParticleBIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().b = index;
		physicsWorld->MarkToWake(handle);
	}

	float DistanceConstraintRef::GetRestDistance() const
	{
		return GetInternalConstraint().restDistance;
	}

	void DistanceConstraintRef::SetRestDistance(float restDistance) const
	{
		QT_ASSERT(Validation::IsNonNegative(restDistance), "The rest distance can't be negative");

		GetInternalConstraint().restDistance = restDistance;

		physicsWorld->MarkToWake(handle);
	}

	// ========= Volume Constraint Ref ===========

	Softbody& VolumeConstraintRef::GetConstraintBody() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(handle);
	}

	VolumeConstraint& VolumeConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.volumeConstraints[body.volumeConstraintHandleToMaterialIndex[index]];
	}

	VolumeConstraintRef::VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, PhysicsWorld* physicsWorld)
		: handle(bodyHandle), physicsWorld(physicsWorld), index(constraintIndex)
	{}
	
	bool VolumeConstraintRef::IsValid() const
	{
		Softbody& body = GetConstraintBody();
		return body.volumeConstraintHandleToMemoryLocation.size() > index;
	}
	
	int VolumeConstraintRef::GetMaterialIndex() const
	{
		Softbody& body = GetConstraintBody();

		return body.distanceConstraintHandleToMaterialIndex[index];
	}
	
	void VolumeConstraintRef::SetMaterial(int newMaterialIndex) const
	{
		QT_ASSERT(Validation::IsIndex(newMaterialIndex, GetConstraintBody().physicsMaterials.size()), "Material index out of range");

		Softbody& body = GetConstraintBody();

		body.volumeConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].volumeConstraintCompliance * 36.0f; // The internal compliance is multiplied by 36 to avoid hot divisions later.

		physicsWorld->MarkToWake(handle);
	}

	int VolumeConstraintRef::GetParticleAIndex() const
	{
		return GetInternalConstraint().a;
	}

	int VolumeConstraintRef::GetParticleBIndex() const
	{
		return GetInternalConstraint().b;
	}
	
	int VolumeConstraintRef::GetParticleCIndex() const
	{
		return GetInternalConstraint().c;
	}
	
	int VolumeConstraintRef::GetParticleDIndex() const
	{
		return GetInternalConstraint().d;
	}

	void VolumeConstraintRef::SetParticleAIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().a = index;
		physicsWorld->MarkToWake(handle);
	}

	void VolumeConstraintRef::SetParticleBIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().b = index;
		physicsWorld->MarkToWake(handle);
	}

	void VolumeConstraintRef::SetParticleCIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().c = index;
		physicsWorld->MarkToWake(handle);
	}

	void VolumeConstraintRef::SetParticleDIndex(int index) const
	{
		QT_ASSERT(Validation::IsIndex(index, (size_t)GetConstraintBody().ParticleCount()), "Particle index out of range");

		GetInternalConstraint().d = index;
		physicsWorld->MarkToWake(handle);
	}

	float VolumeConstraintRef::GetRestVolume() const
	{
		return GetInternalConstraint().restVolume6 / 6.0f;
	}

	void VolumeConstraintRef::SetRestVolume(float restVolume) const
	{
		QT_ASSERT(Validation::IsFinite(restVolume), "The rest volume must be finite");

		GetInternalConstraint().restVolume6 = restVolume * 6.0f;

		physicsWorld->MarkToWake(handle);
	}
}