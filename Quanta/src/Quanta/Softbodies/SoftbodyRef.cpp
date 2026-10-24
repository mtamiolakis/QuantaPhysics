#include "qtpch.h"

#include "SoftbodyRef.h"

#include <Quanta/Softbodies/SoftbodyCollection.h>

#include <Quanta//Softbodies/Softbody.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/JointHandle.h>

#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>

namespace Quanta
{
	// ========= Softbody Ref ===========

	SoftbodyRef::SoftbodyRef()
		: handle(0), collection()
	{}

	SoftbodyRef::SoftbodyRef(SoftbodyHandle handle, SoftbodyCollection& collection)
		: handle(handle), collection(&collection)
	{
	}

	Softbody& SoftbodyRef::GetInternalBody() const
	{
		const SoftbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}

	const SoftbodyMemoryLocation& SoftbodyRef::GetMemoryLocation() const
	{
		return collection->handleToMemoryLocation[handle];
	}

	const SoftbodyHandle& Quanta::SoftbodyRef::GetHandle() const
	{
		return handle;
	}

	bool SoftbodyRef::IsValid() const
	{
		return collection!= nullptr && collection->SoftbodyExists(handle);
	}

	int SoftbodyRef::ParticleCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].ParticleCount();
	}

	int SoftbodyRef::DistanceConstraintCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].DistanceConstraintCount();
	}

	int SoftbodyRef::VolumeConstraintCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].VolumeConstraintCount();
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
		return ParticleRef(handle, index, *collection);
	}

	DistanceConstraintRef SoftbodyRef::GetDistanceConstraintRef(int index) const
	{
		return DistanceConstraintRef(handle, index, *collection);
	}

	VolumeConstraintRef SoftbodyRef::GetVolumeConstraintRef(int index) const
	{
		return VolumeConstraintRef(handle, index, *collection);
	}

	SoftPhysicsMaterialDescription SoftbodyRef::GetMaterial(int index) const
	{
		return GetInternalBody().physicsMaterials[index];
	}

	void SoftbodyRef::SetMaterial(int index, const SoftPhysicsMaterialDescription& material) const
	{
		GetInternalBody().physicsMaterials[index] = material;
		GetInternalBody().materialsChanged = true;
	}

	const std::vector<JointHandle>& SoftbodyRef::GetAttachedJoints() const
	{
		return collection->GetAttachedJoints(handle);
	}

	Math::Bounds SoftbodyRef::ComputeBounds() const
	{
		Softbody& body = GetInternalBody();

		return body.ComputeBounds();
	}

	bool SoftbodyRef::Overlap(const Sphere& shape, const Math::Pose& pose) const { return GetInternalBody().Overlap(shape, pose); }
	bool SoftbodyRef::Overlap(const Box& shape, const Math::Pose& pose) const { return GetInternalBody().Overlap(shape, pose); }
	bool SoftbodyRef::Overlap(const Capsule& shape, const Math::Pose& pose) const { return GetInternalBody().Overlap(shape, pose); }

	int SoftbodyRef::OverlapParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const
	{
		return GetInternalBody().OverlapParticles(shape, pose, particleRadius, surfaceOnly, out);
	}
	int SoftbodyRef::OverlapParticles(const Box& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const
	{
		return GetInternalBody().OverlapParticles(shape, pose, particleRadius, surfaceOnly, out);
	}
	int SoftbodyRef::OverlapParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const
	{
		return GetInternalBody().OverlapParticles(shape, pose, particleRadius, surfaceOnly, out);
	}

	// ========= Particle Ref ===========

	Softbody& ParticleRef::GetParticleBody() const
	{
		SoftbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}

	Particle& ParticleRef::GetInternalParticle() const
	{
		Softbody& body = GetParticleBody();
		return body.particles[index];
	}

	ParticleRef::ParticleRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}

	bool ParticleRef::IsValid() const
	{
		Softbody& body = GetParticleBody();
		return body.ParticleCount() > index;
	}

	void ParticleRef::SetInvMass(float invMass) const
	{
		GetInternalParticle().invMass = invMass;
	}

	float ParticleRef::GetInvMass() const
	{
		return GetInternalParticle().invMass;
	}

	// ========= Distance Constraint Ref ===========

	Softbody& DistanceConstraintRef::GetConstraintBody() const
	{
		SoftbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}

	DistanceConstraint& DistanceConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.distanceConstraints[body.distanceConstraintHandleToMaterialIndex[index]];
	}

	DistanceConstraintRef::DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}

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
		Softbody& body = GetConstraintBody();

		body.distanceConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].distanceConstraintCompliance;
	}

	int DistanceConstraintRef::GetParticleAIndex() const
	{
		return GetInternalConstraint().a;
	}

	int DistanceConstraintRef::GetParticleBIndex() const
	{
		return GetInternalConstraint().b;
	}

	float DistanceConstraintRef::GetRestDistance() const
	{
		return GetInternalConstraint().restDistance;
	}

	void DistanceConstraintRef::SetRestDistance(float restDistance) const
	{
		GetInternalConstraint().restDistance = restDistance;
	}

	// ========= Volume Constraint Ref ===========

	Softbody& VolumeConstraintRef::GetConstraintBody() const
	{
		SoftbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}

	VolumeConstraint& VolumeConstraintRef::GetInternalConstraint() const
	{
		Softbody& body = GetConstraintBody();
		return body.volumeConstraints[body.volumeConstraintHandleToMaterialIndex[index]];
	}

	VolumeConstraintRef::VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}
	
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
		Softbody& body = GetConstraintBody();

		body.volumeConstraintHandleToMaterialIndex[index] = newMaterialIndex;
		GetInternalConstraint().compliance = body.physicsMaterials[newMaterialIndex].volumeConstraintCompliance * 36.0f; // The internal compliance is multiplied by 36 to avoid hot divisions later.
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

	int VolumeConstraintRef::SetParticleAIndex(int index) const
	{
		return GetInternalConstraint().a = index;
	}

	int VolumeConstraintRef::SetParticleBIndex(int index) const
	{
		return GetInternalConstraint().b = index;
	}

	int VolumeConstraintRef::SetParticleCIndex(int index) const
	{
		return GetInternalConstraint().c = index;
	}

	int VolumeConstraintRef::SetParticleDIndex(int index) const
	{
		return GetInternalConstraint().d = index;
	}

	float VolumeConstraintRef::GetRestVolume() const
	{
		return GetInternalConstraint().restVolume6 / 6.0f;
	}

	void VolumeConstraintRef::SetRestVolume(float restVolume) const
	{
		GetInternalConstraint().restVolume6 = restVolume * 6.0f;
	}
}