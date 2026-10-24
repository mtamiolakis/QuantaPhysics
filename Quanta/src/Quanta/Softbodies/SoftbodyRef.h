#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Math/Math.h>


namespace Quanta
{
	class SoftbodyCollection;

	struct SoftPhysicsMaterialDescription;
	
	struct Softbody;
	struct Particle;
	struct DistanceConstraint;
	struct VolumeConstraint;

	struct Sphere;
	struct Box;
	struct Capsule;

	struct JointHandle;

	class QUANTA_API ParticleRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;

		Softbody& GetParticleBody() const;

		Particle& GetInternalParticle() const;

	public:
		ParticleRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);

		bool IsValid() const;

		void SetInvMass(float invMass) const;

		float GetInvMass() const;
	};

	class QUANTA_API DistanceConstraintRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;

		Softbody& GetConstraintBody() const;

		DistanceConstraint& GetInternalConstraint() const;

	public:
		DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		float GetRestDistance() const;

		void SetRestDistance(float restDistance) const;
	};

	class QUANTA_API VolumeConstraintRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;

		Softbody& GetConstraintBody() const;

		VolumeConstraint& GetInternalConstraint() const;

	public:
		VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);

		bool IsValid() const;

		int GetMaterialIndex() const;

		void SetMaterial(int newMaterialIndex) const;

		int GetParticleAIndex() const;

		int GetParticleBIndex() const;

		int GetParticleCIndex() const;

		int GetParticleDIndex() const;

		int SetParticleAIndex(int index) const;

		int SetParticleBIndex(int index) const;

		int SetParticleCIndex(int index) const;

		int SetParticleDIndex(int index) const;

		float GetRestVolume() const;

		void SetRestVolume(float restVolume) const;
	};

	class QUANTA_API SoftbodyRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;

		Softbody& GetInternalBody() const;

		const SoftbodyMemoryLocation& GetMemoryLocation() const;

	public:
		SoftbodyRef();

		SoftbodyRef(SoftbodyHandle handle, SoftbodyCollection& collection);

		const SoftbodyHandle& GetHandle() const;

		bool IsValid() const;

		int ParticleCount() const;

		int DistanceConstraintCount() const;

		int VolumeConstraintCount() const;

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
		// Use the GetVolumeConstraintRef(int) function to get a volume constraint
		// based on the initial index of it.
		const VolumeConstraint* GetInternalVolumeConstraints() const;

		/// <summary>
		/// Gets a reference to a particle.
		/// </summary>
		/// <param name="index">The volume constraint index.</param>
		/// <returns>The reference to the volume constraint.</returns>
		ParticleRef SoftbodyRef::GetParticleRef(int index) const;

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
		VolumeConstraintRef GetVolumeConstraintRef(int index) const;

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
	
		const std::vector<JointHandle>& GetAttachedJoints() const;

		Math::Bounds ComputeBounds() const;

		bool Overlap(const Sphere& shape, const Math::Pose& pose) const;
		bool Overlap(const Box& shape, const Math::Pose& pose) const;
		bool Overlap(const Capsule& shape, const Math::Pose& pose) const;

		int OverlapParticles(const Sphere& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const;
		int OverlapParticles(const Box& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const;
		int OverlapParticles(const Capsule& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out) const;
	};
}