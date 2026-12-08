#pragma once

#include "QUANTA_API.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Rigidbodies/InertiaTensor.h>

#include <Quanta/ActivityManager/BodyActivity.h>

namespace Quanta {

	class ColliderCollection;
	class ShapeCollection;
	class JointCollection;

	// A collection for holding all the rigidbodies in the scene.
	class QUANTA_API RigidbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(RigidbodyHandle handle, RigidbodyMemoryLocation memLoc);

	public:
		std::vector<RigidbodyMemoryLocation> handleToMemoryLocation;
		
		std::vector<RigidbodySet> bodySets;

		// Colliders who changed since the last step and need updating of their bounds so that they don't miss the collision detection this step.
		std::vector<RigidbodyHandle> dirtyColliders;

		RigidbodyCollection(int expectedBodyCount);

		RigidbodySet& GetActiveSet();

		const RigidbodySet& GetActiveSet() const;

		RigidbodySet& GetOrCreateSet(int setIndex, int expectedBodyCount);

		void ReleaseSet(int setIndex);

		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose);

		void Remove(const RigidbodyHandle handle);

		// Moves a body to another set, keeping its handle. The body that takes its old index (swap-back) gets its location fixed.
		// The target set must already exist.
		void MoveToSet(const RigidbodyHandle handle, const int toSetIndex);

		// Sets the mass frame local pose,
		// without changing the pose of the object's origin.
		// Also adjusts the collider positions for the new local mass frame so that they don't
		// move relative to the object's origin.
		void SetMassFrame(const RigidbodyHandle handle, const Math::Pose& newLocalMassPose, ColliderCollection& colliders, JointCollection& joints);

		// Recomputes the automatic centre of mass and unit inertia tensor from the colliders, applies whichever the body uses,
		// and writes the result into the solver's state. The automatic inertia is taken about the centre the body uses,
		// custom or automatic. The computed values are always stored, so switching to automatic later needs no recompute.
		void UpdateAutomaticMassProperties(const RigidbodyHandle handle, ColliderCollection& colliders, JointCollection& joints, const ShapeCollection& shapes);

		// Writes the body's stored mass and inertia into its state (the solver's inverses). Kinematic bodies get zeros.
		void ApplyMassProperties(const RigidbodyHandle handle, bool kinematic);

		// Computes the center of mass by splitting the object's mass to its colliders by volume.
		Math::Vector3 ComputeAutomaticCenterOfMass(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes) const;

		// Computes the inertia tensor by splitting the object's mass to its colliders by volume.
		InertiaTensor ComputeUnitAutomaticInertiaTensor(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes) const;

		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle);

		void AddAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider);

		void RemoveAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider);

		// Gets a readonly list of the attached joints of this body.
		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const RigidbodyHandle rbHandle) const;

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const RigidbodyHandle rbHandle) const;

		bool RigidbodyExists(const RigidbodyHandle handle) const;

		bool IsRigidbodySleeping(const RigidbodyHandle handle) const;

		bool IsRigidbodySleepCandidate(const RigidbodyHandle handle) const;

		// Marks the body's colliders dirty so that their bounds are recomputed before the next step starts.
		void MarkCollidersDirty(const RigidbodyHandle handle)
		{
			dirtyColliders.push_back(handle);
		}

		int Size() const
		{
			int cnt = 0;
			for (auto& set : bodySets)
				cnt += set.Size();
			return cnt;
		}

		// Gets all the active body handles
		const std::vector<RigidbodyHandle>& GetActiveBodyHandles() const
		{
			return GetActiveSet().indexToHandle;
		}

		// Calls f(RigidbodyHandle) for every rigidbody.
		// Don't modify the rigidbody collection inside the callback.
		template <typename F>
		void ForEach(F&& f) const
		{
			for (const RigidbodySet& set : bodySets)
			{
				for (const RigidbodyHandle handle : set.indexToHandle)
					f(handle);
			}
		}

		void Clear();

		// ----- Getters for internal data -----
		RigidbodyMemoryLocation& GetMemoryLocation(const RigidbodyHandle handle);
		
		RigidbodyState& GetInternalBodyState(const RigidbodyHandle handle);

		RigidbodyVelocity& GetInternalVelocity(const RigidbodyHandle handle);

		Math::Pose& GetInternalLocalMassPose(const RigidbodyHandle handle);

		Math::Pose& GetInternalPrevPose(const RigidbodyHandle handle);

		RigidbodyVelocity& GetInternalPrevVelocity(const RigidbodyHandle handle);

		CollisionDetectionMode& GetInternalCollisionDetectionMode(const RigidbodyHandle handle);

		BodyActivity& GetInternalActivity(const RigidbodyHandle handle);

		RigidbodyDescriptionProperties& GetRigidbodyDescriptionProperties(const RigidbodyHandle handle);

		const RigidbodyMemoryLocation& GetMemoryLocation(const RigidbodyHandle handle) const;

		const RigidbodyState& GetInternalBodyState(const RigidbodyHandle handle) const;

		const RigidbodyVelocity& GetInternalVelocity(const RigidbodyHandle handle) const;

		const Math::Pose& GetInternalLocalMassPose(const RigidbodyHandle handle) const;

		const Math::Pose& GetInternalPrevPose(const RigidbodyHandle handle) const;

		const RigidbodyVelocity& GetInternalPrevVelocity(const RigidbodyHandle handle) const;

		const CollisionDetectionMode& GetInternalCollisionDetectionMode(const RigidbodyHandle handle) const;

		const BodyActivity& GetInternalActivity(const RigidbodyHandle handle) const;

		const RigidbodyDescriptionProperties& GetRigidbodyDescriptionProperties(const RigidbodyHandle handle) const;
	};
}