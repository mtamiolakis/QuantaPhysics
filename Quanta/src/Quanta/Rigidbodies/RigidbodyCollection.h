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
		// Rigidbody Handle (id) to memory location (set & index in the set)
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
		void AddAttachedJoint(const RigidbodyHandle handle, const JointHandle joint);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const RigidbodyHandle handle, const JointHandle joint);

		void AddAttachedCollider(const RigidbodyHandle handle, const ColliderHandle collider);

		void RemoveAttachedCollider(const RigidbodyHandle handle, const ColliderHandle collider);

		// Gets a readonly list of the attached joints of this body.
		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const RigidbodyHandle handle) const;

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const RigidbodyHandle handle) const;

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
		RigidbodyMemoryLocation& GetMemoryLocation(const RigidbodyHandle handle)
		{
			return handleToMemoryLocation[handle];
		}

		const RigidbodyMemoryLocation& GetMemoryLocation(const RigidbodyHandle handle) const
		{
			return handleToMemoryLocation[handle];
		}

		RigidbodyState& GetInternalState(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
		}

		RigidbodyVelocity& GetInternalVelocity(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
		}

		Math::Pose& GetInternalLocalMassPose(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
		}

		Math::Pose& GetInternalPrevPose(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].prevPose[memLoc.GetIndex()];
		}

		RigidbodyVelocity& GetInternalPrevVelocity(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].prevVel[memLoc.GetIndex()];
		}

		CollisionDetectionMode& GetInternalCollisionDetectionMode(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].collisionDetectionMode[memLoc.GetIndex()];
		}

		BodyActivity& GetInternalActivity(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}

		RigidbodyDescriptionProperties& GetInternalDescriptionProperties(const RigidbodyHandle handle)
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].descriptionProperties[memLoc.GetIndex()];
		}

		const RigidbodyState& GetInternalState(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
		}

		const RigidbodyVelocity& GetInternalVelocity(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
		}

		const Math::Pose& GetInternalLocalMassPose(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
		}

		const Math::Pose& GetInternalPrevPose(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].prevPose[memLoc.GetIndex()];
		}

		const RigidbodyVelocity& GetInternalPrevVelocity(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].prevVel[memLoc.GetIndex()];
		}

		const CollisionDetectionMode& GetInternalCollisionDetectionMode(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].collisionDetectionMode[memLoc.GetIndex()];
		}

		const BodyActivity& GetInternalActivity(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}

		const RigidbodyDescriptionProperties& GetInternalDescriptionProperties(const RigidbodyHandle handle) const
		{
			const RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].descriptionProperties[memLoc.GetIndex()];
		}
	};
}