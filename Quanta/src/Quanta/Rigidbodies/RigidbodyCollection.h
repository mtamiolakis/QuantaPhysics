#pragma once

#include "QUANTA_API.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>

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

		// Sets the mass frame local pose,
		// without changing the pose of the object's origin.
		// Also adjusts the collider positions for the new local mass frame so that they don't
		// move relative to the object's origin.
		void SetMassFrame(const RigidbodyHandle handle, const Math::Pose& newLocalMassPose, ColliderCollection& colliders, JointCollection& joints);

	public:
		std::vector<RigidbodyMemoryLocation> handleToMemoryLocation;
		
		std::vector<RigidbodySet> bodySets;

		RigidbodyCollection(int expectedBodyCount);

		RigidbodySet& GetActiveSet();

		const RigidbodySet& GetActiveSetReadOnly() const;

		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose);

		// Computes the center of mass and inertia tensor
		// by splitting the object's mass to its colliders by volume.
		void RecalculateMassProperties(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints);

		// Computes the center of mass by splitting the object's mass to its colliders by volume.
		void RecalculateCenterOfMass(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints);

		// Computes the inertia tensor by splitting the object's mass to its colliders by volume.
		void RecalculateInertiaTensor(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints);

		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle);

		void AddAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider);

		void RemoveAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider);

		// Gets a readonly list of the attached joints of this body.
		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const RigidbodyHandle rbHandle) const;

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const RigidbodyHandle rbHandle) const;

		// The mass frame (centre of mass and principal axes) relative to the body's origin.
		const Math::Pose& GetLocalMassPose(const RigidbodyHandle handle) const;
		
		void Remove(const RigidbodyHandle handle);

		RigidbodyRef GetRigidbodyReference(const RigidbodyHandle handle);

		bool RigidbodyExists(const RigidbodyHandle handle) const;

		void Clear();
	};
}