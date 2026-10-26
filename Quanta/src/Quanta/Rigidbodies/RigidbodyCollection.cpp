#include <qtpch.h>

#include "RigidbodyCollection.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Joints/JointCollection.h>

namespace Quanta
{
	void RigidbodyCollection::SaveHandleToMemoryLocationMapping(RigidbodyHandle handle, RigidbodyMemoryLocation memLoc)
	{
		const size_t index = (size_t)(int)handle;

		// Ensure size
		if (index >= handleToMemoryLocation.size())
		{
			handleToMemoryLocation.resize(index + 1);
		}

		handleToMemoryLocation[index] = memLoc;
	}

	// Sets the mass frame local pose,
	// without changing the pose of the object's origin.
	// Also adjusts the collider positions for the new local mass frame so that they don't
	// move relative to the object's origin.
	void RigidbodyCollection::SetMassFrame(const RigidbodyHandle handle, const Math::Pose& newLocalMassPose, ColliderCollection& colliders, JointCollection& joints)
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];
		const int index = memLoc.GetIndex();

		RigidbodyState& state = set.currState[index];
		Math::Pose localMassPose = set.localMassPose[index];

		const Math::Pose newLocal(newLocalMassPose.position, newLocalMassPose.rotation.Normalized());

		// The body's origin, now and at the start of the step: these must not move.
		const Math::Pose inverseOldLocal = localMassPose.Inverse();
		const Math::Pose origin = Math::Pose(state.position, state.rotation) * inverseOldLocal;
		const Math::Pose previousOrigin = set.prevPose[index] * inverseOldLocal;

		// Colliders relative to the body's origin, before the mass frame changes.
		std::vector<ColliderHandle>& attached = set.attachedColliders[index];
		std::vector<Math::Pose> bodyLocalPoses;
		bodyLocalPoses.reserve(attached.size());
		for (const ColliderHandle c : attached)
			bodyLocalPoses.push_back(localMassPose * colliders.colliders[c].localPose);

		// The new mass frame in the world, now and at the start of the step (so this isn't seen as a jump).
		const Math::Vector3 oldCenter = state.position;
		const Math::Pose newMass = origin * newLocal;
		state.position = newMass.position;
		state.rotation = newMass.rotation.Normalized();
		set.prevPose[index] = previousOrigin * newLocal;

		// A spinning body's new centre moves at a different velocity than the old one: v' = v + w x (new - old).
		const Math::Vector3 offset = state.position - oldCenter;
		set.vel[index].linearVel = set.vel[index].linearVel + Math::Vector3::Cross(set.vel[index].angularVel, offset);
		set.prevVel[index].linearVel = set.prevVel[index].linearVel + Math::Vector3::Cross(set.prevVel[index].angularVel, offset);

		// Update internal local mass pose
		set.localMassPose[index] = newLocal;

		// Update joints, because they use the local mass frame for anchors
		joints.UpdateRigidAnchors(handle, localMassPose, newLocal, GetAttachedJoints(handle));

		// Colliders keep their place in the world: re-express them relative to the new mass frame.
		const Math::Pose inverseNewLocal = newLocal.Inverse();
		for (size_t i = 0; i < attached.size(); i++)
			colliders.colliders[attached[i]].localPose = inverseNewLocal * bodyLocalPoses[i];
	}
	
	RigidbodyCollection::RigidbodyCollection(int expectedBodyCount)
	{
		idPool = {};
		handleToMemoryLocation = {};
		handleToMemoryLocation.reserve(expectedBodyCount);
		bodySets = {};

		// For now we only have 1 set. When sleeping is added we will use more.
		bodySets.push_back(RigidbodySet(expectedBodyCount));
	}

	RigidbodySet& RigidbodyCollection::GetActiveSet()
	{
		return bodySets[0];
	}
	
	const RigidbodySet& RigidbodyCollection::GetActiveSetReadOnly() const
	{
		return bodySets[0];
	}
	
	RigidbodyHandle RigidbodyCollection::Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
	{
		RigidbodyHandle handle(idPool.Get());

		// Add to active bodies for now.
		// TODO: Add option to add sleeping body
		int index = GetActiveSet().Add(desc, spawnPose, handle);

		RigidbodyMemoryLocation memLoc(0, index);
		SaveHandleToMemoryLocationMapping(handle, memLoc);

		return handle;
	}

	// Computes the center of mass and inertia tensor
	// by splitting the object's mass to its colliders by volume.
	void RigidbodyCollection::RecalculateMassProperties(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints)
	{
		RecalculateCenterOfMass(handle, colliders, shapes, joints);
		RecalculateInertiaTensor(handle, colliders, shapes, joints);
	}

	// Computes the center of mass by splitting the object's mass to its colliders by volume.
	void RigidbodyCollection::RecalculateCenterOfMass(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints)
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

		// Get all colliders volume
		std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];
		float totalColVolume = 0.0f;
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const ColliderHandle col = attachedColliders[i];
			const ShapeHandle& shape = colliders.colliders[col].shape;
			totalColVolume += shapes.ComputeVolume(shape);
		}

		Math::Vector3 center = Math::Vector3::Zero();
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const ColliderHandle col = attachedColliders[i];
			const ShapeHandle& shape = colliders.colliders[col].shape;
			center = center + shapes.ComputeVolume(shape) * (bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()] * colliders.colliders[col].localPose).position;
		}
		center = center * (1.0f / totalColVolume);

		// Only the centre moves; the inertia rotation stays.
		const Math::Quaternion inertiaRotation = bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()].rotation;

		SetMassFrame(handle, Math::Pose(center, inertiaRotation), colliders, joints);
	}

	// Computes the inertia tensor by splitting the object's mass to its colliders by volume.
	void RigidbodyCollection::RecalculateInertiaTensor(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes, JointCollection& joints)
	{
		using Math::Vector3;

		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];
		RigidbodyState& state = set.currState[memLoc.GetIndex()];

		// Kinematic bodies have no mass to split, and infinite inertia whatever their shape.
		if (state.invMass == 0.0f)
			return;

		// Get all colliders volume
		std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];
		float totalColVolume = 0.0f;
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const ColliderHandle col = attachedColliders[i];
			const ShapeHandle& shape = colliders.colliders[col].shape;
			totalColVolume += shapes.ComputeVolume(shape);
		}

		if (totalColVolume <= 0.0f)
			return;

		const float mass = 1.0f / state.invMass;
		const Vector3 center = set.localMassPose[memLoc.GetIndex()].position;   // the current centre, in the body's frame

		Math::Matrix3x3 inertia = Math::Matrix3x3::Diagonal(Vector3::Zero());

		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const ColliderHandle col = attachedColliders[i];
			const ShapeHandle& shape = colliders.colliders[col].shape;

			const float partVolume = shapes.ComputeVolume(shape);

			const float partMass = mass * partVolume / totalColVolume;

			// Local pose from the body origin
			const Math::Pose bodyLocalPose = (bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()] * colliders.colliders[col].localPose);

			// The part's inertia turned into the body's frame: R diag(moments) R^T.
			const Math::Matrix3x3 R = Math::Matrix3x3::RotationMatrix(bodyLocalPose.rotation);
			inertia = inertia + R * Math::Matrix3x3::Diagonal(partMass * shapes.ComputeUnitInertiaTensor(shape)) * R.Transposed();

			// Parallel axis: m (|d|^2 E - d d^T), d from the centre of mass to the part's centre.
			const Vector3 d = bodyLocalPose.position - center;
			inertia = inertia + partMass * (Vector3::Dot(d, d) * Math::Matrix3x3::Identity() - Math::Matrix3x3::OuterProduct(d, d));
		}

		Vector3 moments;
		Math::Matrix3x3 axes;
		Math::DiagonalizeSymmetric(inertia, moments, axes);

		auto inverse = [](float moment) { return 1.0f / std::max(moment, 1e-12f); };
		state.invInertia = Vector3(inverse(moments.x), inverse(moments.y), inverse(moments.z));

		SetMassFrame(handle, Math::Pose(center, axes.Rotation()), colliders, joints);
	}

	// Adds the joint to the internal bookeeping arrays for the specified body.
	void RigidbodyCollection::AddAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle)
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

		bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()].push_back(jointHandle);
	}

	// Removes the joint from the internal bookeeping arrays for the specified body.
	void RigidbodyCollection::RemoveAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle)
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

		std::vector<JointHandle>& attachedJoints = bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()];

		// Remove swap back from attached joints vector.
		for (size_t i = 0; i < attachedJoints.size(); i++)
		{
			if (attachedJoints[i] == jointHandle)
			{
				attachedJoints[i] = std::move(attachedJoints.back());
				attachedJoints.pop_back();
				break;
			}
		}
	}
	
	void RigidbodyCollection::AddAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider)
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];
		bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()].push_back(collider);
	}
	
	void RigidbodyCollection::RemoveAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider)
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

		std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];

		// Remove swap back from attached joints vector.
		for (size_t i = 0; i < attachedColliders.size(); i++)
		{
			if (attachedColliders[i] == collider)
			{
				attachedColliders[i] = std::move(attachedColliders.back());
				attachedColliders.pop_back();
				break;
			}
		}
	}

	// Gets a readonly list of the attached joints of this body.
	const std::vector<Quanta::JointHandle>& RigidbodyCollection::GetAttachedJoints(const RigidbodyHandle rbHandle) const
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

		return bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()];
	}
	
	const std::vector<Quanta::ColliderHandle>& RigidbodyCollection::GetAttachedColliders(const RigidbodyHandle rbHandle) const
	{
		const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

		return bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];
	}
	
	const Math::Pose& RigidbodyCollection::GetLocalMassPose(const RigidbodyHandle handle) const
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		return bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
	}

	void RigidbodyCollection::Remove(const RigidbodyHandle handle)
	{
		// Remove Swap Back
		RigidbodyMemoryLocation memLoc = handleToMemoryLocation[handle];

		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];

		const int index = memLoc.GetIndex();
		const int lastIndex = (int)set.Size() - 1;

		// If not the last one, we swap the last element to the removed element pos.
		if (index != lastIndex)
		{
			const RigidbodyHandle movedHandle = set.indexToHandle[lastIndex];

			set.currState[index] = std::move(set.currState[lastIndex]);
			set.vel[index] = std::move(set.vel[lastIndex]);
			set.prevVel[index] = std::move(set.vel[lastIndex]);
			set.collisionDetectionMode[index] = std::move(set.collisionDetectionMode[lastIndex]);
			set.localMassPose[index] = std::move(set.localMassPose[lastIndex]);
			set.prevPose[index] = std::move(set.prevPose[lastIndex]);
			set.attachedJoints[index] = std::move(set.attachedJoints[lastIndex]);
			set.attachedColliders[index] = std::move(set.attachedColliders[lastIndex]);
			set.indexToHandle[index] = movedHandle;

			handleToMemoryLocation[movedHandle] = memLoc;
		}

		set.currState.pop_back();
		set.vel.pop_back();
		set.prevVel.pop_back();
		set.prevPose.pop_back();

		set.collisionDetectionMode.pop_back();
		set.localMassPose.pop_back();
		set.attachedJoints.pop_back();
		set.attachedColliders.pop_back();
		set.indexToHandle.pop_back();

		// Invalidate the removed joint's handle.
		handleToMemoryLocation[handle].Invalidate();
		idPool.Release(handle);
	}
	
	RigidbodyRef RigidbodyCollection::GetRigidbodyReference(const RigidbodyHandle handle)
	{
		return RigidbodyRef(handle, *this);
	}
	
	bool RigidbodyCollection::RigidbodyExists(const RigidbodyHandle handle) const
	{
		return handle >= 0 && handle < handleToMemoryLocation.size() && handleToMemoryLocation[handle].IsValid();
	}
	
	void RigidbodyCollection::Clear()
	{
		for (int i = 0; i < bodySets.size(); i++)
		{
			RigidbodySet& set = bodySets[i];
			set.Clear();
		}

		bodySets.clear();
		bodySets.push_back(Quanta::RigidbodySet(1)); // TODO: Check later if correct.

		idPool.Clear();
	}
}