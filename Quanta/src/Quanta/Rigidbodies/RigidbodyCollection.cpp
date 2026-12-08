#include <qtpch.h>
#include <Quanta/Diagnostics/Assert.h>

#include "RigidbodyCollection.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Joints/JointCollection.h>

#include <Quanta/Rigidbodies/InertiaTensor.h>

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
	
	const RigidbodySet& RigidbodyCollection::GetActiveSet() const
	{
		return bodySets[0];
	}

	RigidbodySet& RigidbodyCollection::GetOrCreateSet(int setIndex, int expectedBodyCount)
	{
		while ((int)bodySets.size() <= setIndex)
			bodySets.emplace_back(0);

		RigidbodySet& set = bodySets[setIndex];
		set.ReserveCapacity(expectedBodyCount);
		return set;
	}

	void RigidbodyCollection::ReleaseSet(int setIndex)
	{
		bodySets[setIndex].Clear();

		// TODO: If needed, also shrink memory of the set.
	}
	
	RigidbodyHandle RigidbodyCollection::Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
	{
		RigidbodyHandle handle(idPool.Get());

		// Add to active bodies for now.
		int index = GetActiveSet().Add(desc, spawnPose, handle);

		RigidbodyMemoryLocation memLoc(0, index);
		SaveHandleToMemoryLocationMapping(handle, memLoc);

		return handle;
	}

	void RigidbodyCollection::Remove(const RigidbodyHandle handle)
	{
		// Remove Swap Back
		RigidbodyMemoryLocation& memLoc = GetMemoryLocation(handle);

		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];

		RigidbodyHandle swappedBodyHandle;
		if (set.RemoveAtSwapBack(memLoc.GetIndex(), swappedBodyHandle))
		{
			// Fix the swapped body handle (index -> removed body index)
			if (swappedBodyHandle.IsValid())
				handleToMemoryLocation[swappedBodyHandle].SetIndex(memLoc.GetIndex());

			// Invalidate the removed body's memory location.
			handleToMemoryLocation[handle].Invalidate();
			idPool.Release(handle);
		}
	}

	void RigidbodyCollection::MoveToSet(const RigidbodyHandle handle, const int toSetIndex)
	{
		RigidbodyMemoryLocation& location = handleToMemoryLocation[handle];
		const int fromSetIndex = location.GetSetIndex();
		const int index = location.GetIndex();

		if (fromSetIndex == toSetIndex)
			return;

		QT_ASSERT(toSetIndex < (int)bodySets.size(), "Moving a rigidbody to a set that doesn't exist");

		RigidbodySet& from = bodySets[fromSetIndex];
		RigidbodySet& to = bodySets[toSetIndex];

		const uint32_t newIndex = to.AddFrom(from, index);

		RigidbodyHandle swapped;
		from.RemoveAtSwapBack(index, swapped);

		if (swapped.IsValid())
			handleToMemoryLocation[swapped].SetIndex(index);

		location = RigidbodyMemoryLocation(toSetIndex, (int)newIndex);
	}

	// Updates automatic properties, ignores trigger colliders.
	void RigidbodyCollection::UpdateAutomaticMassProperties(const RigidbodyHandle handle, ColliderCollection& colliders, JointCollection& joints, const ShapeCollection& shapes)
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];
		const int index = memLoc.GetIndex();

		RigidbodyDescriptionProperties& properties = set.descriptionProperties[index];
		const bool kinematic = set.currState[index].invMass == 0.0f;

		// No colliders (or no volume): nothing to compute from, keep the current values.
		float totalVolume = 0.0f;
		for (const ColliderHandle c : set.attachedColliders[index])
		{
			Collider& col = colliders.colliders[c];
			if (col.GetIsTrigger())
				continue;

			totalVolume += shapes.ComputeVolume(col.shape);
		}
		if (totalVolume <= 0.0f)
			return;

		// The centre first: the inertia below is taken about the centre the body ends up with.
		properties.automaticCenterOfMass = ComputeAutomaticCenterOfMass(handle, colliders, shapes);
		if (properties.automaticCenterOfMassEnabled)
			SetMassFrame(handle, Math::Pose(properties.automaticCenterOfMass, set.localMassPose[index].rotation), colliders, joints);

		properties.automaticUnitInertiaTensor = ComputeUnitAutomaticInertiaTensor(handle, colliders, shapes);
		if (properties.automaticInertiaTensorEnabled)
		{
			// The mass frame's axes become the principal axes; the centre stays where it is.
			SetMassFrame(handle, Math::Pose(set.localMassPose[index].position, properties.automaticUnitInertiaTensor.inertiaTensorRotation), colliders, joints);
		}

		ApplyMassProperties(handle, kinematic);
	}

	// Writes the body's stored mass and inertia into its state (the solver's inverses). Kinematic bodies get zeros.
	void RigidbodyCollection::ApplyMassProperties(const RigidbodyHandle handle, bool kinematic)
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		RigidbodySet& set = bodySets[memLoc.GetSetIndex()];
		const int index = memLoc.GetIndex();

		RigidbodyState& state = set.currState[index];
		const RigidbodyDescriptionProperties& properties = set.descriptionProperties[index];

		if (kinematic || properties.mass <= 0.0f)
		{
			state.invMass = 0.0f;
			state.invInertia = Math::Vector3::Zero();
			return;
		}

		// The inertia in the mass frame's axes: the automatic one scales with the mass, a custom one is used as given.
		const Math::Vector3 inertia = properties.automaticInertiaTensorEnabled
			? properties.mass * properties.automaticUnitInertiaTensor.inertiaTensor
			: properties.inertia.inertiaTensor;

		auto inverse = [](float moment) { return 1.0f / std::max(moment, 1e-12f); };
		state.invMass = 1.0f / properties.mass;
		state.invInertia = Math::Vector3(inverse(inertia.x), inverse(inertia.y), inverse(inertia.z));
	}

	// Computes the center of mass (relative to the body origin) by splitting the object's mass to its colliders by volume.
	Math::Vector3 RigidbodyCollection::ComputeAutomaticCenterOfMass(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes) const
	{
		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

		const std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];

		if (attachedColliders.empty())
			return Math::Vector3::Zero();

		// Get all colliders volume
		float totalColVolume = 0.0f;
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const Collider& col = colliders.colliders[attachedColliders[i]];
			if (col.GetIsTrigger())
				continue;

			const ShapeHandle& shape = col.shape;
			totalColVolume += shapes.ComputeVolume(shape);
		}

		Math::Vector3 center = Math::Vector3::Zero();
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const Collider& col = colliders.colliders[attachedColliders[i]];
			if (col.GetIsTrigger())
				continue;

			const ShapeHandle& shape = col.shape;
			center += shapes.ComputeVolume(shape) * (bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()] * col.localPose).position;
		}
		center = center * (1.0f / totalColVolume);

		return center;
	}

	// Computes the inertia tensor for a mass of 1 (relative to the body origin) by splitting the object's mass to its colliders by volume.
	InertiaTensor RigidbodyCollection::ComputeUnitAutomaticInertiaTensor(const RigidbodyHandle handle, ColliderCollection& colliders, const ShapeCollection& shapes) const
	{
		using Math::Vector3;

		const RigidbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
		const RigidbodySet& set = bodySets[memLoc.GetSetIndex()];

		const std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];

		if (attachedColliders.empty())
			return set.descriptionProperties[memLoc.GetIndex()].automaticUnitInertiaTensor;

		// Get all colliders volume
		float totalColVolume = 0.0f;
		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const Collider& col = colliders.colliders[attachedColliders[i]];
			if (col.GetIsTrigger())
				continue;

			const ShapeHandle& shape = col.shape;
			totalColVolume += shapes.ComputeVolume(shape);
		}

		if (totalColVolume <= 0.0f)
			return set.descriptionProperties[memLoc.GetIndex()].automaticUnitInertiaTensor;

		const Vector3 center = set.localMassPose[memLoc.GetIndex()].position;   // the current centre, in the body's frame

		Math::Matrix3x3 inertia = Math::Matrix3x3::Diagonal(Vector3::Zero());

		for (int i = 0; i < attachedColliders.size(); i++)
		{
			const ColliderHandle col = attachedColliders[i];

			if (colliders.colliders[col].GetIsTrigger())
				continue;

			const ShapeHandle& shape = colliders.colliders[col].shape;

			const float partVolume = shapes.ComputeVolume(shape);

			const float partMass = partVolume / totalColVolume;

			// Local pose from the body origin
			const Math::Pose bodyLocalPose = (bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()] * colliders.colliders[col].localPose);

			// The part's inertia turned into the body's frame: R diag(moments) R^T.
			const Math::Matrix3x3 R = Math::Matrix3x3::RotationMatrix(bodyLocalPose.rotation);
			inertia = inertia + R * (partMass * shapes.ComputeUnitInertiaTensor(shape)) * R.Transposed();

			// Parallel axis: m (|d|^2 E - d d^T), d from the centre of mass to the part's centre.
			const Vector3 d = bodyLocalPose.position - center;
			inertia = inertia + partMass * (Vector3::Dot(d, d) * Math::Matrix3x3::Identity() - Math::Matrix3x3::OuterProduct(d, d));
		}

		Vector3 moments;
		Math::Matrix3x3 axes;
		Math::DiagonalizeSymmetric(inertia, moments, axes);

		return { moments, axes.Rotation() };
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
			
	bool RigidbodyCollection::RigidbodyExists(const RigidbodyHandle handle) const
	{
		return handle >= 0 && handle < handleToMemoryLocation.size() && handleToMemoryLocation[handle].IsValid();
	}

	bool RigidbodyCollection::IsRigidbodySleeping(const RigidbodyHandle handle) const
	{
		return GetMemoryLocation(handle).GetSetIndex() != 0;
	}

	bool RigidbodyCollection::IsRigidbodySleepCandidate(const RigidbodyHandle handle) const
	{
		return GetInternalActivity(handle).sleepCandidate;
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
		dirtyColliders.clear();
	}

	// ----- Getters for internal data -----
	RigidbodyMemoryLocation& RigidbodyCollection::GetMemoryLocation(const RigidbodyHandle handle)
	{
		return handleToMemoryLocation[handle];
	}

	RigidbodyState& RigidbodyCollection::GetInternalBodyState(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
	}
	
	RigidbodyVelocity& RigidbodyCollection::GetInternalVelocity(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
	}
	
	Math::Pose& RigidbodyCollection::GetInternalLocalMassPose(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
	}
	
	Math::Pose& RigidbodyCollection::GetInternalPrevPose(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].prevPose[memLoc.GetIndex()];
	}
	
	RigidbodyVelocity& RigidbodyCollection::GetInternalPrevVelocity(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].prevVel[memLoc.GetIndex()];
	}
	
	CollisionDetectionMode& RigidbodyCollection::GetInternalCollisionDetectionMode(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].collisionDetectionMode[memLoc.GetIndex()];
	}

	BodyActivity& RigidbodyCollection::GetInternalActivity(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);

		return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
	}

	RigidbodyDescriptionProperties& RigidbodyCollection::GetRigidbodyDescriptionProperties(const RigidbodyHandle handle)
	{
		const auto& memLoc = GetMemoryLocation(handle);

		return bodySets[memLoc.GetSetIndex()].descriptionProperties[memLoc.GetIndex()];
	}

	

	const RigidbodyMemoryLocation& RigidbodyCollection::GetMemoryLocation(const RigidbodyHandle handle) const
	{
		return handleToMemoryLocation[handle];
	}

	const RigidbodyState& RigidbodyCollection::GetInternalBodyState(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
	}

	const RigidbodyVelocity& RigidbodyCollection::GetInternalVelocity(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
	}

	const Math::Pose& RigidbodyCollection::GetInternalLocalMassPose(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
	}

	const Math::Pose& RigidbodyCollection::GetInternalPrevPose(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].prevPose[memLoc.GetIndex()];
	}

	const RigidbodyVelocity& RigidbodyCollection::GetInternalPrevVelocity(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].prevVel[memLoc.GetIndex()];
	}

	const CollisionDetectionMode& RigidbodyCollection::GetInternalCollisionDetectionMode(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);
		return bodySets[memLoc.GetSetIndex()].collisionDetectionMode[memLoc.GetIndex()];
	}

	const BodyActivity& RigidbodyCollection::GetInternalActivity(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);

		return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
	}

	const RigidbodyDescriptionProperties& RigidbodyCollection::GetRigidbodyDescriptionProperties(const RigidbodyHandle handle) const
	{
		const auto& memLoc = GetMemoryLocation(handle);

		return bodySets[memLoc.GetSetIndex()].descriptionProperties[memLoc.GetIndex()];
	}
}