#pragma once

#include <QUANTA_API.h>

#include <Quanta/Solver/SolverBase.h>
#include <Quanta/Solver/XPBDSolver.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Joints/JointDescription.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/LinkJointRef.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/RigidColliderDescription.h>

#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/BroadPhase/BroadPhasePair.h>
#include <Quanta/Collisions/NarrowPhase/NarrowPhase.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>

namespace Quanta
{
	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
	private:
		PhysicsWorldMemoryAllocationOptions allocationOptions;

	public:
		PhysicsWorldOptions options;

		// Body Collections
		SoftbodyCollection softbodies;
		RigidbodyCollection rigidbodies;

		// Joint Collection
		JointCollection joints;

		// Collisions
		ShapeCollection shapes;
		ColliderCollection colliders;
		BroadPhase broadPhase;
		NarrowPhase narrowPhase;
		SurfaceMaterialCollection surfaceMaterials;

		// Integration & Solving
		XPBDSolver solver;

		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options);

		// Step the simulation forward.
		void TimeStep(float dt);

		// ------ Softbodies -------
		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
		{
			QT_PROFILE_MESSAGE("Add Softbody");
			return softbodies.Add(desc, spawnPose);
		}

		void Remove(const SoftbodyHandle handle)
		{
			QT_PROFILE_MESSAGE("Remove Softbody");

			assert(softbodies.SoftbodyExists(handle));

			// Before removing the body, remove all attached joints, if any.
			std::vector<JointHandle> attachedJoints = softbodies.GetAttachedJoints(handle);

			for (int j = attachedJoints.size() - 1; j >= 0; j--)
			{
				if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
					joints.Remove(attachedJoints[j], softbodies, rigidbodies);
			}

			// Remove body collider if any.
			const SoftbodyMemoryLocation& memLoc = softbodies.handleToMemoryLocation[handle];
			const Softbody& sb = softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];

			if (sb.hasCollision)
			{
				colliders.Remove(sb.collision.collider, shapes, rigidbodies, softbodies, broadPhase);
			}

			// Remove the body itself.
			softbodies.Remove(handle);
		}

		SoftbodyRef GetReference(const SoftbodyHandle handle)
		{
			return softbodies.GetSoftbodyReference(handle);
		}

		// ------ Rigidbodies -------
		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			QT_PROFILE_MESSAGE("Add Rigidbody");

			return rigidbodies.Add(desc, spawnPose);
		}

		void Remove(const RigidbodyHandle& handle)
		{
			QT_PROFILE_MESSAGE("Remove Rigidbody");

			assert(rigidbodies.RigidbodyExists(handle));

			// Before removing the body, remove all attached joints, if any.
			std::vector<JointHandle> attachedJoints = rigidbodies.GetAttachedJoints(handle);

			for (int j = attachedJoints.size() - 1; j >= 0; j--)
			{
				if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
					joints.Remove(attachedJoints[j], softbodies, rigidbodies);
			}

			// Remove body colliders if any.
			std::vector<ColliderHandle> attachedColliders = rigidbodies.GetAttachedColliders(handle);
			for (int c = attachedColliders.size() - 1; c >= 0; c--)
			{
				colliders.Remove(attachedColliders[c], shapes, rigidbodies, softbodies, broadPhase);
			}

			// Remove the body itself.
			rigidbodies.Remove(handle);
		}

		RigidbodyRef GetReference(const RigidbodyHandle handle)
		{
			return rigidbodies.GetRigidbodyReference(handle);
		}

		// ------ Joints -------
		JointHandle Add(const LinkJointDescription& desc)
		{
			QT_PROFILE_MESSAGE("Add Link Joint");

			return joints.Add(desc, softbodies, rigidbodies);
		}

		void Remove(const JointHandle handle)
		{
			QT_PROFILE_MESSAGE("Remove Link Joint");

			// Remove the actual joint and from to the internal lookup data of the bodies.
			joints.Remove(handle, softbodies, rigidbodies);
		}

		LinkJointReference GetLinkJointReference(const JointHandle handle)
		{
			return joints.GetLinkJointReference(handle);
		}

		// ------ Shapes -------
		template <typename T>
		ShapeHandle Add(const T& shape)
		{
			QT_PROFILE_MESSAGE("Add Shape");

			return shapes.Add<T>(shape);
		}

		void Remove(const ShapeHandle handle)
		{
			QT_PROFILE_MESSAGE("Remove Shape");

			shapes.Remove(handle);
		}

		// ------ Surface Materials -------
		SurfaceMaterialHandle Add(const SurfaceMaterialDescription& desc)
		{
			QT_PROFILE_MESSAGE("Add Surface Material");

			return surfaceMaterials.Add(desc);
		}

		void Update(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc)
		{
			surfaceMaterials.Update(handle, desc);
		}

		void Remove(const SurfaceMaterialHandle handle)
		{
			QT_PROFILE_MESSAGE("Remove Surface Material");

			surfaceMaterials.Remove(handle);
		}

		SurfaceMaterialDescription ExtractDescription(const SurfaceMaterialHandle handle)
		{
			return surfaceMaterials.ExtractDescripion(handle);
		}

		// ------ Colliders -------
		ColliderHandle Add(const RigidColliderDescription& desc)
		{
			QT_PROFILE_MESSAGE("Add Rigidbody Collider");

			return colliders.Add(desc, shapes, rigidbodies, broadPhase);
		}

		ColliderHandle Add(const SoftColliderDescription& desc)
		{
			QT_PROFILE_MESSAGE("Add Softbody Collider");

			return colliders.Add(desc, softbodies, broadPhase);
		}

		void Remove(const ColliderHandle handle)
		{
			QT_PROFILE_MESSAGE("Remove Collider");

			colliders.Remove(handle, shapes, rigidbodies, softbodies, broadPhase);
		}

		// Clears the simulation of all bodies.
		void Clear()
		{
			softbodies.Clear();
			rigidbodies.Clear();

			// TODO: Clear all collections.
		}
	};
}
