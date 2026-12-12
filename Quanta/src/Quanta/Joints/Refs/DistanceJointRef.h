#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>

namespace Quanta
{
	struct DistanceJointSettings;

	/**
	 * @brief Reads and changes a distance joint in a world. Get one from PhysicsWorld::GetDistanceJointRef.
	 *
	 * Works with every variant: rigidbody, particle or world on either end.
	 * A ref pairs the joint's handle with its world. It's cheap to copy and doesn't own the joint.
	 * When the joint doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 * @ingroup JointRefs
	 */
	class QUANTA_API DistanceJointRef : public JointRefBase
	{
	public:
		/** @brief Creates an invalid ref. */
		DistanceJointRef();

		/**
		 * @brief Creates a ref to the joint. Prefer PhysicsWorld::GetDistanceJointRef.
		 * @param handle The joint's handle.
		 * @param physicsWorld The world the joint is in.
		 */
		DistanceJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing distance joint. */
		bool IsValid() const override;

		/** @brief Gets the joint's variant: DistanceRigidRigid, DistanceParticleRigid or DistanceParticleParticle. */
		JointType GetType() const override;

		// ---- Connection ----

		/** @brief Gets the main end: a rigidbody point or a particle. */
		DistanceJointEnd GetEnd() const;

		/** @brief Gets the connected end: a rigidbody point, a particle or a point in the world. */
		DistanceJointEnd GetConnectedEnd() const;

		/**
		 * @brief Moves the main end's point. Only for a rigidbody end: a particle end has no anchor.
		 * @param anchor The point, relative to the body's origin.
		 */
		void SetAnchor(const Math::Vector3& anchor) const;

		/**
		 * @brief Moves the connected end's point. Only for a rigidbody or world end: a particle end has no anchor.
		 * @param anchor The point, relative to the body's origin, or in world space for a world end.
		 */
		void SetConnectedAnchor(const Math::Vector3& anchor) const;

		// ---- Parameters ----

		/** @brief Gets the shortest distance allowed. */
		float GetMinDistance() const;

		/** @brief Sets the shortest distance allowed. */
		void SetMinDistance(float distance) const;

		/** @brief Gets the longest distance allowed. */
		float GetMaxDistance() const;

		/** @brief Sets the longest distance allowed. */
		void SetMaxDistance(float distance) const;

		/** @brief Makes the joint a rod, or a spring with compliance, of this length. Sets both min and max. */
		void SetLength(float length) const;

		/**
		 * @brief Lets the distance move freely between min and max. A rope is `SetRange(0, length)`.
		 * @pre `min <= max`.
		 */
		void SetRange(float min, float max) const;

		/** @brief Gets the inverse stiffness. */
		float GetCompliance() const;

		/**
		 * @brief Sets the inverse stiffness.
		 * @param compliance The compliance. Must be non-negative. 0 is rigid; higher values act like a spring.
		 */
		void SetCompliance(float compliance) const;

		/** @brief Gets the damping along the joint. */
		float GetDamping() const;

		/** @brief Sets the damping along the joint. It acts while the joint holds, not while a rope hangs slack. */
		void SetDamping(float damping) const;

		/** @brief Sets whether the two ends' bodies collide with each other while joined. A particle end counts as its whole softbody. */
		void SetCollisionEnabled(bool enabled) const;

		// ---- State read-outs ----

		/** @brief Gets the distance between the two ends. */
		float GetDistance() const;

		/** @brief Gets how far the distance is outside [min, max]. 0 when the joint holds. */
		float GetRangeError() const;

		// ---- Limit status ----

		/** @brief Returns `true` if the distance is at or below the min distance, `false` otherwise. */
		bool IsAtMinDistance() const;

		/** @brief Returns `true` if the distance is at or above the max distance, like a taut rope, `false` otherwise. */
		bool IsAtMaxDistance() const;

	private:
		DistanceJointSettings& GetSettings() const;

		// An end's world position.
		Math::Vector3 WorldPosition(const DistanceJointEnd& end) const;

		void WakeAffectedBodies() const;
	};
}
