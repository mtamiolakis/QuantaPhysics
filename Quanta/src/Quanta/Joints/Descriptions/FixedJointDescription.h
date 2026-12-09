#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	/**
	 * @brief Describes a fixed joint: the frames are held together in position and rotation, gluing the bodies.
	 *
	 * Pass it to PhysicsWorld::AddFixedJoint.
	 */
	struct FixedJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;
		float linearDamping = 1000.0f;
		float angularDamping = 1000.0f;
	public:
		bool enableCollision = false;	///< Whether the two bodies collide with each other while joined.

		float breakForce = FLT_MAX;		///< The force above which the joint reports a break. Never by default.
		float breakTorque = FLT_MAX;	///< The torque above which the joint reports a break. Never by default.

		/**
		 * @brief Describes a joint between a body and the world.
		 * @param body The body.
		 * @param anchor The body's frame, relative to its origin.
		 * @param connectedAnchor The frame in the world, in world space.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 * @param linearDamping Damps the anchors' relative motion.
		 * @param angularDamping Damps the bodies' relative rotation.
		 */
		FixedJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f, float linearDamping = 1000.0f, float angularDamping = 1000.0f)
			: body(body), anchor(anchor), connectedAnchor(connectedAnchor), compliance(compliance), linearDamping(linearDamping), angularDamping(angularDamping)
		{}

		/**
		 * @brief Describes a joint between two bodies.
		 * @param body The main body.
		 * @param anchor The main body's frame, relative to its origin.
		 * @param connectedBody The connected body.
		 * @param connectedAnchor The connected body's frame, relative to its origin.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 * @param linearDamping Damps the anchors' relative motion.
		 * @param angularDamping Damps the bodies' relative rotation.
		 */
		FixedJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f, float linearDamping = 1000.0f, float angularDamping = 1000.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance), linearDamping(linearDamping), angularDamping(angularDamping)
		{}

		/** @brief Gets the main body. */
		RigidbodyHandle GetBody() const
		{
			return body;
		}

		/** @brief Gets the main body's frame, relative to its origin. */
		const Math::Pose& GetAnchor() const
		{
			return anchor;
		}

		/** @brief Gets the connected body, or an invalid handle for the world. */
		RigidbodyHandle GetConnectedBody() const
		{
			return connectedBody;
		}

		/** @brief Gets the connected body's frame, relative to its origin, or the world frame in world space. */
		const Math::Pose& GetConnectedAnchor() const
		{
			return connectedAnchor;
		}

		/** @brief Gets the inverse stiffness. */
		float GetCompliance() const
		{
			return compliance;
		}

		/** @brief Gets the damping of the anchors' relative motion. */
		float GetLinearDamping() const
		{
			return linearDamping;
		}

		/** @brief Gets the damping of the bodies' relative rotation. */
		float GetAngularDamping() const
		{
			return angularDamping;
		}
	};
}