#pragma once

#include <cstdint>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/RigidbodyHandle.h>

#include <Quanta/Joints/JointCommon.h>

namespace Quanta
{
	/**
	 * @brief Describes a ball joint: the anchors stay together and the bodies turn freely about them, like a shoulder.
	 *
	 * The limits are off by default. Angles are in radians, with the min sides negative.
	 * The frames' x axis is the twist axis: twist turns about it, and swing tilts it. Swing about y tilts the x axis
	 * toward z, and swing about z tilts it toward y. Pass it to PhysicsWorld::AddBallJoint.
	 * @ingroup JointDescriptions
	 */
	struct BallJointDescription
	{
	public:
		/** @brief How the swing limits about y and z combine. */
		enum class SwingShape : uint8_t
		{
			Cone,		///< An elliptical cone of allowed directions.
			Pyramid		///< A rectangle of allowed directions, with corners.
		};

	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float damping = 0.0f;			///< Damps the motion the joint forbids: the anchors coming apart. Works with `compliance`.
		float freeDamping = 0.0f;		///< Damps the bodies' relative rotation (swing and twist), including at the limits.
		bool enableCollision = false;	///< Whether the two bodies collide with each other while joined.

		float breakForce = FLT_MAX;		///< The force above which the joint reports a break. Never by default.
		float breakTorque = FLT_MAX;	///< The torque above which the joint reports a break. Never by default.

		SwingShape swingShape = SwingShape::Cone;	///< How the swing limits combine.
		JointLimit swingYMin = {};		///< The lower swing limit about y.
		JointLimit swingYMax = {};		///< The upper swing limit about y.
		JointLimit swingZMin = {};		///< The lower swing limit about z.
		JointLimit swingZMax = {};		///< The upper swing limit about z.

		JointLimit twistMin = {};		///< The lower twist limit about x.
		JointLimit twistMax = {};		///< The upper twist limit about x.

		/**
		 * @brief Describes a joint between a body and the world.
		 * @param body The body.
		 * @param anchor The body's frame, relative to its origin.
		 * @param connectedAnchor The frame in the world, in world space.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 */
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		/**
		 * @brief Describes a joint between two bodies.
		 * @param body The main body.
		 * @param anchor The main body's frame, relative to its origin.
		 * @param connectedBody The connected body.
		 * @param connectedAnchor The connected body's frame, relative to its origin.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 */
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		/**
		 * @brief Limits the swing to a round cone.
		 * @param halfAngle How far the x axes may tilt apart in any direction, in radians.
		 * @param limitCompliance The limit's inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limit, from 0 to 1.
		 */
		void SetSwingLimit(float halfAngle, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			SetSwingLimits(-halfAngle, halfAngle, -halfAngle, halfAngle, limitCompliance, restitution);
		}

		/**
		 * @brief Limits the swing with separate bounds in each direction, like a shoulder that lifts far forward but little backward.
		 * @param yMin The lower swing limit about y, in radians.
		 * @param yMax The upper swing limit about y, in radians.
		 * @param zMin The lower swing limit about z, in radians.
		 * @param zMax The upper swing limit about z, in radians.
		 * @param limitCompliance The limits' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limits, from 0 to 1.
		 */
		void SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			swingYMin = { true, restitution, yMin, limitCompliance };
			swingYMax = { true, restitution, yMax, limitCompliance };
			swingZMin = { true, restitution, zMin, limitCompliance };
			swingZMax = { true, restitution, zMax, limitCompliance };
		}

		/**
		 * @brief Limits the twist about the x axis.
		 * @param min The lowest twist, in radians.
		 * @param max The highest twist, in radians.
		 * @param limitCompliance The limits' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limits, from 0 to 1.
		 */
		void SetTwistLimit(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			twistMin = { true, restitution, min, limitCompliance };
			twistMax = { true, restitution, max, limitCompliance };
		}

		/** @brief Gets the main body. */
		RigidbodyHandle GetBody() const { return body; }

		/** @brief Gets the main body's frame, relative to its origin. */
		const Math::Pose& GetAnchor() const { return anchor; }

		/** @brief Gets the connected body, or an invalid handle for the world. */
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }

		/** @brief Gets the connected body's frame, relative to its origin, or the world frame in world space. */
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }

		/** @brief Gets the inverse stiffness. */
		float GetCompliance() const { return compliance; }
	};
}