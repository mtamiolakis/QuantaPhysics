#pragma once

#include <cstdint>
#include <Quanta/Diagnostics/Assert.h>
#include <utility>

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	/**
	 * @brief One end of a distance joint: a point in the world, a point on a rigidbody, or a softbody particle.
	 * @ingroup JointDescriptions
	 */
	struct DistanceJointEnd
	{
		/** @brief What the end is attached to. */
		enum class Kind : uint8_t
		{
			World,		///< A point in the world.
			Rigidbody,	///< A point on a rigidbody.
			Particle	///< A softbody particle.
		};

		Kind kind = Kind::World;			///< What the end is attached to.
		RigidbodyHandle rigidbody = -1;		///< The rigidbody, for a rigidbody end.
		SoftbodyHandle softbody = -1;		///< The softbody, for a particle end.
		int particle = -1;					///< The particle's index in its softbody, for a particle end.
		Math::Vector3 anchor = Math::Vector3::Zero();	///< The point: relative to the body's origin for a rigidbody end, in world space for a world end. Unused for a particle end.

		/**
		 * @brief Creates an end at a point in the world.
		 * @param point The point, in world space.
		 */
		static DistanceJointEnd World(const Math::Vector3& point)
		{
			DistanceJointEnd end;
			end.kind = Kind::World;
			end.anchor = point;
			return end;
		}

		/**
		 * @brief Creates an end at a point on a rigidbody.
		 * @param body The rigidbody.
		 * @param anchor The point, relative to the body's origin.
		 */
		static DistanceJointEnd Rigidbody(RigidbodyHandle body, const Math::Vector3& anchor)
		{
			DistanceJointEnd end;
			end.kind = Kind::Rigidbody;
			end.rigidbody = body;
			end.anchor = anchor;
			return end;
		}

		/**
		 * @brief Creates an end at a softbody particle.
		 * @param body The softbody.
		 * @param particleIndex The particle's index in the softbody.
		 */
		static DistanceJointEnd Particle(SoftbodyHandle body, int particleIndex)
		{
			DistanceJointEnd end;
			end.kind = Kind::Particle;
			end.softbody = body;
			end.particle = particleIndex;
			return end;
		}
	};

	/**
	 * @brief Describes a distance joint: keeps two ends between a min and a max distance.
	 *
	 * It makes a rod (min = max), a spring (min = max, with compliance), a rope (min = 0) or a pin (min = max = 0).
	 * Either end can be a rigidbody point, a particle or a point in the world, but not both ends the world.
	 * Pass it to PhysicsWorld::AddDistanceJoint.
	 * @ingroup JointDescriptions
	 */
	struct DistanceJointDescription
	{
	private:
		DistanceJointEnd end;
		DistanceJointEnd connectedEnd;

	public:
		float minDistance = 1.0f;		///< The shortest distance allowed.
		float maxDistance = 1.0f;		///< The longest distance allowed.
		float compliance = 0.0f;		///< The inverse stiffness. 0 is rigid; higher values act like a spring.
		float damping = 5.0f;			///< Damps the motion along the joint while it holds, not while a rope hangs slack.
		bool enableCollision = false;	///< Whether the two ends' bodies collide with each other while joined. A particle end counts as its whole softbody.

		float breakForce = FLT_MAX;		///< The force above which the joint reports a break. Never by default.
		float breakTorque = FLT_MAX;	///< The torque above which the joint reports a break. Never by default.

		/**
		 * @brief Describes a joint between any two ends.
		 *
		 * A body is always the main end: if `end` is the world, or a rigidbody joined to a particle, the ends are swapped.
		 *
		 * @param end The main end.
		 * @param connectedEnd The connected end.
		 * @param length The distance to keep. Sets both min and max.
		 * @pre At least one end isn't the world.
		 */
		DistanceJointDescription(const DistanceJointEnd& end, const DistanceJointEnd& connectedEnd, float length)
			: end(end), connectedEnd(connectedEnd), minDistance(length), maxDistance(length)
		{
			QT_ASSERT(end.kind != DistanceJointEnd::Kind::World || connectedEnd.kind != DistanceJointEnd::Kind::World, "A distance joint needs at least one body end");

			const bool swap = end.kind == DistanceJointEnd::Kind::World
				|| (end.kind == DistanceJointEnd::Kind::Rigidbody && connectedEnd.kind == DistanceJointEnd::Kind::Particle);
			if (swap)
				std::swap(this->end, this->connectedEnd);
		}

		/**
		 * @brief Describes a joint between a rigidbody and a point in the world.
		 * @param body The rigidbody.
		 * @param anchor The point on the body, relative to its origin.
		 * @param worldAnchor The point in the world, in world space.
		 * @param length The distance to keep. Sets both min and max.
		 */
		DistanceJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Rigidbody(body, anchor), DistanceJointEnd::World(worldAnchor), length)
		{}

		/**
		 * @brief Describes a joint between two rigidbodies.
		 * @param body The main body.
		 * @param anchor The point on the main body, relative to its origin.
		 * @param connectedBody The connected body.
		 * @param connectedAnchor The point on the connected body, relative to its origin.
		 * @param length The distance to keep. Sets both min and max.
		 */
		DistanceJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Rigidbody(body, anchor), DistanceJointEnd::Rigidbody(connectedBody, connectedAnchor), length)
		{}

		/**
		 * @brief Describes a joint between a softbody particle and a point in the world.
		 * @param body The softbody.
		 * @param particleIndex The particle's index in the softbody.
		 * @param worldAnchor The point in the world, in world space.
		 * @param length The distance to keep. Sets both min and max.
		 */
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const Math::Vector3& worldAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::World(worldAnchor), length)
		{}

		/**
		 * @brief Describes a joint between a softbody particle and a rigidbody.
		 * @param body The softbody.
		 * @param particleIndex The particle's index in the softbody.
		 * @param connectedBody The rigidbody.
		 * @param connectedAnchor The point on the rigidbody, relative to its origin.
		 * @param length The distance to keep. Sets both min and max.
		 */
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::Rigidbody(connectedBody, connectedAnchor), length)
		{}

		/**
		 * @brief Describes a joint between two softbody particles, of the same body or of two.
		 * @param body The main softbody.
		 * @param particleIndex The particle's index in the main softbody.
		 * @param connectedBody The connected softbody.
		 * @param connectedParticleIndex The particle's index in the connected softbody.
		 * @param length The distance to keep. Sets both min and max.
		 */
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const SoftbodyHandle connectedBody, const int connectedParticleIndex, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::Particle(connectedBody, connectedParticleIndex), length)
		{}

		/** @brief Makes the joint a rod, or a spring with compliance, of this length. Sets both min and max. */
		void SetLength(float length)
		{
			minDistance = length;
			maxDistance = length;
		}

		/**
		 * @brief Lets the distance move freely between min and max. A rope is `SetRange(0, length)`.
		 * @pre `min <= max`.
		 */
		void SetRange(float min, float max)
		{
			QT_ASSERT(min <= max, "The minimum distance is larger than the maximum");
			minDistance = min;
			maxDistance = max;
		}

		/** @brief Gets the main end. */
		const DistanceJointEnd& GetEnd() const { return end; }

		/** @brief Gets the connected end. */
		const DistanceJointEnd& GetConnectedEnd() const { return connectedEnd; }
	};
}
