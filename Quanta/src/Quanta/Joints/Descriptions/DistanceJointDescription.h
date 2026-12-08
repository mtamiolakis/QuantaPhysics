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
	// One end of a distance joint: the world, a point on a rigidbody, or a particle of a softbody.
	struct DistanceJointEnd
	{
		enum class Kind : uint8_t { World, Rigidbody, Particle };

		Kind kind = Kind::World;
		RigidbodyHandle rigidbody = -1;    // Kind::Rigidbody
		SoftbodyHandle softbody = -1;      // Kind::Particle
		int particle = -1;                 // Kind::Particle
		Math::Vector3 anchor = Math::Vector3::Zero();   // Rigidbody: relative to the body's origin. World: in world space. Particle: unused

		static DistanceJointEnd World(const Math::Vector3& point)
		{
			DistanceJointEnd end;
			end.kind = Kind::World;
			end.anchor = point;
			return end;
		}

		static DistanceJointEnd Rigidbody(RigidbodyHandle body, const Math::Vector3& anchor)
		{
			DistanceJointEnd end;
			end.kind = Kind::Rigidbody;
			end.rigidbody = body;
			end.anchor = anchor;
			return end;
		}

		static DistanceJointEnd Particle(SoftbodyHandle body, int particleIndex)
		{
			DistanceJointEnd end;
			end.kind = Kind::Particle;
			end.softbody = body;
			end.particle = particleIndex;
			return end;
		}
	};

	// Keeps two points between a min and a max distance: a rod (min = max), a spring (min = max, with compliance),
	// a rope (min = 0) or a pin (min = max = 0). Either end can be a rigidbody point, a particle or a point in the world.
	struct DistanceJointDescription
	{
	private:
		DistanceJointEnd end;
		DistanceJointEnd connectedEnd;

	public:
		float minDistance = 1.0f;
		float maxDistance = 1.0f;
		float compliance = 0.0f;
		float damping = 5.0f;           // along the joint, while it's holding (not while a rope hangs slack)
		bool enableCollision = false;   // false: the two ends' bodies don't collide while joined (the whole softbody, for a particle end)

		// The joint reports a break above this force (N) or torque (N m). Never by default.
		float breakForce = FLT_MAX;
		float breakTorque = FLT_MAX;

		// Any two ends at 'length' apart. If 'end' is the world, or a rigidbody joined to a particle, the ends are swapped:
		// a body (a particle's softbody before a rigidbody) is always the main end.
		DistanceJointDescription(const DistanceJointEnd& end, const DistanceJointEnd& connectedEnd, float length)
			: end(end), connectedEnd(connectedEnd), minDistance(length), maxDistance(length)
		{
			QT_ASSERT(end.kind != DistanceJointEnd::Kind::World || connectedEnd.kind != DistanceJointEnd::Kind::World, "A distance joint needs at least one body end");

			const bool swap = end.kind == DistanceJointEnd::Kind::World
				|| (end.kind == DistanceJointEnd::Kind::Rigidbody && connectedEnd.kind == DistanceJointEnd::Kind::Particle);
			if (swap)
				std::swap(this->end, this->connectedEnd);
		}

		// A rigidbody and a world point. 'anchor' is relative to the body's origin.
		DistanceJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Rigidbody(body, anchor), DistanceJointEnd::World(worldAnchor), length)
		{}

		// Two rigidbodies. Each anchor is relative to its own body's origin.
		DistanceJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Rigidbody(body, anchor), DistanceJointEnd::Rigidbody(connectedBody, connectedAnchor), length)
		{}

		// A softbody particle and a world point.
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const Math::Vector3& worldAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::World(worldAnchor), length)
		{}

		// A softbody particle and a rigidbody. 'connectedAnchor' is relative to the rigidbody's origin.
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::Rigidbody(connectedBody, connectedAnchor), length)
		{}

		// Two softbody particles (of the same body or of two).
		DistanceJointDescription(const SoftbodyHandle body, const int particleIndex, const SoftbodyHandle connectedBody, const int connectedParticleIndex, float length)
			: DistanceJointDescription(DistanceJointEnd::Particle(body, particleIndex), DistanceJointEnd::Particle(connectedBody, connectedParticleIndex), length)
		{}

		// A rod or a spring of this length.
		void SetLength(float length)
		{
			minDistance = length;
			maxDistance = length;
		}

		// Free between min and max: a rope is SetRange(0, length).
		void SetRange(float min, float max)
		{
			QT_ASSERT(min <= max, "The minimum distance is larger than the maximum");
			minDistance = min;
			maxDistance = max;
		}

		const DistanceJointEnd& GetEnd() const { return end; }
		const DistanceJointEnd& GetConnectedEnd() const { return connectedEnd; }
	};
}
