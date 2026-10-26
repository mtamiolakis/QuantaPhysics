#pragma once

#include <stdint.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	struct LinkJointDescription
	{
	public:
		enum class LinkJointType
		{
			RigidWorld, SoftWorld, RigidRigid, SoftSoft, SoftRigid
		};

	private:
		LinkJointDescription::LinkJointType jointType;

		SoftbodyHandle softbody;
		int softbodyParticleIndex;
		SoftbodyHandle connectedSoftbody;
		int connectedSoftbodyParticleIndex;


		RigidbodyHandle rigidbody;
		Math::Vector3 anchor;
		RigidbodyHandle connectedRigidbody;
		Math::Vector3 connectedAnchor;

	public:


		float length = 1.0f;
		float compliance = 0.0f;
		float damping = 5.0f;
		bool enableCollision = false; // Should the two bodies of the constraint collide?

		/// <summary>
		/// Creates a link between a rigidbody and a world position.
		/// </summary>
		/// <param name="body">The body.</param>
		/// <param name="anchor">The local anchor of the body.</param>
		/// <param name="worldAnchor">The world position.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length, float damping = 5.0f)
			: softbody(0), softbodyParticleIndex(0), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(body), anchor(anchor),
			connectedRigidbody(0), connectedAnchor(worldAnchor), jointType(LinkJointType::RigidWorld), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between two rigidbodies.
		/// </summary>
		/// <param name="body">The body.</param>
		/// <param name="anchor">The body's local anchor.</param>
		/// <param name="connectedBody">The connected body.</param>
		/// <param name="connectedAnchor">The connected body's local anchor.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length, float damping = 5.0f)
			: softbody(0), softbodyParticleIndex(0), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(body), anchor(anchor),
			connectedRigidbody(connectedBody), connectedAnchor(connectedAnchor), jointType(LinkJointType::RigidRigid), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between a softbody and a world position.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The particle of the softbody.</param>
		/// <param name="worldAnchor">The world position.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const Math::Vector3& worldAnchor, float length, float damping = 5.0f)
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(0), anchor(),
			connectedRigidbody(0), connectedAnchor(worldAnchor), jointType(LinkJointType::SoftWorld), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between two softbodies.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The softbody's particle index.</param>
		/// <param name="connectedBody">The connected softbody.</param>
		/// <param name="connectedParticleIndex">The connected softbody's particle index.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const SoftbodyHandle connectedBody, const int connectedParticleIndex, float length, float damping = 5.0f)
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(connectedBody), connectedSoftbodyParticleIndex(connectedParticleIndex), rigidbody(0), anchor(),
			connectedRigidbody(0), connectedAnchor(), jointType(LinkJointType::SoftSoft), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between a softbody and a rigidbody.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The softbody's particle index.</param>
		/// <param name="connectedBody">The connected rigidbody.</param>
		/// <param name="connectedAnchor">The connected rigidbody local anchor.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length, float damping = 5.0f)
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(0), anchor(),
			connectedRigidbody(connectedBody), connectedAnchor(connectedAnchor), jointType(LinkJointType::SoftRigid), length(length), damping(damping)
		{}

		LinkJointType GetJointType() const
		{
			return jointType;
		}

		SoftbodyHandle GetSoftbody() const
		{
			return softbody;
		}

		int GetParticleIndex() const
		{
			return softbodyParticleIndex;
		}

		SoftbodyHandle GetConnectedSoftbody() const
		{
			return connectedSoftbody;
		}

		int GetConnectedParticleIndex() const
		{
			return connectedSoftbodyParticleIndex;
		}

		RigidbodyHandle GetRigidbody() const
		{
			return rigidbody;
		}

		Math::Vector3 GetAnchor() const
		{
			return anchor;
		}

		RigidbodyHandle GetConnectedRigidbody() const
		{
			return connectedRigidbody;
		}

		Math::Vector3 GetConnectedAnchor() const
		{
			return connectedAnchor;
		}
	};
}