#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>

namespace Quanta
{
	struct DistanceJointSettings;

	// Reads and changes a distance joint while it's in the world: any of its variants, rigid or soft on either end.
	// Each end is described by a DistanceJointEnd. Distances in metres.
	class QUANTA_API DistanceJointRef : public JointRefBase
	{
	public:
		DistanceJointRef();

		DistanceJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		// Is the handle valid (the joint exists and is a distance joint)?
		bool IsValid() const override;

		// The internal variant: DistanceRigidRigid, DistanceParticleRigid or DistanceParticleParticle.
		JointType GetType() const override;

		// ---- Connection ----

		/// <summary>
		/// Gets the main end of the joint: a particle or a rigidbody point.
		/// </summary>
		/// <returns>The main end. A rigidbody end's anchor is relative to the body's origin.</returns>
		DistanceJointEnd GetEnd() const;

		/// <summary>
		/// Gets the connected end of the joint: a particle, a rigidbody point or a point in the world.
		/// </summary>
		/// <returns>The connected end. A rigidbody end's anchor is relative to the body's origin; a world end's is in world space.</returns>
		DistanceJointEnd GetConnectedEnd() const;

		/// <summary>
		/// Moves the main end's anchor. Only for a rigidbody end: a particle end has no anchor.
		/// </summary>
		/// <param name="anchor">The anchor relative to the body's origin.</param>
		void SetAnchor(const Math::Vector3& anchor) const;

		/// <summary>
		/// Moves the connected end's anchor. Only for a rigidbody or world end: a particle end has no anchor.
		/// </summary>
		/// <param name="anchor">The anchor relative to the body's origin, or in world space for a world end.</param>
		void SetConnectedAnchor(const Math::Vector3& anchor) const;

		// ---- Parameters ----
		float GetMinDistance() const;
		void SetMinDistance(float distance) const;
		float GetMaxDistance() const;
		void SetMaxDistance(float distance) const;

		// A rod or a spring of this length (min = max).
		void SetLength(float length) const;

		// Free between min and max: a rope is SetRange(0, length).
		void SetRange(float min, float max) const;

		float GetCompliance() const;
		void SetCompliance(float compliance) const;
		float GetDamping() const;                    // along the joint, while it's holding
		void SetDamping(float damping) const;

		// false: the two ends' bodies don't collide while joined (the whole softbody, for a particle end).
		void SetCollisionEnabled(bool enabled) const;

		// ---- State read-outs ----

		/// <summary>
		/// Gets the current distance between the two ends.
		/// </summary>
		/// <returns>The distance in metres.</returns>
		float GetDistance() const;

		/// <summary>
		/// Gets how far the distance is outside [min, max].
		/// </summary>
		/// <returns>The distance in metres beyond the nearest end of the range: 0 when the joint holds.</returns>
		float GetRangeError() const;

		// ---- Limit status ----

		/// <summary>
		/// Gets if the joint is holding at its min distance (pushed together as far as allowed).
		/// </summary>
		/// <returns>true if the distance is at or below the min distance.</returns>
		bool IsAtMinDistance() const;

		/// <summary>
		/// Gets if the joint is holding at its max distance (pulled apart as far as allowed, e.g. a taut rope).
		/// </summary>
		/// <returns>true if the distance is at or above the max distance.</returns>
		bool IsAtMaxDistance() const;

	private:
		DistanceJointSettings& GetSettings() const;

		// An end's world position.
		Math::Vector3 WorldPosition(const DistanceJointEnd& end) const;

		void WakeAffectedBodies() const;
	};
}
