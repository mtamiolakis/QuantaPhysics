#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	enum class JointType : uint16_t
	{
		LinkSoftWorld,
		LinkSoftSoft,
		LinkRigidWorld,
		LinkRigidRigid,
		LinkSoftRigid,
	};

	struct LinkJoint_SoftWorld
	{
		SoftbodyHandle body;
		int pIndex;

		Math::Vector3 worldAnchor;

		float length;
		float compliance;
	};

	struct LinkJoint_SoftSoft
	{
		SoftbodyHandle bodyA;
		int pIndexA;

		SoftbodyHandle bodyB;
		int pIndexB;

		float length;
		float compliance;
	};

	struct LinkJoint_RigidWorld
	{
		RigidbodyHandle body;
		Math::Vector3 anchor;

		Math::Vector3 worldAnchor;

		float length;
		float compliance;
	};

	struct LinkJoint_RigidRigid
	{
		RigidbodyHandle bodyA;
		Math::Vector3 localAnchorA;

		RigidbodyHandle bodyB;
		Math::Vector3 localAnchorB;

		float length;
		float compliance;
	};

	struct LinkJoint_RigidSoft
	{
		RigidbodyHandle rb;
		Math::Vector3 localAnchorRb;

		SoftbodyHandle sb;
		int pIndexSb;

		float length;
		float compliance;
	};
}