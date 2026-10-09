#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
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
}