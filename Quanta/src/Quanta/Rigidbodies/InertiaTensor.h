#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	/**
	 * @brief A rigidbody's inertia: how hard it is to rotate around each axis.
	 * @ingroup Rigidbodies
	 */
	struct InertiaTensor
	{
		Math::Vector3 inertiaTensor;				///< The moments of inertia around the center of mass, with the mass included.
		Math::Quaternion inertiaTensorRotation;		///< The rotation of the inertia's axes, relative to the body.
	};
}