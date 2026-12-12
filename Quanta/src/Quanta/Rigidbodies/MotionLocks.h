#pragma once

namespace Quanta
{
	/**
	 * @brief The world axes a rigidbody can't move along or rotate around, for example to keep a body in a 2D plane.
	 *
	 * Locks apply at the center of mass.
	 * @ingroup Rigidbodies
	 */
	struct MotionLocks
	{
		bool linearX = false;	///< Can't move along the world X axis.
		bool linearY = false;	///< Can't move along the world Y axis.
		bool linearZ = false;	///< Can't move along the world Z axis.

		bool angularX = false;	///< Can't rotate around the world X axis.
		bool angularY = false;	///< Can't rotate around the world Y axis.
		bool angularZ = false;	///< Can't rotate around the world Z axis.
	};
}