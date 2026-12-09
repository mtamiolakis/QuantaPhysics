#pragma once

#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/JointHandle.h>

namespace Quanta
{
	/**
	 * @brief A joint whose force or torque went over its break limit in the last step.
	 *
	 * The joint isn't removed. Remove it with PhysicsWorld::RemoveJoint if needed.
	 * @ingroup Joints Events
	 */
	struct JointBreakEvent
	{
		JointHandle joint;	///< The joint that broke.
	};

	/**
	 * @brief The joint events of the last step. Valid until the next step.
	 * @ingroup Joints Events
	 */
	struct JointEvents
	{
		Collections::Span<JointBreakEvent> breaks;	///< The joints that broke.
	};
}