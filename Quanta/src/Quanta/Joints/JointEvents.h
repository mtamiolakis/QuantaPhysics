#pragma once

#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/JointHandle.h>

namespace Quanta
{
	// A joint whose force or torque reached its break limit in the last step.
	// Note that the joint is not removed automatically (the user must remove it manually, upon receiving the event, if needed).
	struct JointBreakEvent
	{
		JointHandle joint;
	};

	// The joint events of the last step.
	struct JointEvents
	{
		Collections::Span<JointBreakEvent> breaks;
	};
}