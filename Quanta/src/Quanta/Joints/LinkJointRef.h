#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointMemoryLocation.h>

namespace Quanta
{
	class JointCollection;      // forward declaration replaces the #include

	class QUANTA_API LinkJointReference
	{
		JointHandle handle;
		JointCollection* collection;
		void* GetInternalLinkJoint();
	
	public:
		LinkJointReference(JointHandle handle, JointCollection& collection);

	};
}