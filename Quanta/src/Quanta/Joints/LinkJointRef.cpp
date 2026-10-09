#include "qtpch.h"
#include "LinkJointRef.h"


#include <Quanta/Joints/JointCollection.h>

namespace Quanta
{

	void* LinkJointReference::GetInternalLinkJoint()
	{
		const JointMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];

		return nullptr;
	}
	
	LinkJointReference::LinkJointReference(JointHandle handle, JointCollection& collection)
		: handle(handle), collection(&collection)
	{}
}
