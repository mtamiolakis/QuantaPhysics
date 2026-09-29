#include "qtpch.h"
#include "SoftbodyReference.h"

Quanta::SoftbodyReference::SoftbodyReference(SoftbodyHandle handle, const SoftbodyCollection& softbodyCollection) :
	handle(handle), softbodyCollection(softbodyCollection)
{
	
}

inline Quanta::SoftbodyHandle Quanta::SoftbodyReference::GetHandle() const
{
	return handle;
}

inline const Quanta::SoftbodyMemoryLocation& Quanta::SoftbodyReference::GetMemoryLocation() const
{
	return softbodyCollection.handleToMemoryLocation[handle];
}
