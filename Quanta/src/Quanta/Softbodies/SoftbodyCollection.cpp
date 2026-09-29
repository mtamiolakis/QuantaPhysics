#include "qtpch.h"
#include "SoftbodyCollection.h"

Quanta::SoftbodyCollection::SoftbodyCollection(int expectedBodyCount)
{
	idPool = {};
	handleToMemoryLocation = {};
	handleToMemoryLocation.reserve(expectedBodyCount);

	// For now use 1 set. In the future we will create another one for sleeping bodies.
	bodySets = {};
	bodySets.push_back(Quanta::SoftbodySet(expectedBodyCount));
}

const Quanta::SoftbodySet& Quanta::SoftbodyCollection::GetActiveSet() const
{
	return bodySets[0];
}

Quanta::SoftbodyHandle Quanta::SoftbodyCollection::Add(const SoftbodyDescription& desc)
{
	return SoftbodyHandle(0);
}

void Quanta::SoftbodyCollection::Remove(const SoftbodyHandle& handle)
{

}
