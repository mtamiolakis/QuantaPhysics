#include "qtpch.h"

#include "SoftbodySet.h"

Quanta::SoftbodySet::SoftbodySet(int expectedBodyCount)
	:bodies(), indexToHandle()
{
	bodies.reserve(expectedBodyCount);
	indexToHandle.reserve(expectedBodyCount);
}

uint32_t Quanta::SoftbodySet::Size()
{
	return bodies.size();
}
