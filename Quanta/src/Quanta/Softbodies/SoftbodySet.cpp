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

inline uint32_t Quanta::SoftbodySet::Add(const SoftbodyDescription& desc, Quanta::Math::Pose pose, SoftbodyHandle handle)
{
	uint32_t index = indexToHandle.size();

	bodies.push_back(Softbody(desc, pose));
	indexToHandle.push_back(handle);

	return index;
}

inline void Quanta::SoftbodySet::Clear()
{
	bodies.clear();
	indexToHandle.clear();
}
