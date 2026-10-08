#include "qtpch.h"

#include "SoftbodyHandle.h"

Quanta::SoftbodyHandle::SoftbodyHandle(int val)
	: value(val)
{
}

int Quanta::SoftbodyHandle::GetIndex() const
{
	// TODO: If needed implement generation counter
	// to identify stale handles belonging to removed bodies.
	return (int)value;
}

inline Quanta::SoftbodyHandle::operator int() const
{
	return this->GetIndex();
}

inline bool Quanta::SoftbodyHandle::operator==(const SoftbodyHandle& other) const
{
	return this->value == other.value;
}

bool Quanta::SoftbodyHandle::operator!=(const SoftbodyHandle& other) const
{
	return this->value != other.value;
}