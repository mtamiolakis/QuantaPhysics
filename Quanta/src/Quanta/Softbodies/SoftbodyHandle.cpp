#include "qtpch.h"

#include "SoftbodyHandle.h"

Quanta::SoftbodyHandle::SoftbodyHandle(int val)
	: value(val)
{
}

inline Quanta::SoftbodyHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::SoftbodyHandle::operator==(const SoftbodyHandle& other) const
{
	return this->value == other.value;
}

bool Quanta::SoftbodyHandle::operator!=(const SoftbodyHandle& other) const
{
	return this->value != other.value;
}