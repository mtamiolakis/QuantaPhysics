#include "qtpch.h"
#include "SoftbodyHandle.h"

Quanta::SoftBodyHandle::SoftBodyHandle(int val)
{
	this->value = val;
}

Quanta::SoftBodyHandle::~SoftBodyHandle()
{}

inline Quanta::SoftBodyHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::SoftBodyHandle::operator==(const SoftBodyHandle& other)
{
	return this->value == other.value;
}

bool Quanta::SoftBodyHandle::operator!=(const SoftBodyHandle& other)
{
	return this->value != other.value;
}