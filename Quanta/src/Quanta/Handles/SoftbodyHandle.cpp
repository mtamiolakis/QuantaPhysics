#include "qtpch.h"
#include "SoftbodyHandle.h"

SoftBodyHandle::SoftBodyHandle(int val)
{
	this->value = val;
}

SoftBodyHandle::~SoftBodyHandle()
{}

inline SoftBodyHandle::operator int() const
{
	return this->value;
}

inline bool SoftBodyHandle::operator==(const SoftBodyHandle& other)
{
	return this->value == other.value;
}

bool SoftBodyHandle::operator!=(const SoftBodyHandle& other)
{
	return this->value != other.value;
}