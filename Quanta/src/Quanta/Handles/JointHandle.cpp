#include "qtpch.h"
#include "JointHandle.h"

Quanta::JointHandle::JointHandle(int val)
{
	this->value = val;
}

Quanta::JointHandle::~JointHandle()
{}

Quanta::JointHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::JointHandle::operator==(const JointHandle& other)
{
	return this->value == other.value;
}

bool Quanta::JointHandle::operator!=(const JointHandle& other)
{
	return this->value != other.value;
}