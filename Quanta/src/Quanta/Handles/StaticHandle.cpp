#include "qtpch.h"
#include "StaticHandle.h"


StaticHandle::StaticHandle(int val)
{
	this->value = val;
}

StaticHandle::~StaticHandle()
{}

StaticHandle::operator int() const
{
	return this->value;
}

inline bool StaticHandle::operator==(const StaticHandle& other)
{
	return this->value == other.value;
}

bool StaticHandle::operator!=(const StaticHandle& other)
{
	return this->value != other.value;
}