#include "qtpch.h"
#include "StaticHandle.h"


Quanta::StaticHandle::StaticHandle(int val)
{
	this->value = val;
}

Quanta::StaticHandle::~StaticHandle()
{}

Quanta::StaticHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::StaticHandle::operator==(const StaticHandle& other)
{
	return this->value == other.value;
}

bool Quanta::StaticHandle::operator!=(const StaticHandle& other)
{
	return this->value != other.value;
}