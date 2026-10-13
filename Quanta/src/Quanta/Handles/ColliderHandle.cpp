#include "qtpch.h"
#include "ColliderHandle.h"

Quanta::ColliderHandle::ColliderHandle()
{}

Quanta::ColliderHandle::ColliderHandle(int val)
{
	this->value = val;
}

Quanta::ColliderHandle::operator int() const
{
	return this->value;
}

bool Quanta::ColliderHandle::operator==(const ColliderHandle& other) const
{
	return this->value == other.value;
}

bool Quanta::ColliderHandle::operator!=(const ColliderHandle& other) const
{
	return this->value != other.value;
}