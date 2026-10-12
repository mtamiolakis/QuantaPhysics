#include "qtpch.h"
#include "RigidbodyHandle.h"

Quanta::RigidbodyHandle::RigidbodyHandle(int val)
{
	this->value = val;
}

Quanta::RigidbodyHandle::operator int() const
{
	return this->value;
}

bool Quanta::RigidbodyHandle::operator==(const RigidbodyHandle& other) const
{
	return this->value == other.value;
}

bool Quanta::RigidbodyHandle::operator!=(const RigidbodyHandle& other) const
{
	return this->value != other.value;
}