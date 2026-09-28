#include "qtpch.h"
#include "RigidbodyHandle.h"

Quanta::RigidbodyHandle::RigidbodyHandle(int val)
{
	this->value = val;
}

Quanta::RigidbodyHandle::~RigidbodyHandle()
{}

Quanta::RigidbodyHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::RigidbodyHandle::operator==(const RigidbodyHandle& other)
{
	return this->value == other.value;
}

bool Quanta::RigidbodyHandle::operator!=(const RigidbodyHandle& other)
{
	return this->value != other.value;
}