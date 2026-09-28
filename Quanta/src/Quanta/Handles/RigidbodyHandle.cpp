#include "qtpch.h"
#include "RigidbodyHandle.h"

RigidbodyHandle::RigidbodyHandle(int val)
{
	this->value = val;
}

RigidbodyHandle::~RigidbodyHandle()
{}

RigidbodyHandle::operator int() const
{
	return this->value;
}

inline bool RigidbodyHandle::operator==(const RigidbodyHandle& other)
{
	return this->value == other.value;
}

bool RigidbodyHandle::operator!=(const RigidbodyHandle& other)
{
	return this->value != other.value;
}