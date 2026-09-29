#include "qtpch.h"
#include "SoftbodyHandle.h"

Quanta::SoftbodyHandle::SoftbodyHandle(int val)
{
	this->value = val;
}

Quanta::SoftbodyHandle::~SoftbodyHandle()
{}

inline Quanta::SoftbodyHandle::operator int() const
{
	return this->value;
}

inline bool Quanta::SoftbodyHandle::operator==(const SoftbodyHandle& other)
{
	return this->value == other.value;
}

bool Quanta::SoftbodyHandle::operator!=(const SoftbodyHandle& other)
{
	return this->value != other.value;
}