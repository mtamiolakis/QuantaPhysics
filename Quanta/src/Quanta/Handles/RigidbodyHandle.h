#pragma once

#include <qtpch.h>

class RigidbodyHandle
{
public:
	int value;

	RigidbodyHandle(int);
	~RigidbodyHandle();


	operator int() const;
	bool operator==(const RigidbodyHandle&);
	bool operator!=(const RigidbodyHandle&);
};