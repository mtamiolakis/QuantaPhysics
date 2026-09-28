#pragma once

#include <qtpch.h>

struct SoftBodyHandle
{
public:
	int value;

	SoftBodyHandle(int);
	~SoftBodyHandle();

	operator int() const;
	bool operator==(const SoftBodyHandle&);
	bool operator!=(const SoftBodyHandle&);
};

