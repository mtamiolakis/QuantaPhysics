#pragma once

#include <qtpch.h>

class StaticHandle
{
public:
	int value;

	StaticHandle(int);
	~StaticHandle();


	operator int() const;
	bool operator==(const StaticHandle&);
	bool operator!=(const StaticHandle&);
};