#pragma once

#include "QUANTA_API.h"

namespace Quanta 
{
	class QUANTA_API StaticHandle
	{
	public:
		int value;

		StaticHandle(int);
		~StaticHandle();


		operator int() const;
		bool operator==(const StaticHandle&);
		bool operator!=(const StaticHandle&);
	};
}