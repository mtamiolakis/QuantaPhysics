#pragma once

#include "QUANTA_API.h"

namespace Quanta {

	struct QUANTA_API SoftBodyHandle
	{
	public:
		int value;

		SoftBodyHandle(int);
		~SoftBodyHandle();

		operator int() const;
		bool operator==(const SoftBodyHandle&);
		bool operator!=(const SoftBodyHandle&);
	};
}