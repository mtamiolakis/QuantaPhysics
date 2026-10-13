#pragma once

#include "QUANTA_API.h"

namespace Quanta {
	struct QUANTA_API ColliderHandle
	{
	public:
		int value;

		ColliderHandle();
		ColliderHandle(int);

		operator int() const;
		bool operator==(const ColliderHandle&) const;
		bool operator!=(const ColliderHandle&) const;
	};
}