#pragma once

#include "QUANTA_API.h"

namespace Quanta {
	struct QUANTA_API RigidbodyHandle
	{
	public:
		int value;

		RigidbodyHandle(int);

		operator int() const;
		bool operator==(const RigidbodyHandle&) const;
		bool operator!=(const RigidbodyHandle&) const;
	};
}