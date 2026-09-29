#pragma once

#include "QUANTA_API.h"

namespace Quanta {

	struct QUANTA_API SoftbodyHandle
	{
	public:
		int value;

		SoftbodyHandle(int);

		operator int() const;
		bool operator==(const SoftbodyHandle&) const;
		bool operator!=(const SoftbodyHandle&) const;
	};
}