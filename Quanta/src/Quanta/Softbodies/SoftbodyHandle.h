#pragma once

#include "QUANTA_API.h"

namespace Quanta {

	struct QUANTA_API SoftbodyHandle
	{
	public:
		int value;

		SoftbodyHandle(int);
		~SoftbodyHandle();

		operator int() const;
		bool operator==(const SoftbodyHandle&);
		bool operator!=(const SoftbodyHandle&);
	};
}