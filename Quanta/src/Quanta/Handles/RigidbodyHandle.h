#pragma once

#include "QUANTA_API.h"

namespace Quanta {
	struct QUANTA_API RigidbodyHandle
	{
	public:
		int value;

		RigidbodyHandle(int);
		~RigidbodyHandle();


		operator int() const;
		bool operator==(const RigidbodyHandle&);
		bool operator!=(const RigidbodyHandle&);
	};
}