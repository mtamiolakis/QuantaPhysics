#pragma once

#include "QUANTA_API.h"

namespace Quanta {
	struct QUANTA_API ShapeHandle
	{
	public:
		int value;

		ShapeHandle(int val);

		operator int() const;

		bool operator==(const ShapeHandle& other) const;

		bool operator!=(const ShapeHandle& other) const;
	};
}