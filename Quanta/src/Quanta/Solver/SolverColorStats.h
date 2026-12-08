#pragma once

#include <cstddef>

namespace Quanta
{
	// How the awake rigid contacts were colored in the last step.
	struct SolverColorStats
	{
		int colors = 0;
		size_t items = 0;
		size_t serialItems = 0;      // Contacts that fit no color
		size_t largestColor = 0;
	};
}