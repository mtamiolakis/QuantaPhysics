#pragma once

#include <cstddef>

namespace Quanta
{
	// How the awake rigid contacts were coloured in the last step.
	struct SolverColourStats
	{
		int colours = 0;
		size_t items = 0;
		size_t serialItems = 0;      // Contacts that fit no colour
		size_t largestColour = 0;
	};
}