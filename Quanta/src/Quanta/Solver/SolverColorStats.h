#pragma once

#include <cstddef>

namespace Quanta
{
	/**
	 * @brief How the awake rigid contacts were grouped for the parallel solve in the last step. See PhysicsWorld::GetSolverColorStats.
	 *
	 * Contacts in the same color share no body, so each color is solved in parallel.
	 * @ingroup Debugging
	 */
	struct SolverColorStats
	{
		int colors = 0;				///< The number of colors.
		size_t items = 0;			///< The number of contacts, in the colors and the serial group.
		size_t serialItems = 0;		///< The contacts that fit no color, solved one by one.
		size_t largestColor = 0;	///< The number of contacts in the largest color.
	};
}