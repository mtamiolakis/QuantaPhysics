#pragma once

#include "QUANTA_API.h"

#include <queue>

namespace Quanta::Collections{
	class QUANTA_API IdPool
	{
	private:
		int currId;
		std::queue<int> availableIds;

	public:
		IdPool();
		~IdPool();

		int Get();

		void Release(const int);

		// Gets if an id is used. Warning: Slow!
		bool IsIdUsed(const int id) const;

		void Clear();
	};
}