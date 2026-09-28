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

		void Release(int);

		void Clear();
	};
}