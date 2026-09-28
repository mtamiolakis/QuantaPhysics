#include "qtpch.h"
#include "IdPool.h"

Quanta::Collections::IdPool::IdPool()
{
	currId = 0;
	availableIds = {};
}

Quanta::Collections::IdPool::~IdPool()
{
}

inline int Quanta::Collections::IdPool::Get()
{
	// We always return the oldest available id to reduce the possibility
	// of the user having identical stale ids.
	if (!availableIds.empty())
	{
		int id = availableIds.front();
		availableIds.pop();
		return id;
	}

	return currId++;
}

inline void Quanta::Collections::IdPool::Release(int id)
{
	availableIds.push(id);
}

void Quanta::Collections::IdPool::Clear()
{
	std::queue<int> empty;
	std::swap(availableIds, empty);
	currId = 0;
}