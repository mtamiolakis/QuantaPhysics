#include "qtpch.h"
#include "IdPool.h"

IdPool::IdPool()
{
	currId = 0;
	availableIds = {};
}

inline int IdPool::Get()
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

inline void IdPool::Release(int id)
{
	availableIds.push(id);
}

void IdPool::Clear()
{
	std::queue<int> empty;
	std::swap(availableIds, empty);
	currId = 0;
}