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

// Gets an available id from the pool.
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

// Releases an id back to the pool.
inline void Quanta::Collections::IdPool::Release(const int id)
{
	availableIds.push(id);
}


// Gets if an id is used. Warning: Slow!
inline bool Quanta::Collections::IdPool::IsIdUsed(const int id) const
{
	if (id >= currId)
	{
		return false;
	}

	// Create a copy of the original queue
	std::queue<int> temp(availableIds);

	// Traverse the copied queue
	while (!temp.empty())
	{
		// In the available queue? not used
		if (temp.front() == id)
			return false;
		temp.pop();
	}

	return true;
}

// Clears the idPool.
void Quanta::Collections::IdPool::Clear()
{
	std::queue<int> empty;
	std::swap(availableIds, empty);
	currId = 0;
}