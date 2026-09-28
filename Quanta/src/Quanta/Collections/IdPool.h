#pragma once
#include <queue>

class IdPool
{
private:
	int currId;
	std::queue<int> availableIds;

public:
	IdPool();

	int Get();

	void Release(int);

	void Clear();
};