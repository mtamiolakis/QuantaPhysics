#pragma once

#include <Quanta/Math/Math.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace Quanta::Collections
{
	// A spatial hash of points (Teschner et al. 2003), stored densely (counting sort, as in Müller's Ten Minute Physics).
	// Space is cut into cubes of 'cellSize', and each cube is hashed to a slot of a fixed-size table, so no bounds are needed.
	// Points are identified by their index in the array given to Build(); what an index means is up to the caller.
	// Rebuild it whenever the points move: Build() is linear in the number of points.
	class UniformSpatialHashGrid
	{
	private:
		float cellSize = 1.0f;
		float invCellSize = 1.0f;

		uint32_t tableSize = 0;
		uint32_t pointCount = 0;

		std::vector<uint32_t> cellStart;
		std::vector<uint32_t> cellEntries;

		std::vector<uint32_t> pointSlot;

		// Removes duplicates within one query: a point is reported once even if several of the query's cells share its slot.
		std::vector<uint32_t> lastQuery;    // Per point: the number of the last query that reported it
		uint32_t queryNumber = 0;

		int CellCoordinate(float x) const
		{
			return (int)std::floor(x * invCellSize);
		}

		uint32_t Slot(int x, int y, int z) const
		{
			const int64_t h = (int64_t)((int64_t)x * 92837111) ^ (int64_t)((int64_t)y * 689287499) ^ (int64_t)((int64_t)z * 283923481);
			return (uint32_t)(std::llabs(h) % tableSize);
		}

		// Starts a query: increments the query number, clearing the marks when it wraps around.
		uint32_t BeginQuery()
		{
			if (++queryNumber == 0)
			{
				std::fill(lastQuery.begin(), lastQuery.end(), 0u);
				queryNumber = 1;
			}
			return queryNumber;
		}

	public:
		// Hashes 'count' points.
		void Build(const Math::Vector3* positions, uint32_t count, float newCellSize)
		{
			Build(positions, count, sizeof(Math::Vector3), newCellSize);
		}

		// Hashes 'count' points. The first point is at 'positions', and each next one 'strideBytes' after.
		// Created so that we can hash positions that are members of a struct like Particle for example.
		void Build(const Math::Vector3* positions, uint32_t count, size_t strideBytes, float newCellSize)
		{
			cellSize = newCellSize;
			invCellSize = 1.0f / newCellSize;
			pointCount = count;

			tableSize = 2 * count + 1;

			cellStart.assign(tableSize + 1, 0);
			cellEntries.resize(count);
			pointSlot.resize(count);
			if (lastQuery.size() < count)
				lastQuery.resize(count, 0);

			const uint8_t* bytes = reinterpret_cast<const uint8_t*>(positions);

			// 1. Count the points in each slot.
			for (uint32_t i = 0; i < count; i++)
			{
				const Math::Vector3& p = *reinterpret_cast<const Math::Vector3*>(bytes + i * strideBytes);
				pointSlot[i] = Slot(CellCoordinate(p.x), CellCoordinate(p.y), CellCoordinate(p.z));
				cellStart[pointSlot[i]]++;
			}

			// 2. Running sum: cellStart[s] becomes the end of slot s's entries.
			uint32_t sum = 0;
			for (uint32_t s = 0; s < tableSize; s++)
			{
				sum += cellStart[s];
				cellStart[s] = sum;
			}
			cellStart[tableSize] = sum;

			// 3. Fill from the back of each slot: afterwards cellStart[s] is its start.
			for (uint32_t i = 0; i < count; i++)
			{
				cellEntries[--cellStart[pointSlot[i]]] = i;
			}
		}

		float GetCellSize() const
		{
			return cellSize;
		}

		// Calls f(pointIndex) once for every point in the cells that the bounds cover.
		// Due to the nature of the table, the points are not guaranteed to be within the bounds given. 
		// Some may lie in other cells that share a slot, so the caller should test them.
		template <typename F>
		void Query(const Math::Bounds& bounds, F&& f)
		{
			if (pointCount == 0)
				return;

			const uint32_t query = BeginQuery();

			const int x0 = CellCoordinate(bounds.min.x), x1 = CellCoordinate(bounds.max.x);
			const int y0 = CellCoordinate(bounds.min.y), y1 = CellCoordinate(bounds.max.y);
			const int z0 = CellCoordinate(bounds.min.z), z1 = CellCoordinate(bounds.max.z);

			// Bounds covering more cells than the table has slots: every slot would be visited anyway, so go through all points.
			const int64_t cellCount = (int64_t)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
			if (cellCount >= (int64_t)tableSize)
			{
				for (uint32_t i = 0; i < pointCount; i++)
					f(i);
				return;
			}

			for (int z = z0; z <= z1; z++)
			{
				for (int y = y0; y <= y1; y++)
				{
					for (int x = x0; x <= x1; x++)
					{
						const uint32_t slot = Slot(x, y, z);

						for (uint32_t e = cellStart[slot]; e < cellStart[slot + 1]; e++)
						{
							const uint32_t point = cellEntries[e];
							if (lastQuery[point] == query)
								continue;   // Already reported by this query

							lastQuery[point] = query;
							f(point);
						}
					}
				}
			}
		}

		// Calls f(pointIndex) for every point in the cells around a sphere.
		// The points may contain ones that are not inside the radius from the given center.
		// The caller should test the points further.
		// TODO: Support early exit, by returning bool (Should Continue?) from F.
		template <typename F>
		void Query(const Math::Vector3& center, float radius, F&& f)
		{
			const Math::Vector3 extent(radius, radius, radius);
			Query(Math::Bounds(center, extent), std::forward<F>(f));
		}
	};
}