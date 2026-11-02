#pragma once

#include <Quanta/Math/Math.h>

#include <cmath>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>

namespace Quanta::Collections
{
	// A spatial hash of points (Teschner et al. 2003), stored densely (counting sort, as in Müller's Ten Minute Physics).
	class UniformSpatialHashGrid
	{
	private:
		// A point in the table, with the cell it's in: several cells can share a slot,
		// so a query reports a point only while visiting its own cell. That keeps every point to one report,
		// and leaves out points of other cells that happen to share the slot.
		struct Entry
		{
			int x, y, z;
			uint32_t point;
		};

		float cellSize = 1.0f;
		float invCellSize = 1.0f;

		uint32_t tableSize = 0;
		uint32_t pointCount = 0;

		std::vector<uint32_t> slotStart;    // Per slot, and one more: its entries are [slotStart[s], slotStart[s + 1])
		std::vector<Entry> entries;

		// Build's scratch, kept between builds so rebuilding doesn't allocate.
		std::vector<Entry> pointCell;       // Per point: its cell
		std::vector<uint32_t> pointSlot;    // Per point: its slot

		int CellCoordinate(float x) const
		{
			return (int)std::floor(x * invCellSize);
		}

		uint32_t Slot(int x, int y, int z) const
		{
			// Unsigned, so the multiplications wrap instead of overflowing.
			const uint32_t h = ((uint32_t)x * 92837111u) ^ ((uint32_t)y * 689287499u) ^ ((uint32_t)z * 283923481u);
			return h % tableSize;
		}

		// Calls f, and tells whether to go on.
		template <typename F>
		static bool Report(F& f, uint32_t point)
		{
			if constexpr (std::is_same_v<std::invoke_result_t<F&, uint32_t>, bool>)
			{
				return f(point);
			}
			else
			{
				f(point);
				return true;
			}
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

			slotStart.assign(tableSize + 1, 0);
			entries.resize(count);
			pointCell.resize(count);
			pointSlot.resize(count);

			const uint8_t* bytes = reinterpret_cast<const uint8_t*>(positions);

			// 1. Each point's cell and slot, and the number of points in each slot.
			for (uint32_t i = 0; i < count; i++)
			{
				const Math::Vector3& p = *reinterpret_cast<const Math::Vector3*>(bytes + i * strideBytes);

				Entry& cell = pointCell[i];
				cell.x = CellCoordinate(p.x);
				cell.y = CellCoordinate(p.y);
				cell.z = CellCoordinate(p.z);
				cell.point = i;

				pointSlot[i] = Slot(cell.x, cell.y, cell.z);
				slotStart[pointSlot[i]]++;
			}

			// 2. Running sum: slotStart[s] becomes the end of slot s's entries.
			uint32_t sum = 0;
			for (uint32_t s = 0; s < tableSize; s++)
			{
				sum += slotStart[s];
				slotStart[s] = sum;
			}
			slotStart[tableSize] = sum;

			// 3. Fill from the back of each slot: afterwards slotStart[s] is its start.
			for (uint32_t i = 0; i < count; i++)
			{
				entries[--slotStart[pointSlot[i]]] = pointCell[i];
			}
		}

		float GetCellSize() const
		{
			return cellSize;
		}

		// Calls f(pointIndex) once for every point in the cells that the bounds cover.
		// The points are in those cells, but not necessarily inside the bounds: the caller tests them.
		// f may return bool: false stops the query.
		// Read-only: safe to call from several threads at once.
		template <typename F>
		void Query(const Math::Bounds& bounds, F&& f) const
		{
			if (pointCount == 0)
				return;

			const int x0 = CellCoordinate(bounds.min.x), x1 = CellCoordinate(bounds.max.x);
			const int y0 = CellCoordinate(bounds.min.y), y1 = CellCoordinate(bounds.max.y);
			const int z0 = CellCoordinate(bounds.min.z), z1 = CellCoordinate(bounds.max.z);

			// More cells than points: going through every point, and keeping those in the range, is cheaper.
			const int64_t cellCount = (int64_t)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
			if (cellCount > (int64_t)pointCount)
			{
				for (const Entry& e : entries)
				{
					if (e.x < x0 || e.x > x1 || e.y < y0 || e.y > y1 || e.z < z0 || e.z > z1)
						continue;
					if (!Report(f, e.point))
						return;
				}
				return;
			}

			for (int z = z0; z <= z1; z++)
			{
				for (int y = y0; y <= y1; y++)
				{
					for (int x = x0; x <= x1; x++)
					{
						const uint32_t slot = Slot(x, y, z);
						const uint32_t end = slotStart[slot + 1];

						for (uint32_t i = slotStart[slot]; i < end; i++)
						{
							// Only from its own cell: once per point, even when cells of this query share the slot.
							const Entry& e = entries[i];
							if (e.x != x || e.y != y || e.z != z)
								continue;
							if (!Report(f, e.point))
								return;
						}
					}
				}
			}
		}

		// Calls f(pointIndex) for every point in the cells around a sphere.
		// The points may contain ones that are not inside the radius from the given center: the caller tests them.
		template <typename F>
		void Query(const Math::Vector3& center, float radius, F&& f) const
		{
			const Math::Vector3 extent(radius, radius, radius);
			Query(Math::Bounds(center, extent), std::forward<F>(f));
		}

		// The cell a position is in.
		void CellOf(const Math::Vector3& p, int& x, int& y, int& z) const
		{
			x = CellCoordinate(p.x);
			y = CellCoordinate(p.y);
			z = CellCoordinate(p.z);
		}

		// Calls f(pointIndex) for every point in one cell. f may return bool: false stops.
		// Read-only: safe to call from several threads at once.
		template <typename F>
		bool QueryCell(int x, int y, int z, F&& f) const
		{
			if (pointCount == 0)
				return true;

			const uint32_t slot = Slot(x, y, z);
			const uint32_t end = slotStart[slot + 1];
			for (uint32_t i = slotStart[slot]; i < end; i++)
			{
				const Entry& e = entries[i];
				if (e.x != x || e.y != y || e.z != z)
					continue;
				if (!Report(f, e.point))
					return false;
			}
			return true;
		}
	};
}