#pragma once

#include <vector>
#include <cstdint>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	template <typename T>
	struct ShapeTypeSet
	{
	private:
		Collections::IdPool idPool;

	public:
		std::vector<T> shapes;
		
		ShapeTypeSet() = default;

		ShapeTypeSet(int expectedShapeCount)
		{
			idPool = {};
			shapes.reserve(expectedShapeCount);
		}

		// Gets if a shape at the given index exists. Warning: Slow!
		bool ShapeExists(int index) const
		{
			return idPool.IsIdUsed(index);
		}

		template <typename ShapeDesc>
		uint32_t Add(const ShapeDesc& shape)
		{
			// Place the shape in the first free slot.

			const int index = idPool.Get();

			// Ensure size
			if (index >= shapes.size())
			{
				shapes.resize(index + 1);
			}

			shapes[index] = {shape};

			return index;
		}

		void Remove(const int index)
		{
			// We only release the handle's id.
			// The next shape added will simply overwrite
			// the removed shape's slot.

			QT_ASSERT(ShapeExists(index), "Removing a shape that doesn't exist");

			idPool.Release(index);
		}

		void Clear()
		{
			shapes.clear();
			idPool.Clear();
		}
	};
}