#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Handles/ForceFieldHandle.h>
#include <Quanta/Forces/ForceFieldDescription.h>

#include <vector>

namespace Quanta
{
	class ForceFieldCollection
	{
	private:
		Collections::IdPool idPool;
		std::vector<int> handleToIndex;              // -1 when the handle is free
		std::vector<ForceFieldDescription> fields;
		std::vector<ForceFieldHandle> indexToHandle; // Field index to handle

	public:
		ForceFieldHandle Add(const ForceFieldDescription& desc)
		{
			const ForceFieldHandle handle(idPool.Get());

			if (handle >= (int)handleToIndex.size())
				handleToIndex.resize(handle + 1, -1);

			handleToIndex[handle] = (int)fields.size();
			fields.push_back(desc);
			indexToHandle.push_back(handle);
			return handle;
		}

		void Update(const ForceFieldHandle handle, const ForceFieldDescription& desc)
		{
			fields[handleToIndex[handle]] = desc;
		}

		void Remove(const ForceFieldHandle handle)
		{
			// The last field moves into the freed slot.
			const int index = handleToIndex[handle];
			const int last = (int)fields.size() - 1;

			fields[index] = fields[last];
			indexToHandle[index] = indexToHandle[last];
			handleToIndex[indexToHandle[index]] = index;

			fields.pop_back();
			indexToHandle.pop_back();
			handleToIndex[handle] = -1;

			idPool.Release(handle);
		}

		const ForceFieldDescription& GetDescription(const ForceFieldHandle handle) const
		{
			return fields[handleToIndex[handle]];
		}

		bool FieldExists(const ForceFieldHandle handle) const
		{
			return handle.IsValid() && handle < (int)handleToIndex.size() && handleToIndex[handle] != -1;
		}

		// All fields, in no particular order.
		const std::vector<ForceFieldDescription>& GetFields() const
		{
			return fields;
		}

		int Size() const
		{
			return (int)fields.size();
		}

		void Clear()
		{
			idPool.Clear();
			handleToIndex.clear();
			fields.clear();
			indexToHandle.clear();
		}
	};
}