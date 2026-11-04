#pragma once

namespace Quanta 
{
	struct BroadPhaseProxyIndex
	{
	private:
		// We use:
		// 2 bits  - The tree index
		// 30 bits - The leaf index
		unsigned int packedValue;

	public:

		BroadPhaseProxyIndex() = default;

		BroadPhaseProxyIndex(int treeIndex, int leafIndex)
			: packedValue((unsigned int)(((unsigned int)treeIndex) << 30) | (unsigned int)leafIndex)
		{
		}

		int GetTreeIndex() const
		{
			return (int)((packedValue & 0xC0000000) >> 30);
		}

		int GetLeafIndex() const
		{
			return (int)(packedValue & 0x3FFFFFFF);
		}
	};
}