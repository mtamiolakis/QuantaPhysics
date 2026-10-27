#pragma once

namespace Quanta {
	struct RigidbodyMemoryLocation
	{
	private:
		unsigned int packedValue;

	public:
		RigidbodyMemoryLocation()
			: packedValue(0u)
		{}

		/// <summary>
		/// Creates a new memory location indexer.
		/// </summary>
		/// <param name="setIndex">The set this body belongs to.</param>
		/// <param name="index">The index of this body in the specified body set.</param>
		RigidbodyMemoryLocation(int setIndex, int index)
			:packedValue((unsigned int)((setIndex << 24) | index | (1 << 31)))
		{}

		unsigned int GetRawValue() const { return this->packedValue; }

		inline int GetSetIndex() const { return (int)((packedValue & 0x7F000000) >> 24); }

		inline int GetIndex() const { return (int)(packedValue & 0x00FFFFFF); }

		inline void SetSetIndex(int setIndex) 
		{
			packedValue = (unsigned int)((setIndex << 24) | GetIndex() | (1 << 31));
		}

		inline void SetIndex(int index)
		{
			packedValue = (unsigned int)((GetSetIndex() << 24) | index | (1 << 31));
		}

		inline bool IsValid() const { return (packedValue & (1 << 31)) > 0; } // Use this to make sure that the index is valid. We set the MSB with 1 when the TypedIndex is valid.
	
		inline void Invalidate() { packedValue = 0u; }
	};
}