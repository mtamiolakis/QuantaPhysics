#pragma once
namespace Quanta
{
	struct JointMemoryLocation
	{
		private:
			unsigned int packedValue; // A packed value storing the joint type, its set index, the position in the set and a validity bit.

		public:
			JointMemoryLocation() // Invalid memory location
				:packedValue(0u)
			{
			}

			/// <summary>
			/// Creates a new memory location indexer.
			/// </summary>
			/// <param name="typeIndex">The type of this joint.</param>
			/// <param name="setIndex">The set this joint belongs to.</param>
			/// <param name="index">The index of this joint in the specified joint set.</param>
			JointMemoryLocation(int setIndex, int typeIndex, int index)
				:packedValue((unsigned int)((typeIndex << 27) | (setIndex << 20) | index | (1u << 31)))
			{}

			unsigned int GetRawValue() const { return this->packedValue; }

			inline int GetJointType() const { return (int)((packedValue & 0x78000000) >> 27); }

			inline int GetSetIndex() const { return (int)((packedValue & 0x07F00000) >> 20); }

			inline int GetIndex() const { return (int)(packedValue & 0x000FFFFF); }

			inline bool IsValid() const { return (packedValue & (1 << 31)) > 0; } // Use this to make sure that the index is valid. We set the MSB with 1 when the TypedIndex is valid.
	
			inline void Invalidate() { packedValue = 0u; }
	};
}