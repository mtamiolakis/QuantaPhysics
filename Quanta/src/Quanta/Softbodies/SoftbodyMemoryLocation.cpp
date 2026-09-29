#include "qtpch.h"
#include "SoftbodyMemoryLocation.h"

inline Quanta::SoftbodyMemoryLocation::SoftbodyMemoryLocation(int setIndex, int index)
{
	this->packedValue = (unsigned int)((setIndex << 24) | index | (1 << 31));
}

unsigned int Quanta::SoftbodyMemoryLocation::GetRawValue()
{
	return this->packedValue;
}

inline int Quanta::SoftbodyMemoryLocation::GetSetIndex() {
	return (int)((packedValue & 0x7F000000) >> 24);
}

inline int Quanta::SoftbodyMemoryLocation::GetIndex() {
	return (int)(packedValue & 0x00FFFFFF);
}

inline bool Quanta::SoftbodyMemoryLocation::IsValid()
{
	return (packedValue & (1 << 31)) > 0; // Use this to make sure that the index is valid. We set the MSB with 1 when the TypedIndex is valid.
}