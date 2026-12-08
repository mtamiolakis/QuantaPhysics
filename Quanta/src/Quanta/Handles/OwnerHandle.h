#pragma once

#include <cstdint>

#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Collisions/OwnerType.h>

namespace Quanta
{
	// A handle storing information for the collider owener type and its handle
	struct OwnerHandle 
	{
	private:

		// We use
		// 4 bits : For owner type (16 possible owner types)
		// 28 bits: For owner handle
		unsigned int packedValue;

	public:
		OwnerHandle()
			: packedValue(0u) // None owner
		{}

		OwnerHandle(OwnerType ownerType, int ownerHandle)
			: packedValue((unsigned int)(((unsigned int)ownerType << 28) | (unsigned int)ownerHandle))
		{}

		OwnerHandle(RigidbodyHandle handle)
			: OwnerHandle(OwnerType::Rigidbody, handle)
		{}

		OwnerHandle(SoftbodyHandle handle)
			: OwnerHandle(OwnerType::Softbody, handle)
		{}

		bool IsValid() const
		{
			return GetOwnerHandle() >= 0;
		}

		OwnerType GetOwnerType() const
		{
			return (OwnerType)((packedValue & 0xF0000000) >> 28);
		}

		// Returns the rigidbody owner.
		// Invalid handle if the owner is not a rigidbody.
		RigidbodyHandle GetRigidbodyOwner() const
		{
			return GetOwnerType() == OwnerType::Rigidbody ? RigidbodyHandle(GetOwnerHandle()) : RigidbodyHandle();
		}

		// Returns the softbody owner.
		// Invalid handle if the owner is not a softbody.
		SoftbodyHandle GetSoftbodyOwner() const
		{
			return GetOwnerType() == OwnerType::Softbody ? SoftbodyHandle(GetOwnerHandle()) : SoftbodyHandle();
		}

		int GetOwnerHandle() const
		{
			return (int)(packedValue & 0x0FFFFFFF);
		}

		unsigned int GetRawValue() const
		{
			return packedValue;
		}

		bool operator==(const OwnerHandle& other) const
		{
			return this->packedValue == other.packedValue;
		}
		bool operator!=(const OwnerHandle& other) const
		{
			return this->packedValue != other.packedValue;
		}
	};
}