#pragma once

namespace Quanta
{
	struct ForceFieldHandle
	{
	public:
		int value;

		ForceFieldHandle()
			:value(-1)
		{}

		ForceFieldHandle(int val)
			:value(val)
		{}

		bool IsValid() const
		{
			return value != -1;
		}

		operator int() const
		{
			return value;
		}

		bool operator==(const ForceFieldHandle& other) const
		{
			return value == other.value;
		}

		bool operator!=(const ForceFieldHandle& other) const
		{
			return value != other.value;
		}
	};
}