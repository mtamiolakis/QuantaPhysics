#pragma once

#include <QUANTA_API.h>

namespace Quanta {
	struct QUANTA_API JointHandle
	{
	public:
		int value;

		JointHandle(int);
		~JointHandle();


		operator int() const;
		bool operator==(const JointHandle&);
		bool operator!=(const JointHandle&);
	};
}