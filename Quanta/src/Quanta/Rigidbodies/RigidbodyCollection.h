#pragma once

#include "QUANTA_API.h"

#include <Quanta/Collections/IdPool.h>

namespace Quanta {

	// A collection for holding all the rigidbodies in the scene.
	class QUANTA_API RigidbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;
	};
}