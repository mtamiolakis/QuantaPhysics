#include "DemoRegistry.h"

#include <Demo/Tests/TestDemo.h>

#include <iterator>

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	{
		{ "Tests", "Falling bodies", &Create<TestDemo> },
		//{ "Softbodies",  "Soft contacts", &Create<SoftContactsDemo> },
		//{ "Softbodies",  "Bunny",         &Create<BunnyDemo> },
		//{ "Rigidbodies", "Stacking",      &Create<StackingDemo> }
	};

	const DemoInfo* GetDemos(int& count)
	{
		count = (int)std::size(kDemos);
		return kDemos;
	}
}
