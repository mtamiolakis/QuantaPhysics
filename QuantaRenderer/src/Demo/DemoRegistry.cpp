#include "DemoRegistry.h"

#include <Demo/Rigidbodies/Dominoes.h>

#include <iterator>

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	{
		{ "Rigidbodies", "Dominoes", &Create<Dominoes> },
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
