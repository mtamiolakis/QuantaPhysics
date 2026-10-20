#include "DemoRegistry.h"

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	 {
	     //{ "Softbodies",  "Soft contacts", &Create<SoftContactsDemo> },
	     //{ "Softbodies",  "Bunny",         &Create<BunnyDemo> },
	     //{ "Rigidbodies", "Stacking",      &Create<StackingDemo> }
	 };

	const DemoInfo* GetDemos(int& count)
	{
		return &kDemos;
	}
}