#pragma once

#include <Demo/Demo.h>
#include <memory>

namespace QuantaRenderer::Demos
{
	struct DemoInfo
	{
		const char* category;	// Demo category
		const char* name;		// Demo name
		std::unique_ptr<Demo>(*create)();
	};

	template <typename T>
	std::unique_ptr<Demo> Create() { return std::make_unique<T>(); }

	// DemoRegistry.cpp:
	// const DemoInfo kDemos[] =
	// {
	//     { "Softbodies",  "Soft contacts", &Create<SoftContactsDemo> },
	//     { "Softbodies",  "Bunny",         &Create<BunnyDemo> },
	//     { "Rigidbodies", "Stacking",      &Create<StackingDemo> },
	//     ...
	// };
	const DemoInfo* GetDemos(int& count);
}