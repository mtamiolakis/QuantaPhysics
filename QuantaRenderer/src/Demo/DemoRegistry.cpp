#include "DemoRegistry.h"

// Rigidbodies
#include <Demo/Rigidbodies/Dominoes.h>
#include <Demo/Rigidbodies/Stacking.h>
#include <Demo/Rigidbodies/Pyramid.h>
#include <Demo/Rigidbodies/Ramps.h>
#include <Demo/Rigidbodies/CollisionFiltering.h>

#include <iterator>

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	{
		{ "Rigidbodies", "CollisionFiltering", &Create<CollisionFiltering> },
		{ "Rigidbodies", "Ramps", &Create<Ramps> },
		{ "Rigidbodies", "Pyramid", &Create<Pyramid> },
		{ "Rigidbodies", "Stacking", &Create<Stacking> },
		{ "Rigidbodies", "Dominoes", &Create<Dominoes> },

	};

	const DemoInfo* GetDemos(int& count)
	{
		count = (int)std::size(kDemos);
		return kDemos;
	}
}
