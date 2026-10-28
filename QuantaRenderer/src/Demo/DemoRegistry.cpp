#include "DemoRegistry.h"

// Rigidbodies
#include <Demo/Rigidbodies/Dominoes.h>
#include <Demo/Rigidbodies/Stacking.h>
#include <Demo/Rigidbodies/Pyramid.h>
#include <Demo/Rigidbodies/Ramps.h>
#include <Demo/Rigidbodies/CollisionFiltering.h>
#include <Demo/Rigidbodies/DzhanibekovEffect.h>
#include <Demo/Rigidbodies/RollingResistance.h>
#include <Demo/Rigidbodies/Restitution.h>


// Softbodies
#include <Demo/Softbodies/MeshBinding.h>

// Queries
#include <Demo/Queries/Raycasts.h>
#include <Demo/Queries/Overlaps.h>

#include <iterator>

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	{
		{ "Rigidbodies", "Ragdoll Tumbler", &Create<RagdollTumbler>},
		{ "Queries", "Overlaps", &Create<Overlaps> },
		{ "Rigidbodies", "Restitution", &Create<Restitution>,},
		{ "Rigidbodies", "RollingResistance", &Create<RollingResistance>,},
		{ "Rigidbodies", "DzhanibekovEffect", &Create<DzhanibekovEffect>,},
		{ "Softbodies", "MeshBinding", &Create<MeshBinding> },
		{ "Queries", "Raycasts", &Create<Raycasts> },
		{ "Rigidbodies", "CollisionFiltering", &Create<CollisionFiltering> },
		{ "Rigidbodies", "Friction", &Create<Ramps> },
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
