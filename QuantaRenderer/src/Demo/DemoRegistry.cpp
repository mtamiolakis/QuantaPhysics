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
#include <Demo/Rigidbodies/RigidJoints.h>
#include <Demo/Rigidbodies/RagdollTumbler.h>
#include <Demo/Rigidbodies/RigidbodyPile.h>
#include <Demo/Softbodies/SoftbodyBowl.h>
#include <Demo/Softbodies/SoftbodyTumbler.h>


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
		{ "Benchmark", "Ragdoll Tumbler", &Create<RagdollTumbler>},
		{ "Benchmark", "Rigidbody Pile", &Create<RigidbodyPile> },
		{ "Benchmark", "Softbody Bowl", &Create<SoftbodyBowl> },
		{ "Benchmark", "Softbody Tumbler", &Create<SoftbodyTumbler> },
		{ "Softbodies", "MeshBinding", &Create<MeshBinding> },
		{ "Queries", "Overlaps", &Create<Overlaps> },
		{ "Queries", "Raycasts", &Create<Raycasts> },
		{ "Rigidbodies", "Restitution", &Create<Restitution>,},
		{ "Rigidbodies", "RollingResistance", &Create<RollingResistance>,},
		{ "Rigidbodies", "DzhanibekovEffect", &Create<DzhanibekovEffect>,},
		{ "Rigidbodies", "RigidJoints", &Create<RigidJoints> },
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
