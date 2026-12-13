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
#include <Demo/Rigidbodies/TerrainMesh.h>
#include <Demo/Rigidbodies/ConvexHull.h>
#include <Demo/Rigidbodies/HeightField.h>
#include <Demo/Rigidbodies/AxisLocks.h>

// Softbodies
#include <Demo/Softbodies/MeshBinding.h>
#include <Demo/Softbodies/SoftbodyMeshRamp.h>
#include <Demo/Softbodies/SoftbodyBowl.h>
#include <Demo/Softbodies/SoftbodyTumbler.h>
#include <Demo/Softbodies/Cloth.h>
#include <Demo/Softbodies/Hammock.h>
#include <Demo/Softbodies/SoftbodyElasticity.h>
#include <Demo/Softbodies/Ropes.h>

// Forces
#include <Demo/Forces/MagnetCrane.h>
#include <Demo/Forces/Fluids.h>
#include <Demo/Forces/Planetoids.h>
#include <Demo/Forces/Demolition.h>

// Events
#include <Demo/Events/ContactEventsDemo.h>
#include <Demo/Events/TriggerEventsDemo.h>
#include <Demo/Events/JointEventsDemo.h>

// Queries
#include <Demo/Queries/Raycasts.h>
#include <Demo/Queries/Shapecasts.h>
#include <Demo/Queries/Overlaps.h>

#include <iterator>

namespace QuantaRenderer::Demos
{
	// Demos
	const DemoInfo kDemos[] =
	{
		{ "Rigidbodies", "Dominoes", &Create<Dominoes> },
		{ "Rigidbodies", "RigidJoints", &Create<RigidJoints> },
		{ "Rigidbodies", "Pyramid", &Create<Pyramid> },
		{ "Rigidbodies", "Restitution", &Create<Restitution>,},
		{ "Rigidbodies", "Terrain Mesh", &Create<TerrainMesh> },
		{ "Rigidbodies", "Height Field", &Create<HeightField> },
		{ "Rigidbodies", "RollingResistance", &Create<RollingResistance>,},
		{ "Rigidbodies", "DzhanibekovEffect", &Create<DzhanibekovEffect>,},
		{ "Rigidbodies", "CollisionFiltering", &Create<CollisionFiltering> },
		{ "Rigidbodies", "Friction", &Create<Ramps> },
		{ "Rigidbodies", "Stacking", &Create<Stacking> },
		{ "Rigidbodies", "ConvexShapes", &Create<ConvexHull> },
		{ "Rigidbodies", "Axis Locks", &Create<AxisLocks> },

		{ "Softbodies", "MeshBinding", &Create<MeshBinding> },
		{ "Softbodies", "Mesh Ramp", &Create<SoftbodyMeshRamp> },
		{ "Softbodies", "Cloth", &Create<Cloth> },
		{ "Softbodies", "Hammock", &Create<Hammock> },
		{ "Softbodies", "Elasticity", &Create<SoftbodyElasticity> },
		{ "Softbodies", "Ropes", &Create<Ropes> },

		{ "Forces", "MagnetCrane", &Create<MagnetCrane> },
		{ "Forces", "Fluids", &Create<Fluids> },
		{ "Forces", "Planetoids", &Create<Planetoids> },
		{ "Forces", "Demolition", &Create<Demolition> },

		{ "Events", "Contact Events", &Create<ContactEventsDemo> },
		{ "Events", "Trigger Events", &Create<TriggerEventsDemo> },
		{ "Events", "Joint Events", &Create<JointEventsDemo> },

		{ "Queries", "Overlaps", &Create<Overlaps> },
		{ "Queries", "Raycasts", &Create<Raycasts> },
		{ "Queries", "Shapecasts", &Create<Shapecasts> },

		{ "Benchmark", "Ragdoll Tumbler", &Create<RagdollTumbler>},
		{ "Benchmark", "Rigidbody Pile", &Create<RigidbodyPile> },
		{ "Benchmark", "Softbody Bowl", &Create<SoftbodyBowl> },
		{ "Benchmark", "Softbody Tumbler", &Create<SoftbodyTumbler> },
	};

	const DemoInfo* GetDemos(int& count)
	{
		count = (int)std::size(kDemos);
		return kDemos;
	}
}
