#pragma once

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{
	class ContactConstraintWriter;

	// Instead of passing each ref on its own and having function calls be 2-3 lines we
	// pass this by ref.
	struct NarrowPhaseContext
	{
		const ColliderCollection& colliders;
		const ShapeCollection& shapes;
		const SurfaceMaterialCollection& materials;
		const RigidbodyCollection& rigidbodies;
		const SoftbodyCollection& softbodies;
	};

	// Everything the code testing one pair needs.
	struct PairContext
	{
		const NarrowPhaseContext& narrowCtx;
		ContactConstraintWriter& writer;
		int worker;

		ColliderPair pair;
		const Collider& colliderA;
		const Collider& colliderB;
		SurfaceMaterial material;       // The two colliders' materials, combined
		float margin;                   // Speculative distance
		float dt;

		PairContext(const NarrowPhaseContext& world, ContactConstraintWriter& writer, int worker, const ColliderPair& pair, float margin, float dt)
			: narrowCtx(world), writer(writer), worker(worker), pair(pair),
			colliderA(world.colliders.colliders[pair.First()]),
			colliderB(world.colliders.colliders[pair.Second()]),
			material(SurfaceMaterial::Combine(
				world.materials.GetInternalMaterial(colliderA.surfaceMaterial),
				world.materials.GetInternalMaterial(colliderB.surfaceMaterial))),
			margin(margin), dt(dt)
		{}

		const Math::Pose& PoseA() const { return narrowCtx.colliders.worldPose[pair.First()]; }
		const Math::Pose& PoseB() const { return narrowCtx.colliders.worldPose[pair.Second()]; }
	};
}