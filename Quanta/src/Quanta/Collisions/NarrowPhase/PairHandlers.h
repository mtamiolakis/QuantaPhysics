#pragma once

#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Collisions/NarrowPhase/PairContext.h>
#include <Quanta/Collisions/NarrowPhase/ContactConstraintWriter.h>
#include <Quanta/Collisions/NarrowPhase/MeshManifoldBuilder.h>
#include <Quanta/Collisions/NarrowPhase/SoftKernels.h>
#include <Quanta/Shapes/ShapeCategory.h>

// One handler per pair of shape categories: it finds the pair's contacts and writes them through the pair's writer.
// Handlers take the pair in either order: categories of A and B may be either way round.
namespace Quanta::PairHandlers
{
	// How far a collider's body moves in the next step, in speculative mode. 0 for static colliders and discrete bodies.
	inline Math::Vector3 GetDisplacement(const RigidbodyCollection& rigidbodies, OwnerHandle owner, float dt)
	{
		if (owner.GetOwnerType() != OwnerType::Rigidbody)
			return Math::Vector3::Zero();

		const RigidbodyMemoryLocation& memLoc = rigidbodies.GetMemoryLocation(owner.GetOwnerHandle());
		const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

		if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
			return Math::Vector3::Zero();

		return dt * set.vel[memLoc.GetIndex()].linearVel;
	}

	// Convex - Convex 
	inline void ConvexConvex(PairContext& ctx)
	{
		// Try reuse if we almost the same as last step, to skip the narrow phase entirely.
		if (ctx.writer.TryReuse(ctx))
			return;

		const Math::Vector3 approach = GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderA.owner, ctx.dt) 
			- GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderB.owner, ctx.dt);
		ctx.margin += approach.Length();

		ContactManifold manifold;
		if (!Collide(ctx.narrowCtx.shapes, ctx.colliderA.shape, ctx.PoseA(), ctx.colliderB.shape, ctx.PoseB(), ctx.margin, manifold))
			return;   // Not marked: FlushRigid removes the pair's contact, if it had one

		ctx.writer.WriteConvex(ctx, manifold);
	}

	// Convex - NonConvex
	template <typename NonConvexShape>
	void CollideConvexNonConvex(PairContext& ctx, const NonConvexShape& mesh, bool meshIsA)
	{
		using Math::Vector3;

		// Try reuse if we almost the same as last step, to skip the narrow phase entirely.
		if (ctx.writer.TryReuse(ctx))
			return;

		const Collider& convex = meshIsA ? ctx.colliderB : ctx.colliderA;
		const Math::Pose& meshPose = meshIsA ? ctx.PoseA() : ctx.PoseB();
		const Math::Pose& convexPose = meshIsA ? ctx.PoseB() : ctx.PoseA();

		// We convert the convex shape to local space and then do the query.
		const Math::Pose localPose = meshPose.WorldToLocal(convexPose);
		const Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(convex.shape, localPose);
		const Vector3 grow(ctx.margin, ctx.margin, ctx.margin);
		const Math::Bounds query = Math::Bounds::FromMinMax(bounds.min - grow, bounds.max + grow);

		MeshManifoldBuilder builder;

		mesh.QueryTriangles(query, [&](uint32_t t)
			{
				Vector3 a, b, c;
				mesh.GetTriangle(t, a, b, c);
				const Vector3 face = mesh.TriangleNormal(t);

				ContactManifold hit;
				if (!CollideMeshTriangle(ctx.narrowCtx.shapes, convex.shape, localPose, a, b, c, face, ctx.margin, hit))
					return;

				for (int i = 0; i < hit.pointCount; i++)
				{
					Vector3 normal = hit.normal;
					float depth = hit.points[i].depth;

					// On an inactive edge or corner, push along the face.
					// This makes the objects slide smoothly on the surface.
					if (!mesh.IsFeatureActive(t, hit.points[i].featureId))
					{
						depth *= std::max(Vector3::Dot(normal, face), 0.0f);
						normal = face;
					}

					// Out of the mesh's space. The test's normal points from the mesh to the shape
					NonConvexManifoldPoint point;
					point.point = meshPose.LocalToWorld(hit.points[i].point);
					point.normal = meshPose.DirectionLocalToWorld(meshIsA ? normal : -normal);
					point.depth = depth;
					point.triangle = t;
					point.featureId = hit.points[i].featureId;
					builder.Add(point);
				}
			});

		if (builder.Count() == 0)
			return;

		NonConvexManifold manifold;
		builder.Reduce(manifold);
		ctx.writer.WriteNonConvex(ctx, manifold);
	}
	
	// Convex - NonConvex
	inline void ConvexNonConvex(PairContext& ctx)
	{
		const bool meshIsA = ShapeCollection::GetCategory(ctx.colliderA.shape.GetShapeType()) == ShapeCategory::NonConvex;
		const Collider& meshCollider = meshIsA ? ctx.colliderA : ctx.colliderB;
		const Collider& convex = meshIsA ? ctx.colliderB : ctx.colliderA;

		const Math::Vector3 approach = GetDisplacement(ctx.narrowCtx.rigidbodies, convex.owner, ctx.dt)
			- GetDisplacement(ctx.narrowCtx.rigidbodies, meshCollider.owner, ctx.dt);
		ctx.margin += approach.Length();

		ctx.narrowCtx.shapes.VisitNonConvex(meshCollider.shape, [&](const auto& mesh)
			{
				CollideConvexNonConvex(ctx, mesh, meshIsA);
			});
	}

	// Dynamic - Convex
	inline void DynamicConvex(PairContext& ctx)
	{
		const bool softIsA = ctx.colliderA.owner.GetOwnerType() == OwnerType::Softbody;
		const Collider& soft = softIsA ? ctx.colliderA : ctx.colliderB;
		const Collider& rigid = softIsA ? ctx.colliderB : ctx.colliderA;
		const Math::Pose& rigidPose = softIsA ? ctx.PoseB() : ctx.PoseA();

		ctx.narrowCtx.shapes.VisitDynamic(soft.shape, [&](const auto& softShape)
			{
				SoftKernels::CollideSoftRigid(ctx, softShape, soft.owner.GetOwnerHandle(), rigid, rigidPose);
			});
	}

	// Dynamic - NonConvex
	inline void DynamicNonConvex(PairContext& ctx)
	{
		const bool softIsA = ctx.colliderA.owner.GetOwnerType() == OwnerType::Softbody;
		const Collider& soft = softIsA ? ctx.colliderA : ctx.colliderB;
		const Collider& meshCollider = softIsA ? ctx.colliderB : ctx.colliderA;
		const Math::Pose& meshPose = softIsA ? ctx.PoseB() : ctx.PoseA();

		// The mesh can be on a moving kinematic body: the kernels add the particles' motion on top.
		ctx.margin += SoftKernels::RigidMotion(ctx, meshCollider, meshPose);

		ctx.narrowCtx.shapes.VisitNonConvex(meshCollider.shape, [&](const auto& mesh)
			{
				ctx.narrowCtx.shapes.VisitDynamic(soft.shape, [&](const auto& softShape)
					{
						SoftKernels::CollideSoftMesh(ctx, softShape, soft.owner.GetOwnerHandle(), meshCollider, meshPose, mesh);
					});
			});
	}

	// Dynamic - Dynamic
	inline void DynamicDynamic(PairContext& ctx)
	{
		const SoftbodyHandle handleA = ctx.colliderA.owner.GetOwnerHandle();
		const SoftbodyHandle handleB = ctx.colliderB.owner.GetOwnerHandle();

		ctx.narrowCtx.shapes.VisitDynamic(ctx.colliderA.shape, [&](const auto& shapeA)
			{
				ctx.narrowCtx.shapes.VisitDynamic(ctx.colliderB.shape, [&](const auto& shapeB)
					{
						SoftKernels::CollideSoftSoft(ctx, shapeA, handleA, shapeB, handleB);
					});
			});
	}

	using Handler = void (*)(PairContext& ctx);

	// The handler for each pair of categories, by [category of A][category of B]. nullptr: the pair never makes contacts.
	constexpr Handler kHandlers[(int)ShapeCategory::Count][(int)ShapeCategory::Count] =
	{
		//                Convex			NonConvex			Dynamic
		/* Convex    */ { ConvexConvex,		ConvexNonConvex,	DynamicConvex	 },
		/* NonConvex */ { ConvexNonConvex,	nullptr,			DynamicNonConvex },
		/* Dynamic   */ { DynamicConvex,	DynamicNonConvex,	DynamicDynamic	 },
	};

	// Finds and writes the contacts of one pair, whatever its shapes.
	inline void Dispatch(PairContext& ctx)
	{
		const int categoryA = (int)ShapeCollection::GetCategory(ctx.colliderA.shape.GetShapeType());
		const int categoryB = (int)ShapeCollection::GetCategory(ctx.colliderB.shape.GetShapeType());

		const Handler handler = kHandlers[categoryA][categoryB];
		if (handler != nullptr)
			handler(ctx);
	}
}