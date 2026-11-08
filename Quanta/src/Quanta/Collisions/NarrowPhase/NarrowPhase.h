#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

#include <Quanta/PhysicsWorldOptions.h>

#include <vector>
#include <algorithm>


#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

namespace Quanta
{
	class NarrowPhase
	{
	private:

		struct alignas(64) BlockContacts
		{
			std::vector<RigidContactManifold> rigidContacts;
			std::vector<RigidParticleContact> rigidParticleContacts;
			std::vector<RigidTriangleContact> rigidTriangleContacts;
			std::vector<ParticleTriangleContact> particleTriangleContacts;
			std::vector<ParticleParticleContact> particleParticleContacts;

			void Clear()
			{
				rigidContacts.clear();
				rigidParticleContacts.clear();
				rigidTriangleContacts.clear();
				particleTriangleContacts.clear();
				particleParticleContacts.clear();
			}
		};

		std::vector<BlockContacts> blockScratchContacts;

		std::vector<RigidContactManifold>		rigidContacts;
		std::vector<RigidParticleContact>		rigidParticleContacts;
		std::vector<RigidTriangleContact>		rigidTriangleContacts;
		std::vector<ParticleTriangleContact>	particleTriangleContacts;
		std::vector<ParticleParticleContact>	particleParticleContacts;

		// Dynamic shape colliders that are about to be tested for collision.
		std::vector<ColliderHandle> collidersToPrepare;

		// (c, c) for the self-colliding softbody colliders: the broad phase never pairs a collider with itself.
		std::vector<BroadPhasePair> selfPairs;

		// A world point in the owner's mass frame. A static collider has no body, so its points stay in world space.
		static Math::Vector3 ToBodyLocal(const RigidbodyCollection& rigidbodies, OwnerHandle owner, const Math::Vector3& worldPoint)
		{
			if (owner.GetOwnerType() == OwnerType::None)
				return worldPoint;

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			const RigidbodyState& state = rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];

			return state.rotation.Inverse().Rotate(worldPoint - state.position);
		}

		static const RigidbodyState* BodyState(const RigidbodyCollection& rigidbodies, OwnerHandle owner)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return nullptr;

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			return &rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
		}

		// How far a collider's body moves in the next step, in speculative mode. 0 for static colliders and discrete bodies.
		static Math::Vector3 GetDisplacement(const RigidbodyCollection& rigidbodies, OwnerHandle owner, float dt)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return Math::Vector3::Zero();

			const RigidbodyMemoryLocation& memLoc = rigidbodies.GetMemoryLocation(owner.GetOwnerHandle());
			const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

			if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
				return Math::Vector3::Zero();

			return dt * set.vel[memLoc.GetIndex()].linearVel;
		}

		// Spheres of A against spheres of B.B's points look for A's around them, in A's hash.
		// selfNeighbors: set for self collision (A and B are the same shape); mesh neighbours never collide then.
		template <typename ShapeA, typename ShapeB>
		static void CollidePointsPoints(const ShapeA & shapeA, SoftbodyHandle handleA, const ShapeB & shapeB, SoftbodyHandle handleB,
			const NeighborData * selfNeighbors, const SurfaceMaterial & material, float margin, std::vector<ParticleParticleContact>&out)
		{
			using Math::Vector3;

			const bool self = selfNeighbors != nullptr;
			const float distance = shapeA.GetRadius() + shapeB.GetRadius();
			const float reach = distance + margin;
			const Vector3 extent(reach, reach, reach);

			for (uint32_t k = 0; k < shapeB.PointCount(); k++)
			{
				const Vector3& pB = shapeB.PointPosition(k);
				const uint32_t particleB = shapeB.PointParticle(k);

				shapeA.QueryPoints(Math::Bounds(pB, extent), [&](uint32_t point)
					{
						const uint32_t particleA = shapeA.PointParticle(point);

						if (self)
						{
							// Each pair once (the hash finds it from both particles), never a particle with itself,
							// and never particles next to each other in the mesh: they touch all the time.
							if (particleA <= particleB)
								return;
							if (selfNeighbors->AreNeighbors(particleA, particleB))
								return;
						}

						if ((shapeA.PointPosition(point) - pB).LengthSqr() > reach * reach)
							return;

						out.push_back(ParticleParticleContact{
							handleA, particleA, handleB, particleB, distance, material.staticFriction, material.kineticFriction, 0.0f });
					});
			}
		}

		// Points of one shape against the triangles of another. Each triangle looks for points around it, in the points' hash.
		// selfNeighbors: self collision (the same shape): a triangle's own corners, and particles next to them in the mesh, are skipped.
		template <typename PointsShape, typename TrianglesShape>
		static void CollidePointsTriangles(const PointsShape& points, SoftbodyHandle pointsHandle, const TrianglesShape& tris, SoftbodyHandle trisHandle,
			const NeighborData* selfNeighbors, const SurfaceMaterial& material, float margin, std::vector<ParticleTriangleContact>& out)
		{
			using Math::Vector3;

			const float thickness = points.GetRadius() + tris.GetRadius();
			const float grow = thickness + margin;

			Math::Bounds region = points.GetBounds();
			const Math::Bounds& own = tris.GetBounds();

			// Enlarge by margin
			region.min -= grow;
			region.max += grow;

			// Region is only at the intersection of 2 bounds.
			region.min = Math::Vector3(std::max(region.min.x, own.min.x), std::max(region.min.y, own.min.y), std::max(region.min.z, own.min.z));
			region.max = Math::Vector3(std::min(region.max.x, own.max.x), std::min(region.max.y, own.max.y), std::min(region.max.z, own.max.z));

			tris.QueryTriangles(region, [&](uint32_t t)
				{
					uint32_t v0, v1, v2;
					tris.TriangleCorners(t, v0, v1, v2);

					const Vector3& a = tris.PointPosition(v0);
					const Vector3& b = tris.PointPosition(v1);
					const Vector3& c = tris.PointPosition(v2);

					const Vector3 cross = Vector3::Cross(b - a, c - a);
					const float length = cross.Length();
					if (length < 1e-12f)
						return true;   // Collapsed triangle
					const Vector3 outward = cross / length;

					const Vector3& aPrevious = tris.PointPreviousPosition(v0);
					const Vector3& bPrevious = tris.PointPreviousPosition(v1);
					const Vector3& cPrevious = tris.PointPreviousPosition(v2);

					// Where the triangle faced at the start of the substep; the current facing if it was collapsed then.
					const Vector3 previousCross = Vector3::Cross(bPrevious - aPrevious, cPrevious - aPrevious);
					const float previousLength = previousCross.Length();
					const Vector3 previousOutward = previousLength > 1e-12f ? previousCross / previousLength : outward;

					// The triangle over the whole substep, grown by how far a point may have moved: a point that went
					// through it may now be far behind it.
					Math::Bounds query(a, Vector3::Zero());
					query.Encapsulate(b);
					query.Encapsulate(c);
					query.Encapsulate(aPrevious);
					query.Encapsulate(bPrevious);
					query.Encapsulate(cPrevious);

					const float queryGrow = grow + points.GetMaxDisplacement();
					query.min -= queryGrow;
					query.max += queryGrow;

					const uint32_t i0 = tris.PointParticle(v0), i1 = tris.PointParticle(v1), i2 = tris.PointParticle(v2);

					points.QueryPoints(query, [&](uint32_t point)
						{
							const uint32_t particle = points.PointParticle(point);

							if (selfNeighbors)
							{
								// Its own corners, and particles next to them in the mesh, touch it all the time: not a collision.
								if (particle == i0 || particle == i1 || particle == i2)
									return;
								if (selfNeighbors->AreNeighbors(particle, i0) || selfNeighbors->AreNeighbors(particle, i1) || selfNeighbors->AreNeighbors(particle, i2))
									return;
							}

							Vector3 bar, normal;
							if (!Collide(points.PointPosition(point), points.PointPreviousPosition(point),
								a, b, c, outward, aPrevious, bPrevious, cPrevious, previousOutward,
								thickness, margin, bar, normal))
								return;

							out.push_back(ParticleTriangleContact{
								pointsHandle, particle, trisHandle, { i0, i1, i2 }, bar, normal, thickness,
								material.staticFriction, material.kineticFriction, 0.0f });
						});

					return true;
				});
		}

		// Spheres of a dynamic shape against a rigid or static collider. Only points inside the collider's bounds can touch it.
		template <typename SoftShape>
		void CollidePointsRigid(const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const SoftShape& soft, SoftbodyHandle softHandle,
			const Collider& rigid, const Math::Pose& rigidPose, const SurfaceMaterial& material, float margin, std::vector<RigidParticleContact>& out)
		{
			const float radius = soft.GetRadius();

			Math::Bounds bounds = shapes.ComputeBounds(rigid.shape, rigidPose);
			bounds.min -= radius + margin;
			bounds.max += radius + margin;

			// A collider larger than the body (the ground) covers more cells than there are points: the hash falls back to a scan.
			soft.QueryPoints(bounds, [&](uint32_t point)
				{
					const Math::Vector3& p = soft.PointPosition(point);
					if (!bounds.Contains(p))
						return;

					ContactPoint hit;
					if (!Collide(shapes, rigid.shape, rigidPose, p, radius, margin, hit))
						return;

					out.push_back(RigidParticleContact{
						softHandle, soft.PointParticle(point), rigid.owner,
						ToBodyLocal(rigidbodies, rigid.owner, hit.point), hit.normal, radius,
						material.staticFriction, material.kineticFriction, 0.0f });
				});
		}

		// Triangles of a dynamic shape against a rigid or static collider (the corners' vertex contacts are made separately).
		template <typename TrianglesShape>
		void CollideTrianglesRigid(const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const TrianglesShape& soft, SoftbodyHandle softHandle,
			const Collider& rigid, const Math::Pose& rigidPose, const SurfaceMaterial& material, float margin, std::vector<RigidTriangleContact>& out)
		{
			using Math::Vector3;

			const float thickness = soft.GetRadius();

			Math::Bounds bounds = shapes.ComputeBounds(rigid.shape, rigidPose);
			bounds.min -= thickness + margin;
			bounds.max += thickness + margin;

			soft.QueryTriangles(bounds, [&](uint32_t t)
				{
					uint32_t v0, v1, v2;
					soft.TriangleCorners(t, v0, v1, v2);

					const Vector3& a = soft.PointPosition(v0);
					const Vector3& b = soft.PointPosition(v1);
					const Vector3& c = soft.PointPosition(v2);

					// Outward, because the triangles are wound outwards.
					const Vector3 cross = Vector3::Cross(b - a, c - a);
					const float area2 = cross.Length();
					if (area2 < 1e-12f)
						return true;   // Collapsed triangle
					const Vector3 outward = cross / area2;

					TriangleContactManifold hits;
					if (!Collide(shapes, rigid.shape, rigidPose, a, b, c, outward, thickness, margin, hits))
						return true;

					for (int h = 0; h < hits.count; h++)
					{
						const TriangleContact& hit = hits.contacts[h];

						// A hit at a corner is that particle's vertex contact, already made.
						constexpr float kVertex = 1.0f - 1e-4f;
						if (hit.bar.x > kVertex || hit.bar.y > kVertex || hit.bar.z > kVertex)
							continue;

						out.push_back(RigidTriangleContact{
							softHandle, { soft.PointParticle(v0), soft.PointParticle(v1), soft.PointParticle(v2) }, hit.bar,
							rigid.owner, ToBodyLocal(rigidbodies, rigid.owner, hit.point), hit.normal, thickness,
							material.staticFriction, material.kineticFriction, 0.0f });
					}
					return true;
				});
		}

		// Soft-soft: picks the kernel from what the two shapes are made of.
		template <typename ShapeA, typename ShapeB>
		static void CollideSoftSoft(const ShapeA& shapeA, SoftbodyHandle handleA, const ShapeB& shapeB, SoftbodyHandle handleB,
			const NeighborData* selfNeighbors, const SurfaceMaterial& material, float margin, BlockContacts& out)
		{
			static_assert(ShapeA::kHasPoints && ShapeB::kHasPoints, "No soft-soft kernel for these shapes yet");

			if constexpr (ShapeA::kHasTriangles && ShapeB::kHasTriangles)
			{
				// Each one's corners against the other's triangles. Self collision: the same shape, one pass covers it.
				CollidePointsTriangles(shapeB, handleB, shapeA, handleA, selfNeighbors, material, margin, out.particleTriangleContacts);
				if (!selfNeighbors)
					CollidePointsTriangles(shapeA, handleA, shapeB, handleB, selfNeighbors, material, margin, out.particleTriangleContacts);
			}
			else if constexpr (ShapeA::kHasTriangles)
			{
				// B's spheres against A's triangles, and A's corners against B's spheres.
				CollidePointsTriangles(shapeB, handleB, shapeA, handleA, selfNeighbors, material, margin, out.particleTriangleContacts);
				CollidePointsPoints(shapeA, handleA, shapeB, handleB, selfNeighbors, material, margin, out.particleParticleContacts);
			}
			else if constexpr (ShapeB::kHasTriangles)
			{
				CollidePointsTriangles(shapeA, handleA, shapeB, handleB, selfNeighbors, material, margin, out.particleTriangleContacts);
				CollidePointsPoints(shapeB, handleB, shapeA, handleA, selfNeighbors, material, margin, out.particleParticleContacts);
			}
			else
			{
				// Walk the smaller one, query the larger one's hash.
				if (shapeB.PointCount() <= shapeA.PointCount())
					CollidePointsPoints(shapeA, handleA, shapeB, handleB, selfNeighbors, material, margin, out.particleParticleContacts);
				else
					CollidePointsPoints(shapeB, handleB, shapeA, handleA, selfNeighbors, material, margin, out.particleParticleContacts);
			}
		}

		// Soft-rigid: picks the kernel from what the soft shape is made of.
		template <typename SoftShape>
		void CollideSoftRigid(const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const SoftShape& soft, SoftbodyHandle softHandle,
			const Collider& rigid, const Math::Pose& rigidPose, const SurfaceMaterial& material, float margin, BlockContacts& out)
		{
			if constexpr (SoftShape::kHasTriangles)
			{
				// Vertex contacts first: one per corner with one normal, so a particle shared by several triangles
				// isn't pushed in different directions by each of them. Then the triangles' insides.
				CollidePointsRigid(shapes, rigidbodies, soft, softHandle, rigid, rigidPose, material, margin, out.rigidParticleContacts);
				CollideTrianglesRigid(shapes, rigidbodies, soft, softHandle, rigid, rigidPose, material, margin, out.rigidTriangleContacts);
			}
			else if constexpr (SoftShape::kHasPoints)
			{
				CollidePointsRigid(shapes, rigidbodies, soft, softHandle, rigid, rigidPose, material, margin, out.rigidParticleContacts);
			}
			else
			{
				static_assert(sizeof(SoftShape) == 0, "No soft-rigid kernel for this shape yet");
			}
		}

		template<typename T>
		static void Gather(std::vector<T>& destination, std::vector<BlockContacts>& workers, std::vector<T> BlockContacts::* list)
		{
			size_t total = destination.size();
			for (const BlockContacts& w : workers)
				total += (w.*list).size();

			destination.reserve(total);
			for (const BlockContacts& w : workers)
				destination.insert(destination.end(), (w.*list).begin(), (w.*list).end());
		}

		// Generate contacts per type

		// Generates a RigidContactManifold from the given Rigid-Rigid broad phase pair.
		void GenerateRigidRigidContact(const BroadPhasePair& pair, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, float margin, float dt, BlockContacts& out)
		{
			const Collider& colA = colliders.colliders[pair.colA];
			const Collider& colB = colliders.colliders[pair.colB];

			const Math::Vector3 approach = GetDisplacement(rigidbodies, colA.owner, dt) - GetDisplacement(rigidbodies, colB.owner, dt);
			const float pairMargin = margin + approach.Length();

			ContactManifold manifold;
			if (!Collide(shapes, colA.shape, colliders.worldPose[pair.colA], colB.shape, colliders.worldPose[pair.colB], pairMargin, manifold))
				return;

			// Get materials
			const SurfaceMaterial& matA = surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial);
			const SurfaceMaterial& matB = surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial);

			const RigidbodyState* stateA = BodyState(rigidbodies, colA.owner);
			const RigidbodyState* stateB = BodyState(rigidbodies, colB.owner);

			const SurfaceMaterial combined = SurfaceMaterial::Combine(matA, matB);

			RigidContactManifold contact = {};
			contact.ownerA = colA.owner;
			contact.ownerB = colB.owner;
			contact.normal = manifold.normal;
			contact.pointCount = manifold.pointCount;

			contact.rotationA = stateA != nullptr ? stateA->rotation : Math::Quaternion::Identity();
			contact.rotationB = stateB != nullptr ? stateB->rotation : Math::Quaternion::Identity();

			contact.staticFriction = combined.staticFriction;
			contact.kineticFriction = combined.kineticFriction;

			contact.restitution = combined.restitution;
			contact.rollingResistance = combined.rollingResistance;

			for (int i = 0; i < manifold.pointCount; i++)
			{
				// The test gives one point per contact, midway between the two surfaces. Each body gets the point on its own surface.
				const Math::Vector3 onA = manifold.points[i].point + (0.5f * manifold.points[i].depth) * manifold.normal;
				const Math::Vector3 onB = manifold.points[i].point - (0.5f * manifold.points[i].depth) * manifold.normal;

				contact.points[i].localPointA = ToBodyLocal(rigidbodies, colA.owner, onA);
				contact.points[i].localPointB = ToBodyLocal(rigidbodies, colB.owner, onB);
				contact.points[i].offsetA = stateA != nullptr ? onA - stateA->position : onA;
				contact.points[i].offsetB = stateB != nullptr ? onB - stateB->position : onB;
				contact.points[i].correctionLambda = 0.0f;
			}

			out.rigidContacts.push_back(contact);
		}

		// Generates a Soft-Rigid contact type from the given Soft-Rigid broad phase pair.
		void GenerateSoftRigidContact(const BroadPhasePair& pair, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, float margin, float dt, BlockContacts& out)
		{
			const Collider& colA = colliders.colliders[pair.colA];
			const Collider& colB = colliders.colliders[pair.colB];

			const bool softIsA = colA.owner.GetOwnerType() == OwnerType::Softbody;
			const ColliderHandle softHandle = softIsA ? pair.colA : pair.colB;
			const ColliderHandle rigidHandle = softIsA ? pair.colB : pair.colA;

			const Collider& soft = colliders.colliders[softHandle];
			const Collider& rigid = colliders.colliders[rigidHandle];

			const SurfaceMaterial combined = SurfaceMaterial::Combine(
				surfaceMaterials.GetInternalMaterial(soft.surfaceMaterial),
				surfaceMaterials.GetInternalMaterial(rigid.surfaceMaterial));

			shapes.VisitDynamic(soft.shape, [&](const auto& softShape)
				{
					CollideSoftRigid(shapes, rigidbodies, softShape, soft.owner.GetOwnerHandle(),
						rigid, colliders.worldPose[rigidHandle], combined, margin, out);
				});
		}

		// Generates a Soft-Soft contact type from the given Soft-Soft broad phase pair.
		void GenerateSoftSoftContact(const BroadPhasePair& pair, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const SoftbodyCollection& softbodies, float margin, float dt, BlockContacts& out)
		{
			const Collider& colA = colliders.colliders[pair.colA];
			const Collider& colB = colliders.colliders[pair.colB];

			const SoftbodyHandle handleA = colA.owner.GetOwnerHandle();
			const SoftbodyHandle handleB = colB.owner.GetOwnerHandle();

			const SurfaceMaterial combined = SurfaceMaterial::Combine(
				surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial),
				surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial));

			const NeighborData* selfNeighbors = pair.colA == pair.colB ? &softbodies.GetInternalSoftbody(handleA).neighbors : nullptr;

			shapes.VisitDynamic(colA.shape, [&](const auto& shapeA)
				{
					shapes.VisitDynamic(colB.shape, [&](const auto& shapeB)
						{
							CollideSoftSoft(shapeA, handleA, shapeB, handleB, selfNeighbors, combined, margin, out);
						});
				});
		}

	public:
		// Prepares (repacks positions, rebuilds the acceleration structure of) every dynamic shape the narrow phase will query this substep:
		// those in broad-phase pairs, and those colliding with themselves.
		void PrepareCandidateDynamicShapeColliders(const PhysicsWorldOptions& worldOptions, const BroadPhase& broadPhase, const ColliderCollection& colliders, ShapeCollection& shapes, const SoftbodyCollection& softbodies, float margin, Collections::ThreadPool& threadPool)
		{
			collidersToPrepare.clear();
			selfPairs.clear();

			// Colliders in pairs.
			for (const BroadPhasePair& pair : broadPhase.GetSoftPairs())
			{
				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

				const bool dynamicA = ShapeCollection::IsDynamic(colA.shape.GetShapeType());
				const bool dynamicB = ShapeCollection::IsDynamic(colB.shape.GetShapeType());
				if (!dynamicA && !dynamicB)
					continue;

				if (dynamicA)
					collidersToPrepare.push_back(pair.colA);
				if (dynamicB)
					collidersToPrepare.push_back(pair.colB);
			}

			// Self-colliding colliders.
			for (const Softbody& body : softbodies.GetActiveSet().bodies)
			{
				for (const ColliderHandle handle : body.attachedColliders)
				{
					const Collider& col = colliders.colliders[handle];
					if (col.GetIsTrigger())
						continue;

					bool selfCollision = false;
					shapes.VisitDynamic(col.shape, [&](const auto& shape) { selfCollision = shape.core.selfCollision; });

					if (selfCollision)
					{
						selfPairs.push_back({ handle, handle });
						collidersToPrepare.push_back(handle);
					}
				}
			}

			// A collider can be in several pairs: keep each once.
			std::sort(collidersToPrepare.begin(), collidersToPrepare.end(),
				[](ColliderHandle a, ColliderHandle b) { return (int)a < (int)b; });
			collidersToPrepare.erase(std::unique(collidersToPrepare.begin(), collidersToPrepare.end()), collidersToPrepare.end());

			// One shape per task. Colliders of the same body read the same body, but write only their own shape.
			Utilities::ParallelFor(threadPool, (int)collidersToPrepare.size(), 1, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const Collider& col = colliders.colliders[collidersToPrepare[i]];
						const SoftbodyView view = softbodies.GetInternalSoftbody(col.owner.GetOwnerHandle()).GetView();

						shapes.VisitDynamic(col.shape, [&](auto& shape) { shape.Prepare(view, margin); });
					}
				});
		}

		void GenerateRigidContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, float margin, float dt, Quanta::Collections::ThreadPool& threadPool)
		{
			rigidContacts.clear();

			const std::vector<BroadPhasePair>& pairs = broadPhase.GetRigidPairs();

			// Ensure Scratch copies are enough
			while (blockScratchContacts.size() < threadPool.GetWorkerCount())
			{
				blockScratchContacts.push_back({});
			}

			// Clear all scratch copies
			for (int i = 0; i < blockScratchContacts.size(); i++)
			{
				blockScratchContacts[i].rigidContacts.clear();
			}

			// Parallely detect contacts
			const int pairCount = (int)pairs.size();
			const int totalCount = pairCount;

			Utilities::ParallelFor(threadPool, totalCount, 4, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const BroadPhasePair& pair = pairs[i];

						GenerateRigidRigidContact(pair, colliders, surfaceMaterials, shapes, rigidbodies, margin, dt, blockScratchContacts[worker]);
					}
				});

			Gather(rigidContacts, blockScratchContacts, &BlockContacts::rigidContacts);
		}

		void GenerateSoftContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, float margin, float dt, Quanta::Collections::ThreadPool& threadPool)
		{
			// Clear old contacts
			rigidParticleContacts.clear();
			rigidTriangleContacts.clear();
			particleTriangleContacts.clear();
			particleParticleContacts.clear();

			const std::vector<BroadPhasePair>& pairs = broadPhase.GetSoftPairs();

			// Ensure Scratch copies are enough
			while (blockScratchContacts.size() < threadPool.GetWorkerCount())
			{
				blockScratchContacts.push_back({});
			}

			// Clear all scratch copies
			for (int i = 0; i < blockScratchContacts.size(); i++)
			{
				blockScratchContacts[i].rigidParticleContacts.clear();
				blockScratchContacts[i].rigidTriangleContacts.clear();
				blockScratchContacts[i].particleTriangleContacts.clear();
				blockScratchContacts[i].particleParticleContacts.clear();
			}

			// Parallely detect contacts
			const int pairCount = (int)pairs.size();
			const int totalCount = pairCount + (int)selfPairs.size();

			Utilities::ParallelFor(threadPool, totalCount, 4, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const BroadPhasePair& pair = i < pairCount ? pairs[i] : selfPairs[i - pairCount];
						const Collider& colA = colliders.colliders[pair.colA];
						const Collider& colB = colliders.colliders[pair.colB];

						// Soft-Soft contacts (and self collision)
						if (colA.owner.GetOwnerType() == OwnerType::Softbody && colB.owner.GetOwnerType() == OwnerType::Softbody)
						{
							GenerateSoftSoftContact(pair, colliders, surfaceMaterials, shapes, rigidbodies, softbodies, margin, dt, blockScratchContacts[worker]);
						}

						// Soft-Rigid contacts
						else
						{
							GenerateSoftRigidContact(pair, colliders, surfaceMaterials, shapes, rigidbodies, margin, dt, blockScratchContacts[worker]);
						}
					}
				});

			Gather(rigidParticleContacts, blockScratchContacts, &BlockContacts::rigidParticleContacts);
			Gather(rigidTriangleContacts, blockScratchContacts, &BlockContacts::rigidTriangleContacts);
			Gather(particleTriangleContacts, blockScratchContacts, &BlockContacts::particleTriangleContacts);
			Gather(particleParticleContacts, blockScratchContacts, &BlockContacts::particleParticleContacts);
		}

		std::vector<RigidContactManifold>& GetRigidContacts()
		{
			return rigidContacts;
		}
	
		std::vector<RigidParticleContact>& GetRigidParticleContacts()
		{
			return rigidParticleContacts;
		}
	
		std::vector<RigidTriangleContact>& GetRigidTriangleContacts()
		{
			return rigidTriangleContacts;
		}

		std::vector<ParticleTriangleContact>& GetParticleTriangleContacts()
		{
			return particleTriangleContacts;
		}

		std::vector<ParticleParticleContact>& GetParticleParticleContacts()
		{
			return particleParticleContacts;
		}
};
}