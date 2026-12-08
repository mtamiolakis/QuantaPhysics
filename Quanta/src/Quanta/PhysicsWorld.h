#pragma once

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include <QUANTA_API.h>

#include <Quanta/PhysicsWorldConfiguration.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Solver/XPBDSolver.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/ColliderDescription.h>
#include <Quanta/Collisions/ColliderRef.h>

#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>

#include <Quanta/Forces/ForceFieldCollection.h>
#include <Quanta/Forces/ForceFieldRef.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Collisions/NarrowPhase/NarrowPhase.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/LayerMask.h>

#include <Quanta/Queries/RaycastResult.h>
#include <Quanta/Queries/RayTests.h>
#include <Quanta/Queries/ShapecastResult.h>
#include <Quanta/Queries/ShapecastTests.h>

#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Softbodies/RaySoftbodyHit.h>

#include <Quanta/Collisions/Overlap/Overlap.h>

#include <Quanta/Joints/Refs/JointRefBase.h>

#include <Quanta/Collections/ThreadPool.h>

#include <Quanta/Collisions/TriggerSystem.h>
#include <Quanta/Collisions/Contacts/ContactPairCacheStats.h>
#include <Quanta/Collisions/Contacts/ContactPoint.h>

#include <Quanta/ActivityManager/ActivityManager.h>
#include <Quanta/Forces/Explosion.h>

#include <type_traits>

namespace Quanta
{
	class DebugRenderer;
	struct DebugDrawSettings;

	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
		friend class TriggerSystem; // For overlap checks and collision matrix access
		friend class ColliderRef;   // For the input checks on collider setters

	private:
		PhysicsWorldConfiguration config;
		PhysicsWorldOptions options;

		// ------ Input checks (PhysicsWorldValidation.cpp): asserts only, empty without QT_ENABLE_DIAGNOSTICS ------
		bool BodyExists(const RigidbodyHandle body) const;
		bool BodyExists(const SoftbodyHandle body) const;
		void ValidateOptions() const;
		void ValidateConfiguration() const;
		void Validate(const RigidbodyDescription& desc, const Math::Pose& spawnPose) const;
		void Validate(const SoftbodyDescription& desc, const Math::Pose& spawnPose) const;
		void ValidateJointBodies(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance) const;
		void Validate(const DistanceJointDescription& desc);
		void Validate(const FixedJointDescription& desc) const;
		void Validate(const BallJointDescription& desc) const;
		void Validate(const HingeJointDescription& desc) const;
		void Validate(const SliderJointDescription& desc) const;
		void Validate(const BoxDescription& desc) const;
		void Validate(const SphereDescription& desc) const;
		void Validate(const CapsuleDescription& desc) const;
		void Validate(const TriangleMeshDescription& desc) const;
		void Validate(const HeightFieldDescription& desc) const;
		void Validate(const SoftbodyParticlesShapeDescription& desc);
		void Validate(const SoftbodySegmentsShapeDescription& desc);
		void Validate(const SoftbodyTrianglesShapeDescription& desc);
		void Validate(const SurfaceMaterialDescription& desc) const;
		void Validate(const ColliderDescription& desc) const;
		void Validate(const ForceFieldDescription& desc) const;
		void Validate(const Math::Ray& ray) const;
		void Validate(const Sphere& sphere, const Math::Pose& pose) const;
		void Validate(const Box& box, const Math::Pose& pose) const;
		void Validate(const Capsule& capsule, const Math::Pose& pose) const;
		void Validate(const ConvexHullDescription& desc) const;

		// ------ Feedback logs for legal but surprising input (PhysicsWorldValidation.cpp): empty without QT_ENABLE_DIAGNOSTICS ------
		void WarnIfJointCantMove(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const char* jointType) const;
		void WarnIfJointCantMove(const DistanceJointDescription& desc);
		void WarnIfStaticShapeOnDynamicBody(const OwnerHandle owner, const ShapeHandle shape, const bool isTrigger) const;
		void ErrorIfInUse(const ShapeHandle shape) const;
		void ErrorIfInUse(const SurfaceMaterialHandle material) const;

		bool RaycastCollider(const Math::Ray& r, const ColliderHandle colHandle, const Collider& col, RaycastResult& hit)
		{
			RayShapeHit shapeHit;
			if (!RaycastShape(r, col.shape, colliders.worldPose[colHandle], shapes, shapeHit))
				return false;

			hit.world = this;
			hit.collider = colHandle;
			hit.owner = col.owner;
			hit.shape = col.shape;
			hit.distance = shapeHit.distance;
			hit.worldPosition = shapeHit.worldPosition;
			hit.worldNormal = shapeHit.worldNormal;
			hit.feature = QueryResult::FeatureOf(col.shape.GetShapeType());
			hit.index = shapeHit.index;
			hit.barycentric = shapeHit.barycentric;

			return true;
		}

		template <typename T>
		bool OverlapCollider(const T& shape, const Math::Pose& shapePose, const ColliderHandle colHandle, const Collider& col)
		{
			const Math::Pose worldPose = colliders.worldPose[colHandle];

			// Test against rigid shape
			if (col.owner.GetOwnerType() == OwnerType::Rigidbody || col.owner.GetOwnerType() == OwnerType::None)
			{
				return Overlap(shape, shapePose, col.shape, worldPose, shapes);
			}

			// Test against dynamic shape
			else
			{
				return OverlapDynamic(shape, shapePose, col.shape, shapes);
			}
		}

		// Calls f(element) for each of the visitor's elements inside the trigger: return false to stop.
		template <typename F>
		void ForEachTriggerElement(ColliderHandle trigger, ColliderHandle visitor, F&& f) const;

		// Casts the ray against every collider it may hit, and calls onHit for each actual hit.
		// onHit returns the distance to keep searching up to: the same value to keep everything,
		// a shorter one to only accept nearer hits, or a negative one to stop.
		template <typename OnHit>
		void RaycastQuery(const Math::Ray& ray, const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit)
		{
			broadPhase.Raycast(ray, [&](ColliderHandle c, float& maxDistance)
				{
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					Math::Ray shortened = ray;
					shortened.distance = maxDistance;

					RaycastResult hit;
					if (!RaycastCollider(shortened, c, col, hit))   // shape, triangles or particles
						return true;

					maxDistance = onHit(hit);
					return maxDistance >= 0.0f;
				});
		}

		// Sweeps the shape along the path against every collider it may hit, and calls onHit for each actual hit.
		// onHit returns the distance to keep searching up to: the same value to keep everything,
		// a shorter one to only accept nearer hits, or a negative one to stop.
		template <typename T, typename OnHit>
		void ShapecastQuery(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path,
			const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit)
		{
			const Math::Pose start(path.origin, rotation);
			const Math::Vector3 translation = path.distance * path.direction;

			broadPhase.SweepBox(shape.ComputeBounds(start), path.direction, path.distance, [&](ColliderHandle c, float& maxDistance)
				{
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					const ShapeCategory category = ShapeCollection::GetCategory(col.shape.GetShapeType());
					const float maxFraction = path.distance > 0.0f ? maxDistance / path.distance : 0.0f;
					const Math::Pose& colliderPose = colliders.worldPose[c];

					ShapecastHit shapeHit;
					bool touched = false;
					if (category == ShapeCategory::Convex)
						touched = CastConvex(shape, start, translation, maxFraction, col.shape, colliderPose, shapes, shapeHit);
					else if (category == ShapeCategory::NonConvex)
						touched = CastNonConvex(shape, start, translation, maxFraction, col.shape, colliderPose, shapes, shapeHit);
					else
						touched = CastDynamic(shape, start, translation, maxFraction, col.shape, shapes, shapeHit);

					if (!touched)
						return true;

					ShapecastResult hit;
					hit.world = this;
					hit.collider = c;
					hit.owner = col.owner;
					hit.shape = col.shape;
					hit.distance = shapeHit.fraction * path.distance;
					hit.worldPosition = shapeHit.point;
					hit.worldNormal = shapeHit.normal;
					hit.startedOverlapping = shapeHit.startedOverlapping;
					hit.depth = shapeHit.depth;
					hit.feature = QueryResult::FeatureOf(col.shape.GetShapeType());
					hit.index = shapeHit.index;
					hit.barycentric = shapeHit.barycentric;

					maxDistance = onHit(hit);
					return maxDistance >= 0.0f;
				});
		}

		// Calls onHit(collider) for each collider overlapping the shape, while it returns true.
		template <typename T, typename F>
		void OverlapQuery(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, F&& onHit)
		{
			Validate(shape, worldPose);

			broadPhase.Query(shape.ComputeBounds(worldPose), [&](ColliderHandle c)
				{
					// TODO: Store collider information within the broad phase so that we avoid dual search in arrays.
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					if (!hitTriggers && col.GetIsTrigger())
						return true;

					if (!OverlapCollider(shape, worldPose, c, col))
						return true;

					return onHit(c);
				});
		}

		// Appends every overlapping collider.
		template <typename T>
		int OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			const size_t startSize = outResult.size();
			OverlapQuery(shape, worldPose, layerMask, hitTriggers, [&](const ColliderHandle c)
				{
					outResult.push_back(c);
					return true;
				});
			return (int)(outResult.size() - startSize);
		}

		// Writes up to 'capacity' overlapping colliders, stopping once full.
		template <typename T>
		int OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
		{
			QT_ASSERT(capacity >= 0 && (outColliders != nullptr || capacity == 0), "Overlaps need a buffer for 'capacity' colliders");

			if (capacity <= 0)
				return 0;

			int count = 0;
			OverlapQuery(shape, worldPose, layerMask, hitTriggers, [&](const ColliderHandle c)
				{
					outColliders[count++] = c;
					return count < capacity;
				});
			return count;
		}

		// Keeps the nearest 'capacity' hits in 'hits', nearest first.
		// Returns the distance the query still has to search: the farthest kept hit once the buffer is full.
		template <typename T>
		static float InsertNearest(T* hits, int& count, const int capacity, const T& hit, const float maxDistance)
		{
			if (count == capacity)
			{
				if (hit.distance >= hits[count - 1].distance)
					return hits[count - 1].distance;
				count--;   // Drop the farthest
			}

			int i = count;
			while (i > 0 && hits[i - 1].distance > hit.distance)
			{
				hits[i] = hits[i - 1];
				i--;
			}
			hits[i] = hit;
			count++;

			return count == capacity ? hits[count - 1].distance : maxDistance;
		}

		// Closest hit.
		template <typename T>
		bool ShapecastClosest(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			bool found = false;
			ShapecastQuery(shape, rotation, path, layerMask, hitTriggers, [&](const ShapecastResult& h)
				{
					// A start overlap is as near as it gets: keep the first, stop.
					hit = h;
					found = true;
					return h.startedOverlapping ? -1.0f : h.distance;
				});
			return found;
		}

		// Any hit: stop at the first.
		template <typename T>
		bool ShapecastAnyHit(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			bool found = false;
			ShapecastQuery(shape, rotation, path, layerMask, hitTriggers, [&](const ShapecastResult& h)
				{
					hit = h;
					found = true;
					return -1.0f;
				});
			return found;
		}

		// Appends every hit, the appended ones nearest first.
		// Returns the number added.
		template <typename T>
		int ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
		{
			const size_t startSize = hits.size();
			ShapecastQuery(shape, rotation, path, layerMask, hitTriggers, [&](const ShapecastResult& h)
				{
					hits.push_back(h);
					return path.distance;   // Keep the full length
				});

			std::sort(hits.begin() + startSize, hits.end(), [](const ShapecastResult& a, const ShapecastResult& b) { return a.distance < b.distance; });
			return (int)(hits.size() - startSize);
		}

		// Writes up to 'capacity' hits, nearest first.
		template <typename T>
		int ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity)
		{
			QT_ASSERT(capacity >= 0 && (outHits != nullptr || capacity == 0), "Shape casts need a buffer for 'capacity' hits");

			if (capacity <= 0)
				return 0;

			int count = 0;
			ShapecastQuery(shape, rotation, path, layerMask, hitTriggers, [&](const ShapecastResult& h)
				{
					return InsertNearest(outHits, count, capacity, h, path.distance);
				});
			return count;
		}

		// Writes up to 'capacity' points of the contact.
		// Returns the number written.
		int ReadContactPoints(ContactConstraintHandle handle, ColliderHandle a, ColliderHandle b, ContactPointInfo* outPoints, int capacity) const;

		// Writes up to 'capacity' points of a soft pair's record.
		// Returns the number written.
		int ReadSoftContactPoints(ContactConstraintHandle handle, ColliderPair pair, ContactPointInfo* outPoints, int capacity) const;

	public:
		float lastTimeStep = 1.0f / 60.0f;

		// Body Collections
		SoftbodyCollection softbodies;
		RigidbodyCollection rigidbodies;

		// Joint Collection
		JointCollection joints;

		// Collisions
		ShapeCollection shapes;
		ColliderCollection colliders;
		BroadPhase broadPhase;
		NarrowPhase narrowPhase;
		ContactPairCache contactCache;
		ContactConstraintCollection contactConstraints;
		SurfaceMaterialCollection surfaceMaterials;
		CollisionFilter collisionFilter;
		TriggerSystem triggers;

		// Forces 
		ForceFieldCollection forceFields;

		// Solving
		XPBDSolver solver;

		// Sleeping
		ActivityManager activityManager;

		// Multithreading
		Quanta::Collections::ThreadPool threadPool;

		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldConfiguration& config, const PhysicsWorldOptions& options);

		const PhysicsWorldOptions& GetWorldOptions() const
		{
			return options;
		}

		void SetWorldOptions(const PhysicsWorldOptions& worldOptions)
		{
			const bool matrixChanged = worldOptions.collisionMatrix != options.collisionMatrix;

			bool shouldWake =
				worldOptions.gravity != options.gravity ||
				matrixChanged ||
				worldOptions.solveDistanceConstraints != options.solveDistanceConstraints ||
				worldOptions.solveTetrahedronVolumeConstraints != options.solveTetrahedronVolumeConstraints ||
				worldOptions.solveDihedralBendConstraints != options.solveDihedralBendConstraints ||
				worldOptions.solveSegmentBendConstraints != options.solveSegmentBendConstraints ||
				worldOptions.solveTetrahedronElasticityConstraints != options.solveTetrahedronElasticityConstraints ||
				!worldOptions.enableSleeping;

			options = worldOptions;

			ValidateOptions();

			if (matrixChanged)
				MarkAllForPairSearch();

			if (shouldWake)
				WakeAll();
		}

		// Step the simulation forward.
		void TimeStep(float dt);

		int GetBodyCount() const
		{
			return GetSoftbodyCount() + GetRigidbodyCount();
		}

		const PhysicsWorldConfiguration& GetConfiguration() const
		{
			return config;
		}

		// ------ Softbodies -------
		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose);

		void Remove(const SoftbodyHandle handle);

		SoftbodyRef GetReference(const SoftbodyHandle handle)
		{
			return SoftbodyRef(handle, this);
		}

		int GetSoftbodyCount() const
		{
			return softbodies.Size();
		}

		// Gets the colliders of the given softbody.
		// Valid until a collider is added to or removed from the body.
		Collections::Span<ColliderHandle> GetAttachedColliders(const SoftbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The softbody doesn't exist");
			return { softbodies.GetAttachedColliders(handle) };
		}

		// ------ Rigidbodies -------
		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			Validate(desc, spawnPose);
			return rigidbodies.Add(desc, spawnPose);
		}

		void Remove(const RigidbodyHandle& handle)
		{
			QT_ASSERT(rigidbodies.RigidbodyExists(handle), "Removing a rigidbody that doesn't exist");

			// Before removing the body, remove all attached joints, if any.
			std::vector<JointHandle> attachedJoints = rigidbodies.GetAttachedJoints(handle);

			for (int j = attachedJoints.size() - 1; j >= 0; j--)
			{
				if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
					joints.Remove(attachedJoints[j], softbodies, rigidbodies, collisionFilter);
			}

			// Remove body colliders if any.
			std::vector<ColliderHandle> attachedColliders = rigidbodies.GetAttachedColliders(handle);
			for (int c = attachedColliders.size() - 1; c >= 0; c--)
			{
				const ColliderHandle col = attachedColliders[c];

				// Remove from triggers
				triggers.OnColliderRemoved(col);

				// Remove contacts
				contactCache.RemovePairsOf(col, contactConstraints);

				colliders.Remove(col, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);
			}

			// Wake island
			MarkToWake(handle);

			// Remove the body itself.
			rigidbodies.Remove(handle);
		}

		RigidbodyRef GetReference(const RigidbodyHandle handle)
		{
			return RigidbodyRef(handle, this);
		}

		int GetRigidbodyCount() const
		{
			return rigidbodies.Size();
		}

		// Gets the colliders of the given rigidbody.
		// Valid until a collider is added to or removed from the body.
		Collections::Span<ColliderHandle> GetAttachedColliders(const RigidbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The rigidbody doesn't exist");
			return { rigidbodies.GetAttachedColliders(handle) };
		}

		// ------ Joints -------
		JointHandle Add(const DistanceJointDescription& desc)
		{
			Validate(desc);
			WarnIfJointCantMove(desc);

			// Awake joint bodies.
			DistanceJointEnd endA = desc.GetEndA();
			DistanceJointEnd endB = desc.GetEndB();

			MarkToWake(endA.softbody);
			MarkToWake(endB.softbody);
			MarkToWake(endA.rigidbody);
			MarkToWake(endB.rigidbody);

			return joints.Add(desc, softbodies, rigidbodies, collisionFilter);
		}

		JointHandle Add(const FixedJointDescription& desc)
		{
			Validate(desc);
			WarnIfJointCantMove(desc.GetBody(), desc.GetConnectedBody(), "Fixed");
			MarkToWake(desc.GetBody());
			MarkToWake(desc.GetConnectedBody());

			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const BallJointDescription& desc)
		{
			Validate(desc);
			WarnIfJointCantMove(desc.GetBody(), desc.GetConnectedBody(), "Ball");
			MarkToWake(desc.GetBody());
			MarkToWake(desc.GetConnectedBody());

			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const HingeJointDescription& desc)
		{
			Validate(desc);
			WarnIfJointCantMove(desc.GetBody(), desc.GetConnectedBody(), "Hinge");
			MarkToWake(desc.GetBody());
			MarkToWake(desc.GetConnectedBody());

			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const SliderJointDescription& desc)
		{
			Validate(desc);
			WarnIfJointCantMove(desc.GetBody(), desc.GetConnectedBody(), "Slider");
			MarkToWake(desc.GetBody());
			MarkToWake(desc.GetConnectedBody());

			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		template <typename TJointRef>
		TJointRef GetJointReference(const JointHandle handle)
		{
			static_assert(std::is_base_of_v<JointRefBase, TJointRef>, "TJointRef must be a joint reference type.");
			return TJointRef(handle, this);
		}

		void Remove(const JointHandle handle)
		{
			QT_ASSERT(joints.JointExists(handle), "Removing a joint that doesn't exist");

			// Wake the island of the joint's bodies.
			MarkToWake(joints.GetFirstOwner(handle));

			// Before the removal: its own EnableJointCollisions then finds nothing left to undo.
			OwnerHandle ownerA, ownerB;
			if (collisionFilter.EnableJointCollisions(handle, &ownerA, &ownerB))
			{
				MarkForPairSearch(ownerA);
				MarkForPairSearch(ownerB);
			}

			// Remove the actual joint and from to the internal lookup data of the bodies.
			joints.Remove(handle, softbodies, rigidbodies, collisionFilter);
		}

		int GetJointCount() const
		{
			return joints.Size();
		}

		// The joints that reached their break limit in the last step.
		// Note that they are not removed. This is left for the user to do if needed.
		JointEvents GetJointEvents() const
		{
			return joints.GetEvents();
		}

		// ------ Shapes -------
		template <typename ShapeDesc>
		ShapeHandle Add(const ShapeDesc& shape)
		{
			Validate(shape);
			return shapes.Add(shape);
		}

		void Remove(const ShapeHandle handle)
		{
			QT_ASSERT(shapes.ShapeExists(handle), "Removing a shape that doesn't exist");

			if (shapes.GetUserCount(handle) > 0)
			{
				ErrorIfInUse(handle);
				return;
			}

			shapes.Remove(handle);
		}

		template <typename ShapeDesc>
		ShapeDesc GetDescription(ShapeHandle handle) const
		{
			QT_ASSERT(shapes.ShapeExists(handle), "The shape doesn't exist");
			return shapes.GetDescription<ShapeDesc>(handle);
		}

		// ------ Surface Materials -------
		SurfaceMaterialHandle Add(const SurfaceMaterialDescription& desc)
		{
			Validate(desc);
			return surfaceMaterials.Add(desc);
		}

		template <typename TShapeRef>
		TShapeRef GetShapeReference(const ShapeHandle handle)
		{
			static_assert(std::is_base_of_v<ShapeRefBase, TShapeRef>, "TShapeRef must be a shape reference type.");
			return TShapeRef(handle, this);
		}

		// Updates the material
		// Warning: Updating the material on sleeping colliders takes effect when they wake up.
		void Update(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc)
		{
			QT_ASSERT(surfaceMaterials.MaterialExists(handle), "Updating a surface material that doesn't exist");
			Validate(desc);
			surfaceMaterials.Update(handle, desc);

			// Cached contacts carry the old material: make every pair detect again.
			contactCache.ForceClearDetectionPoses();
		}

		void Remove(const SurfaceMaterialHandle handle)
		{
			QT_ASSERT(surfaceMaterials.MaterialExists(handle), "Removing a surface material that doesn't exist");
			ErrorIfInUse(handle);
			surfaceMaterials.Remove(handle);
		}

		SurfaceMaterialDescription GetDescription(const SurfaceMaterialHandle handle)
		{
			QT_ASSERT(surfaceMaterials.MaterialExists(handle), "The surface material doesn't exist");
			return surfaceMaterials.GetDescription(handle);
		}

		// ------ Colliders -------
		ColliderHandle Add(const ColliderDescription& desc)
		{
			Validate(desc);
			WarnIfStaticShapeOnDynamicBody(desc.owner, desc.shape, desc.isTrigger);

			auto handle = colliders.Add(desc, shapes, rigidbodies, softbodies, broadPhase);

			// Add to triggers if the added collider is trigger.
			if (desc.isTrigger)
			{
				triggers.AddTrigger(handle);
				return handle;
			}

			if (desc.owner.GetOwnerType() == OwnerType::Rigidbody)
			{
				// TODO: If this gets slow for complex colliders, we can utilize a mark diry flag and update all before a time step.
				rigidbodies.UpdateAutomaticMassProperties(desc.owner.GetOwnerHandle(), colliders, joints, shapes);

				// The anchors are in the old mass frame.
				RemoveContactsOf(RigidbodyHandle(desc.owner.GetOwnerHandle()));

				MarkToWake(RigidbodyHandle(desc.owner.GetOwnerHandle()));
			}
			else if (desc.owner.GetOwnerType() == OwnerType::Softbody)
			{
				MarkToWake(SoftbodyHandle(desc.owner.GetOwnerHandle()));
			}
			else
			{
				MarkToWakeAroundCollider(handle);
			}

			return handle;
		}

		ColliderRef GetReference(ColliderHandle handle)
		{
			return ColliderRef(handle, this);
		}

		// The filter allows more for these: they look for pairs again next step.
		void MarkForPairSearch(const ColliderHandle collider)
		{
			broadPhase.SetIgnoreCachedPairs(colliders.colliders[collider].broadPhaseProxy);
		}

		void MarkForPairSearch(const OwnerHandle owner)
		{
			if (owner.GetOwnerType() == OwnerType::Rigidbody)
			{
				for (const ColliderHandle collider : rigidbodies.GetAttachedColliders(RigidbodyHandle(owner.GetOwnerHandle())))
					MarkForPairSearch(collider);
			}
			else if (owner.GetOwnerType() == OwnerType::Softbody)
			{
				for (const ColliderHandle collider : softbodies.GetAttachedColliders(SoftbodyHandle(owner.GetOwnerHandle())))
					MarkForPairSearch(collider);
			}
		}

		// Every collider searches its pairs again. Used when the collision matrix changes: blocked pairs end on their own, allowed ones are found here.
		void MarkAllForPairSearch()
		{
			for (int i = 0; i < (int)colliders.colliders.size(); i++)
			{
				if (colliders.ColliderExists(ColliderHandle(i)))
					MarkForPairSearch(ColliderHandle(i));
			}
		}

		void IgnoreCollision(const ColliderHandle a, const ColliderHandle b, bool ignore = true)
		{
			QT_ASSERT(colliders.ColliderExists(a) && colliders.ColliderExists(b), "IgnoreCollision: a collider doesn't exist");
			QT_ASSERT(a != b, "IgnoreCollision: a collider with itself");

			// Ignored pairs end on their own in the broad phase; allowed ones must be searched for again.
			if (collisionFilter.SetIgnored(a, b, ignore))
			{
				MarkForPairSearch(a);
				MarkForPairSearch(b);
			}

			const Collider& colA = colliders.colliders[a];
			const Collider& colB = colliders.colliders[b];

			MarkToWake(colA.owner);
			MarkToWake(colB.owner);
		}

		void Remove(const ColliderHandle handle)
		{
			QT_ASSERT(colliders.ColliderExists(handle), "Removing a collider that doesn't exist");

			const Collider& col = colliders.colliders[handle];
			const OwnerHandle owner = col.owner;
			const bool isTrigger = col.GetIsTrigger();

			// Remove first from trigger system
			triggers.OnColliderRemoved(handle);

			// Wake bodies.
			if (!isTrigger)
			{
				if (owner.GetOwnerType() == OwnerType::None)
					MarkToWakeAroundCollider(handle);
				else
					MarkToWake(owner);
			}

			// Remove contacts
			if (!isTrigger)
				contactCache.RemovePairsOf(handle, contactConstraints);

			colliders.Remove(handle, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);

			// TODO: If this gets slow for complex colliders, we can utilize a mark diry flag and update all before a time step.
			if (!isTrigger && owner.GetOwnerType() == OwnerType::Rigidbody)
			{
				rigidbodies.UpdateAutomaticMassProperties(owner.GetOwnerHandle(), colliders, joints, shapes);

				// The anchors are in the old mass frame.
				RemoveContactsOf(RigidbodyHandle(owner.GetOwnerHandle()));
			}
		}

		// Removes the contacts of every collider of the body.
		// They will be regenerated at next time step if the object still collides.
		void RemoveContactsOf(const RigidbodyHandle body)
		{
			for (const ColliderHandle collider : rigidbodies.GetAttachedColliders(body))
				contactCache.RemovePairsOf(collider, contactConstraints);
		}

		// The collider that alone uses the shape. Invalid when the shape is shared or unused.
		// Scans the colliders once if the owner isn't known (the shape went from shared to one user).
		ColliderHandle FindShapeOwner(const ShapeHandle shape)
		{
			if (shapes.GetUserCount(shape) != 1)
				return ColliderHandle();

			const ColliderHandle known = shapes.GetKnownOwner(shape);
			if (known.IsValid())
				return known;

			// Freed collider slots have no shape, so only live colliders match.
			for (int i = 0; i < (int)colliders.colliders.size(); i++)
			{
				if (colliders.colliders[i].shape == shape)
				{
					shapes.SetKnownOwner(shape, ColliderHandle(i));
					return ColliderHandle(i);
				}
			}

			QT_ASSERT(false, "A shape with one user has no collider using it");
			return ColliderHandle();
		}

		// After a collider's shape changed in place: its bounds, its body's automatic mass properties, its contacts, and waking.
		void OnColliderShapeChanged(const ColliderHandle handle)
		{
			const Collider& col = colliders.GetInternalCollider(handle);
			const PhysicsWorldOptions& options = GetWorldOptions();
			const bool wakes = !col.GetIsTrigger();

			switch (col.owner.GetOwnerType())
			{
			case OwnerType::Rigidbody:
			{
				const RigidbodyHandle body = col.owner.GetOwnerHandle();
				const Math::Pose massPose = rigidbodies.GetInternalLocalMassPose(body);

				// Mass first: collider poses are kept in the mass frame.
				rigidbodies.UpdateAutomaticMassProperties(body, colliders, joints, shapes);
				colliders.UpdateRigidbodyColliders(body, rigidbodies, shapes, broadPhase, options.broadPhaseMargin, options.speculativeDistance);
				rigidbodies.MarkCollidersDirty(body);

				// A moved mass frame leaves the contact anchors behind: drop them. Otherwise the pairs just detect again.
				const Math::Pose& newMassPose = rigidbodies.GetInternalLocalMassPose(body);
				if (!(newMassPose.position == massPose.position) || !(newMassPose.rotation == massPose.rotation))
					RemoveContactsOf(body);
				else
					contactCache.ForceClearDetectionPoses(handle);

				if (wakes)
					MarkToWake(body);
				break;
			}
			case OwnerType::None:
			{
				// Bodies around the old bounds, then around the new ones.
				if (wakes)
					MarkToWakeAroundCollider(handle);

				broadPhase.UpdateProxy(col.broadPhaseProxy, shapes.ComputeBounds(col.shape, colliders.GetInternalColliderWorldPose(handle)), 0.0f);
				contactCache.ForceClearDetectionPoses(handle);

				if (wakes)
					MarkToWakeAroundCollider(handle);
				break;
			}
			case OwnerType::Softbody:
			{
				// Soft contacts are made again every step: only the bounds.
				Math::Bounds bounds = shapes.ComputeBounds(col.shape, Math::Pose::Identity());
				bounds.min -= options.speculativeDistance;
				bounds.max += options.speculativeDistance;
				broadPhase.UpdateProxy(col.broadPhaseProxy, bounds, options.broadPhaseMargin);

				if (wakes)
					MarkToWake(SoftbodyHandle(col.owner.GetOwnerHandle()));
				break;
			}
			default:
				break;
			}
		}

		// The contact that begun/ended during the last step.
		// Valid until next step starts.
		ContactEvents GetContactEvents() const
		{
			return contactCache.GetContactEvents();
		}

		// The number of points of the contact between two colliders at the end of the last step: 0 if they have no contact.
		int GetContactPointCount(ColliderHandle a, ColliderHandle b) const;

		// Fills up to 'capacity' points of their contact as it was at the end of the last step.
		// Returns the number written.
		int GetContactPoints(ColliderHandle a, ColliderHandle b, ContactPointInfo* outPoints, int capacity) const;

		// Gets the trigger events of the last step.
		// Valid until next step starts.
		TriggerEvents GetTriggerEvents() const 
		{ 
			return triggers.GetEvents();
		}
		
		// The colliders inside the trigger after the last step, sorted by handle.
		// Valid until the next step.
		Collections::Span<ColliderHandle> GetTriggerOverlaps(ColliderHandle trigger) const
		{
			QT_ASSERT(colliders.ColliderExists(trigger) && colliders.colliders[trigger].GetIsTrigger(), "GetTriggerOverlaps needs an existing trigger collider");
			return triggers.GetOverlaps(trigger);
		}

		// The number of the visitor's elements inside the trigger now. Runs the same test as GetTriggerElements:
		// to get the elements, call GetTriggerElements with a large enough capacity instead.
		int GetTriggerElementCount(ColliderHandle trigger, ColliderHandle visitor) const;

		// Fills up to 'capacity' of the visitor's elements inside the trigger now, computed on request. Softbody visitors only for now.
		// Returns the number written.
		int GetTriggerElements(ColliderHandle trigger, ColliderHandle visitor, TriggerElement* outElements, int capacity) const;

		// The visitor's elements inside the trigger now, computed on request. Clears 'outElements' first.
		void GetTriggerElements(ColliderHandle trigger, ColliderHandle visitor, std::vector<TriggerElement>& outElements) const;

		// ------ Queries ------
		// Closest hit.
		bool Raycast(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
		{
			QT_PROFILE_SCOPE("Raycast");
			Validate(ray);

			bool found = false;
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hit = h;
					found = true;
					return h.distance;            // only nearer hits from now on
				});
			return found;
		}

		// Any hit: stop at the first.
		bool RaycastAny(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
		{
			QT_PROFILE_SCOPE("Raycast Any");
			Validate(ray);

			bool found = false;
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hit = h;
					found = true;
					return -1.0f;
				});
			return found;
		}

		// Every hit up to capacity results, nearest first.
		// Returns the number of hits added to 'outHits'.
		int RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult* outHits, const int capacity)
		{
			QT_PROFILE_SCOPE("Raycast All");
			Validate(ray);
			QT_ASSERT(capacity >= 0 && (outHits != nullptr || capacity == 0), "RaycastAll needs a buffer for 'capacity' hits");

			if (capacity <= 0)
				return 0;

			int count = 0;
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					return InsertNearest(outHits, count, capacity, h, ray.distance);
				});
			return count;
		}

		// Every hit, nearest first. Does not clear the given vector, just appends to it.
		// Returns the number of hits.
		int RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, std::vector<RaycastResult>& hits)
		{
			QT_PROFILE_SCOPE("Raycast All");
			Validate(ray);

			const size_t startSize = hits.size();
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hits.push_back(h);
					return ray.distance;       // keep the full length
				});

			// Sort nearest - far.
			std::sort(hits.begin() + startSize, hits.end(), [](const RaycastResult& a, const RaycastResult& b) { return a.distance < b.distance; });
			return (int)(hits.size() - startSize);
		}

		// Closest hit.
		bool Spherecast(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Sphere Cast");
			Validate(path);
			return ShapecastClosest(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hit);
		}

		// Any hit: stop at the first.
		bool SpherecastAny(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Sphere Cast Any");
			Validate(path);
			return ShapecastAnyHit(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hit);
		}

		// Every hit, nearest first. Does not clear the given vector, just appends to it.
		// Returns the number of hits.
		int SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
		{
			QT_PROFILE_SCOPE("Sphere Cast All");
			Validate(path);
			return ShapecastAllHits(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hits);
		}

		// Writes up to 'capacity' hits, nearest first.
		// Returns the number written.
		int SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult* outHits, const int capacity)
		{
			QT_PROFILE_SCOPE("Sphere Cast All");
			Validate(path);
			return ShapecastAllHits(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, outHits, capacity);
		}

		bool Capsulecast(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Capsule Cast");
			Validate(path);
			return ShapecastClosest(Capsule(capsule), rotation, path, layerMask, hitTriggers, hit);
		}

		bool CapsulecastAny(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Capsule Cast Any");
			Validate(path);
			return ShapecastAnyHit(Capsule(capsule), rotation, path, layerMask, hitTriggers, hit);
		}

		// Every hit, nearest first. Does not clear the given vector, just appends to it.
		// Returns the number of hits.
		int CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
		{
			QT_PROFILE_SCOPE("Capsule Cast All");
			Validate(path);
			return ShapecastAllHits(Capsule(capsule), rotation, path, layerMask, hitTriggers, hits);
		}

		// Writes up to 'capacity' hits, nearest first.
		// Returns the number written.
		int CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity)
		{
			QT_PROFILE_SCOPE("Capsule Cast All");
			Validate(path);
			return ShapecastAllHits(Capsule(capsule), rotation, path, layerMask, hitTriggers, outHits, capacity);
		}

		bool Boxcast(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Box Cast");
			Validate(path);
			return ShapecastClosest(Box(box), rotation, path, layerMask, hitTriggers, hit);
		}

		bool BoxcastAny(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
		{
			QT_PROFILE_SCOPE("Box Cast Any");
			Validate(path);
			return ShapecastAnyHit(Box(box), rotation, path, layerMask, hitTriggers, hit);
		}

		// Every hit, nearest first. Does not clear the given vector, just appends to it.
		// Returns the number of hits.
		int BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
		{
			QT_PROFILE_SCOPE("Box Cast All");
			Validate(path);
			return ShapecastAllHits(Box(box), rotation, path, layerMask, hitTriggers, hits);
		}

		// Writes up to 'capacity' hits, nearest first.
		// Returns the number written.
		int BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity)
		{
			QT_PROFILE_SCOPE("Box Cast All");
			Validate(path);
			return ShapecastAllHits(Box(box), rotation, path, layerMask, hitTriggers, outHits, capacity);
		}

		// Appends every collider overlapping the sphere.
		// Returns the number added.
		int OverlapSphere(const Sphere& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Sphere");
			return OverlapAll(sphere, worldPose, layerMask, hitTriggers, outResult);
		}

		// Writes up to 'capacity' colliders overlapping the sphere.
		// Returns the number written.
		int OverlapSphere(const Sphere& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
		{
			QT_PROFILE_SCOPE("Overlap Sphere");
			return OverlapAll(sphere, worldPose, layerMask, hitTriggers, outColliders, capacity);
		}

		// Appends every collider overlapping the capsule.
		// Returns the number added.
		int OverlapCapsule(const Capsule& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Capsule");
			return OverlapAll(capsule, worldPose, layerMask, hitTriggers, outResult);
		}

		// Writes up to 'capacity' colliders overlapping the capsule.
		// Returns the number written.
		int OverlapCapsule(const Capsule& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
		{
			QT_PROFILE_SCOPE("Overlap Capsule");
			return OverlapAll(capsule, worldPose, layerMask, hitTriggers, outColliders, capacity);
		}

		// Appends every collider overlapping the box.
		// Returns the number added.
		int OverlapBox(const Box& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Box");
			return OverlapAll(box, worldPose, layerMask, hitTriggers, outResult);
		}

		// Writes up to 'capacity' colliders overlapping the box.
		// Returns the number written.
		int OverlapBox(const Box& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
		{
			QT_PROFILE_SCOPE("Overlap Box");
			return OverlapAll(box, worldPose, layerMask, hitTriggers, outColliders, capacity);
		}

		// ------ Sleeping -------
		int GetSleepingIslandCount() const
		{
			return activityManager.GetSleepingIslandCount();
		}

		int GetSleepingBodyCount() const
		{
			int cnt = 0;
			for (int i = 1; i < rigidbodies.bodySets.size(); i++)
			{
				const RigidbodySet& set = rigidbodies.bodySets[i];

				cnt += set.Size();
			}

			for (int i = 1; i < softbodies.bodySets.size(); i++)
			{
				const SoftbodySet& set = softbodies.bodySets[i];

				cnt += set.Size();
			}

			return cnt;
		}

		bool IsSleeping(RigidbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The rigidbody doesn't exist");
			return rigidbodies.IsRigidbodySleeping(handle);
		}

		bool IsSleeping(SoftbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The softbody doesn't exist");
			return softbodies.IsSoftbodySleeping(handle);
		}

		bool IsSleepCandidate(RigidbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The rigidbody doesn't exist");
			return rigidbodies.IsRigidbodySleepCandidate(handle);
		}

		bool IsSleepCandidate(SoftbodyHandle handle) const
		{
			QT_ASSERT(BodyExists(handle), "The softbody doesn't exist");
			return softbodies.IsSoftbodySleepCandidate(handle);
		}

		void MarkToWake(RigidbodyHandle handle)
		{
			if (!handle.IsValid())
				return;

			activityManager.MarkToWake(handle, rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints);
		}

		void MarkToWake(SoftbodyHandle handle)
		{
			if (!handle.IsValid())
				return;

			activityManager.MarkToWake(handle, rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints);
		}

		void MarkToWake(OwnerHandle handle)
		{
			if (handle.GetOwnerType() == OwnerType::Rigidbody)
				MarkToWake(RigidbodyHandle(handle.GetOwnerHandle()));
			else if (handle.GetOwnerType() == OwnerType::Softbody)
				MarkToWake(SoftbodyHandle(handle.GetOwnerHandle()));
		}

		// Marks all bodies overlapping the given collider's bounds.
		void MarkToWakeAroundCollider(ColliderHandle handle)
		{
			Collider& col = colliders.GetInternalCollider(handle);

			// Wake up any nearby bodies.
			Math::Bounds bounds = broadPhase.GetBounds(col.broadPhaseProxy);

			broadPhase.QueryStatic(bounds, [&](const ColliderHandle nearbyColHandle)
				{
					MarkToWake(colliders.GetInternalCollider(nearbyColHandle).owner);

					// Continue
					return true;
				});
		}

		// Marks the sleeping bodies in a field's region, on the layers it affects.
		void MarkToWakeInRegion(const ForceFieldDescription& desc)
		{
			broadPhase.QueryStatic(desc.region.ComputeBounds(), [&](const ColliderHandle handle)
				{
					const Collider& col = colliders.GetInternalCollider(handle);
					if (!col.GetIsTrigger() && desc.layerMask.CheckLayer(col.GetLayer()))
						MarkToWake(col.owner);

					return true;
				});
		}

		void WakeAll()
		{
			activityManager.WakeAll(rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints);
		}

		// ------ Forces -------

		// Pushes every body within the explosion's radius and falloff away from its centre, once, waking them.
		void Explode(const Explosion& explosion);

		// Adds a region that pushes or pulls the bodies inside it every step, waking the sleeping ones it covers.
		ForceFieldHandle Add(const ForceFieldDescription& desc)
		{
			Validate(desc);
			MarkToWakeInRegion(desc);
			return forceFields.Add(desc);
		}

		ForceFieldRef GetReference(ForceFieldHandle handle)
		{
			return ForceFieldRef(handle, this);
		}

		ForceFieldDescription GetDescription(ForceFieldHandle handle) const
		{
			QT_ASSERT(forceFields.FieldExists(handle), "The force field doesn't exist");
			return forceFields.GetDescription(handle);
		}

		bool FieldExists(ForceFieldHandle handle) const
		{
			return forceFields.FieldExists(handle);
		}

		// Removes a field, waking the sleeping bodies it covered.
		void Remove(ForceFieldHandle handle)
		{
			QT_ASSERT(forceFields.FieldExists(handle), "Removing a force field that doesn't exist");
			MarkToWakeInRegion(forceFields.GetDescription(handle));
			forceFields.Remove(handle);
		}

		// ------ Debug view & Statistics -------
		const ContactPairCacheStats& GetContactCacheStats() const 
		{
			return contactCache.GetStats();
		}

		const SolverColourStats& GetSolverColourStats() const
		{
			return solver.GetColourStats();
		}

		// Draws the world as 'settings' says. Call between steps not during them.
		void DebugDraw(DebugRenderer& renderer, const DebugDrawSettings& settings) const;

		// Clears the simulation of all bodies.
		void Clear();
	};
}
