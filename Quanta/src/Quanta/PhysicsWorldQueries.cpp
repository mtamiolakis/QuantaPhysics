#include <qtpch.h>

#include "PhysicsWorld.h"

#include <Quanta/Profiler/Profiler.h>

#include <algorithm>

namespace Quanta
{
	// The kind of part a query hits on a shape type. Convex shapes are hit as a whole.
	static ShapeFeature FeatureOf(ShapeType type)
	{
		switch (type)
		{
		case ShapeType::TriangleMesh:
		case ShapeType::HeightField:        return ShapeFeature::Triangle;
		case ShapeType::SoftbodyParticles:  return ShapeFeature::SoftParticle;
		case ShapeType::SoftbodySegments:   return ShapeFeature::SoftSegment;
		case ShapeType::SoftbodyTriangles:  return ShapeFeature::SoftTriangle;
		default:                            return ShapeFeature::Convex;
		}
	}

	bool PhysicsWorld::RaycastCollider(const Math::Ray& r, const ColliderHandle colHandle, const Collider& col, RaycastResult& hit)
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
		hit.feature = FeatureOf(col.shape.GetShapeType());
		hit.index = shapeHit.index;
		hit.barycentric = shapeHit.barycentric;

		return true;
	}

	template <typename OnHit>
	void PhysicsWorld::RaycastQuery(const Math::Ray& ray, const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit)
	{
		RefreshSoftbodyCollidersForQueries();
		broadPhase.Raycast(ray, [&](ColliderHandle c, float& maxDistance)
			{
				const Collider& col = colliders.colliders[c];
				if (!layerMask.Contains(col.GetLayer()))
					return true;

				// Ignore trigger colliders
				if (!hitTriggers && col.IsTrigger())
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

	template <typename T, typename OnHit>
	void PhysicsWorld::ShapecastQuery(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path,
		const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit)
	{
		const Math::Pose start(path.origin, rotation);
		const Math::Vector3 translation = path.distance * path.direction;

		RefreshSoftbodyCollidersForQueries();
		broadPhase.SweepBox(shape.ComputeBounds(start), path.direction, path.distance, [&](ColliderHandle c, float& maxDistance)
			{
				const Collider& col = colliders.colliders[c];
				if (!layerMask.Contains(col.GetLayer()))
					return true;

				// Ignore trigger colliders
				if (!hitTriggers && col.IsTrigger())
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
				hit.feature = FeatureOf(col.shape.GetShapeType());
				hit.index = shapeHit.index;
				hit.barycentric = shapeHit.barycentric;

				maxDistance = onHit(hit);
				return maxDistance >= 0.0f;
			});
	}

	template <typename T, typename F>
	void PhysicsWorld::OverlapQuery(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, F&& onHit)
	{
		Validate(shape, worldPose);

		RefreshSoftbodyCollidersForQueries();
		broadPhase.Query(shape.ComputeBounds(worldPose), [&](ColliderHandle c)
			{
				// TODO: Store collider information within the broad phase so that we avoid dual search in arrays.
				const Collider& col = colliders.colliders[c];
				if (!layerMask.Contains(col.GetLayer()))
					return true;

				if (!hitTriggers && col.IsTrigger())
					return true;

				if (!OverlapCollider(shape, worldPose, c, col))
					return true;

				return onHit(c);
			});
	}

	template <typename T>
	int PhysicsWorld::OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
	{
		const size_t startSize = outResult.size();
		OverlapQuery(shape, worldPose, layerMask, hitTriggers, [&](const ColliderHandle c)
			{
				outResult.push_back(c);
				return true;
			});
		return (int)(outResult.size() - startSize);
	}

	template <typename T>
	int PhysicsWorld::OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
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

	template <typename T>
	float PhysicsWorld::InsertNearest(T* hits, int& count, const int capacity, const T& hit, const float maxDistance)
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

	template <typename T>
	bool PhysicsWorld::ShapecastClosest(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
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

	template <typename T>
	bool PhysicsWorld::ShapecastAnyHit(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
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

	template <typename T>
	int PhysicsWorld::ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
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

	template <typename T>
	int PhysicsWorld::ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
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

	bool PhysicsWorld::Raycast(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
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

	bool PhysicsWorld::RaycastAny(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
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

	int PhysicsWorld::RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult* outHits, const int capacity)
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

	int PhysicsWorld::RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, std::vector<RaycastResult>& hits)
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

	bool PhysicsWorld::Spherecast(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Sphere Cast");
		Validate(path);
		return ShapecastClosest(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hit);
	}

	bool PhysicsWorld::SpherecastAny(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Sphere Cast Any");
		Validate(path);
		return ShapecastAnyHit(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hit);
	}

	int PhysicsWorld::SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
	{
		QT_PROFILE_SCOPE("Sphere Cast All");
		Validate(path);
		return ShapecastAllHits(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, hits);
	}

	int PhysicsWorld::SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult* outHits, const int capacity)
	{
		QT_PROFILE_SCOPE("Sphere Cast All");
		Validate(path);
		return ShapecastAllHits(Sphere(sphere), Math::Quaternion::Identity(), path, layerMask, hitTriggers, outHits, capacity);
	}

	bool PhysicsWorld::Capsulecast(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Capsule Cast");
		Validate(path);
		return ShapecastClosest(Capsule(capsule), rotation, path, layerMask, hitTriggers, hit);
	}

	bool PhysicsWorld::CapsulecastAny(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Capsule Cast Any");
		Validate(path);
		return ShapecastAnyHit(Capsule(capsule), rotation, path, layerMask, hitTriggers, hit);
	}

	int PhysicsWorld::CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
	{
		QT_PROFILE_SCOPE("Capsule Cast All");
		Validate(path);
		return ShapecastAllHits(Capsule(capsule), rotation, path, layerMask, hitTriggers, hits);
	}

	int PhysicsWorld::CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
		ShapecastResult* outHits, const int capacity)
	{
		QT_PROFILE_SCOPE("Capsule Cast All");
		Validate(path);
		return ShapecastAllHits(Capsule(capsule), rotation, path, layerMask, hitTriggers, outHits, capacity);
	}

	bool PhysicsWorld::Boxcast(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Box Cast");
		Validate(path);
		return ShapecastClosest(Box(box), rotation, path, layerMask, hitTriggers, hit);
	}

	bool PhysicsWorld::BoxcastAny(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit)
	{
		QT_PROFILE_SCOPE("Box Cast Any");
		Validate(path);
		return ShapecastAnyHit(Box(box), rotation, path, layerMask, hitTriggers, hit);
	}

	int PhysicsWorld::BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits)
	{
		QT_PROFILE_SCOPE("Box Cast All");
		Validate(path);
		return ShapecastAllHits(Box(box), rotation, path, layerMask, hitTriggers, hits);
	}

	int PhysicsWorld::BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
		ShapecastResult* outHits, const int capacity)
	{
		QT_PROFILE_SCOPE("Box Cast All");
		Validate(path);
		return ShapecastAllHits(Box(box), rotation, path, layerMask, hitTriggers, outHits, capacity);
	}

	int PhysicsWorld::OverlapSphere(const SphereDescription& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
	{
		QT_PROFILE_SCOPE("Overlap Sphere");
		return OverlapAll(Sphere(sphere), worldPose, layerMask, hitTriggers, outResult);
	}

	int PhysicsWorld::OverlapSphere(const SphereDescription& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
	{
		QT_PROFILE_SCOPE("Overlap Sphere");
		return OverlapAll(Sphere(sphere), worldPose, layerMask, hitTriggers, outColliders, capacity);
	}

	int PhysicsWorld::OverlapCapsule(const CapsuleDescription& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
	{
		QT_PROFILE_SCOPE("Overlap Capsule");
		return OverlapAll(Capsule(capsule), worldPose, layerMask, hitTriggers, outResult);
	}

	int PhysicsWorld::OverlapCapsule(const CapsuleDescription& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
	{
		QT_PROFILE_SCOPE("Overlap Capsule");
		return OverlapAll(Capsule(capsule), worldPose, layerMask, hitTriggers, outColliders, capacity);
	}

	int PhysicsWorld::OverlapBox(const BoxDescription& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
	{
		QT_PROFILE_SCOPE("Overlap Box");
		return OverlapAll(Box(box), worldPose, layerMask, hitTriggers, outResult);
	}

	int PhysicsWorld::OverlapBox(const BoxDescription& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity)
	{
		QT_PROFILE_SCOPE("Overlap Box");
		return OverlapAll(Box(box), worldPose, layerMask, hitTriggers, outColliders, capacity);
	}
}
