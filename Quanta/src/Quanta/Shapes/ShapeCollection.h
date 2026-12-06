#pragma once

#include <Quanta/Diagnostics/Assert.h>

#include <vector>
#include <Quanta/Shapes/ShapeMemoryLocation.h>
#include <Quanta/Handles/ShapeHandle.h>

// Descriptions
#include <Quanta/Shapes/SphereDescription.h>
#include <Quanta/Shapes/BoxDescription.h>
#include <Quanta/Shapes/CapsuleDescription.h>
#include <Quanta/Shapes/TriangleMeshDescription.h>
#include <Quanta/Shapes/HeightFieldDescription.h>
#include <Quanta/Shapes/SoftbodyParticlesShapeDescription.h>
#include <Quanta/Shapes/SoftbodySegmentsShapeDescription.h>
#include <Quanta/Shapes/SoftbodyTrianglesShapeDescription.h>

// Shapes
#include <Quanta/Shapes/ShapeTypeSet.h>
#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>
#include <Quanta/Shapes/TriangleMesh.h>
#include <Quanta/Shapes/HeightField.h>
#include <Quanta/Shapes/SoftbodyParticlesShape.h>
#include <Quanta/Shapes/SoftbodySegmentsShape.h>
#include <Quanta/Shapes/SoftbodyTrianglesShape.h>
#include <Quanta/Shapes/ConvexHullDescription.h>
#include <Quanta/Shapes/ConvexHullBuilder.h>
#include <Quanta/Shapes/ConvexHull.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>

#include <tuple>
#include <array>

namespace Quanta
{
	// Every shape type, once. The storage and the category lookup are both built from this list.
	template <typename... Shapes>
	struct ShapeList
	{
		using TypeSets = std::tuple<ShapeTypeSet<Shapes>...>;

		// Each shape type's category, indexed by its ShapeType, read from the shapes' own constants.
		static constexpr std::array<ShapeCategory, (size_t)ShapeType::Count> Categories()
		{
			std::array<ShapeCategory, (size_t)ShapeType::Count> categories = {};
			((categories[(size_t)Shapes::Type] = Shapes::Category), ...);
			return categories;
		}

		static constexpr bool InTypeOrder()
		{
			size_t index = 0;
			bool inOrder = true;
			((inOrder = inOrder && (size_t)Shapes::Type == index++), ...);
			return inOrder;
		}

		static_assert(sizeof...(Shapes) == (size_t)ShapeType::Count, "Every shape type must be in the list");
		static_assert(InTypeOrder(), "Shapes must be listed in ShapeType order");
	};

	using AllShapes = ShapeList<Sphere, Box, Capsule, ConvexHull, TriangleMesh, HeightField, SoftbodyParticlesShape, SoftbodySegmentsShape, SoftbodyTrianglesShape>;

	struct ShapeUsers
	{
		uint32_t count = 0;
		ColliderHandle owner;   // Invalid unless known
	};

	class ShapeCollection
	{
	private:
		template <typename T>
		ShapeTypeSet<T>& GetTypeSet()
		{
			return std::get<ShapeTypeSet<T>>(typeSets);
		}

		template <typename T>
		const ShapeTypeSet<T>& GetTypeSet() const
		{
			return std::get<ShapeTypeSet<T>>(typeSets);
		}

		// We never iterate over shapes directly. So it is acceptable to allow empty slots
		// within the shape arrays. This eliminates one extra lookup compared to the way we
		// handle mapping on other collections

		AllShapes::TypeSets typeSets;

		std::array<std::vector<ShapeUsers>, (size_t)ShapeType::Count> users;

		static constexpr std::array<ShapeCategory, (size_t)ShapeType::Count> kCategories = AllShapes::Categories();

	public:
		ShapeCollection()
		{}

		static constexpr ShapeCategory GetCategory(ShapeType type) { return kCategories[(size_t)type]; }

		ShapeHandle Add(const BoxDescription& desc)
		{
			const int index = GetTypeSet<Box>().Add(desc);

			return ShapeHandle(Box::Type, index);
		}

		ShapeHandle Add(const SphereDescription& desc)
		{
			const int index = GetTypeSet<Sphere>().Add(desc);

			return ShapeHandle(Sphere::Type, index);
		}

		ShapeHandle Add(const CapsuleDescription& desc)
		{
			const int index = GetTypeSet<Capsule>().Add(desc);

			return ShapeHandle(Capsule::Type, index);
		}

		ShapeHandle Add(const ConvexHullDescription& desc)
		{
			const int index = GetTypeSet<ConvexHull>().Add(desc);

			return ShapeHandle(ConvexHull::Type, index);
		}

		ShapeHandle Add(const TriangleMeshDescription& desc)
		{
			const int index = GetTypeSet<TriangleMesh>().Add(desc);

			return ShapeHandle(TriangleMesh::Type, index);
		}

		ShapeHandle Add(const HeightFieldDescription& desc)
		{
			const int index = GetTypeSet<HeightField>().Add(desc);
			return ShapeHandle(HeightField::Type, index);
		}

		ShapeHandle Add(const SoftbodyParticlesShapeDescription& desc)
		{
			const int index = GetTypeSet<SoftbodyParticlesShape>().Add(desc);

			return ShapeHandle(SoftbodyParticlesShape::Type, index);
		}

		ShapeHandle Add(const SoftbodySegmentsShapeDescription& desc)
		{
			const int index = GetTypeSet<SoftbodySegmentsShape>().Add(desc);

			return ShapeHandle(SoftbodySegmentsShape::Type, index);
		}

		ShapeHandle Add(const SoftbodyTrianglesShapeDescription& desc)
		{
			const int index = GetTypeSet<SoftbodyTrianglesShape>().Add(desc);

			return ShapeHandle(SoftbodyTrianglesShape::Type, index);
		}

		void Remove(const ShapeHandle handle)
		{
			QT_ASSERT(handle.GetShapeTypeIndex() < (int)ShapeType::Count, "Invalid shape handle: unknown shape type");

			const int shapeIndex = handle.GetIndex();

			switch (handle.GetShapeType())
			{
				// Convex
				case ShapeType::Sphere:  
					GetTypeSet<Sphere>().Remove(shapeIndex);
					break;
				case ShapeType::Box:     
					GetTypeSet<Box>().Remove(shapeIndex);
					break;
				case ShapeType::Capsule:
					GetTypeSet<Capsule>().Remove(shapeIndex);
					break;
				case ShapeType::ConvexHull:
					GetTypeSet<ConvexHull>().Remove(shapeIndex);
					break;

				// Non-Convex
				case ShapeType::TriangleMesh:
					GetTypeSet<TriangleMesh>().Remove(shapeIndex);
					break;
				case ShapeType::HeightField:
					GetTypeSet<HeightField>().Remove(shapeIndex);
					break;

				// Dynamic
				case ShapeType::SoftbodyParticles:
					GetTypeSet<SoftbodyParticlesShape>().Remove(shapeIndex);
					break;
				case ShapeType::SoftbodySegments:
					GetTypeSet<SoftbodySegmentsShape>().Remove(shapeIndex);
					break;
				case ShapeType::SoftbodyTriangles:
					GetTypeSet<SoftbodyTrianglesShape>().Remove(shapeIndex);
					break;
				default: QT_ASSERT(false, "Unknown shape type"); break;
			}
		}

		bool ShapeExists(const ShapeHandle handle) const
		{
			const int index = handle.GetIndex();
			switch (handle.GetShapeType())
			{
			case ShapeType::Sphere:            return GetTypeSet<Sphere>().ShapeExists(index);
			case ShapeType::Box:               return GetTypeSet<Box>().ShapeExists(index);
			case ShapeType::Capsule:           return GetTypeSet<Capsule>().ShapeExists(index);
			case ShapeType::ConvexHull:        return GetTypeSet<ConvexHull>().ShapeExists(index);
			case ShapeType::TriangleMesh:      return GetTypeSet<TriangleMesh>().ShapeExists(index);
			case ShapeType::HeightField:       return GetTypeSet<HeightField>().ShapeExists(index);
			case ShapeType::SoftbodyParticles: return GetTypeSet<SoftbodyParticlesShape>().ShapeExists(index);
			case ShapeType::SoftbodySegments:  return GetTypeSet<SoftbodySegmentsShape>().ShapeExists(index);
			case ShapeType::SoftbodyTriangles: return GetTypeSet<SoftbodyTrianglesShape>().ShapeExists(index);
			default:                           return false;
			}
		}

		// How many colliders use the shape.
		uint32_t GetUserCount(const ShapeHandle handle) const
		{
			const std::vector<ShapeUsers>& typeUsers = users[handle.GetShapeTypeIndex()];
			return handle.GetIndex() < (int)typeUsers.size() ? typeUsers[handle.GetIndex()].count : 0;
		}

		// Caches the owner a scan found.
		// Valid while the shape has 1 user.
		void SetKnownOwner(const ShapeHandle handle, const ColliderHandle collider)
		{
			ShapeUsers& shapeUsers = users[handle.GetShapeTypeIndex()][handle.GetIndex()];
			QT_ASSERT(shapeUsers.count == 1, "Only a shape with one user has an owner");
			shapeUsers.owner = collider;
		}

		// The collider that alone uses the shape, if known. 
		// Invalid when the shape is shared, unused, or its owner isn't known yet.
		ColliderHandle GetKnownOwner(const ShapeHandle handle) const
		{
			const std::vector<ShapeUsers>& typeUsers = users[handle.GetShapeTypeIndex()];
			if (handle.GetIndex() >= (int)typeUsers.size() || typeUsers[handle.GetIndex()].count != 1)
				return ColliderHandle();

			return typeUsers[handle.GetIndex()].owner;
		}

		// Called when a collider starts using the shape.
		void AddUser(const ShapeHandle handle, const ColliderHandle collider)
		{
			std::vector<ShapeUsers>& typeUsers = users[handle.GetShapeTypeIndex()];
			if (handle.GetIndex() >= (int)typeUsers.size())
				typeUsers.resize(handle.GetIndex() + 1);

			ShapeUsers& shapeUsers = typeUsers[handle.GetIndex()];
			shapeUsers.count++;
			shapeUsers.owner = shapeUsers.count == 1 ? collider : ColliderHandle();
		}

		// Called when a collider stops using the shape. Dropping to one user leaves the owner unknown.
		void RemoveUser(const ShapeHandle handle, const ColliderHandle collider)
		{
			ShapeUsers& shapeUsers = users[handle.GetShapeTypeIndex()][handle.GetIndex()];
			QT_ASSERT(shapeUsers.count > 0, "Removing a user from a shape that has none");

			shapeUsers.count--;
			if (shapeUsers.owner == collider || shapeUsers.count == 0)
				shapeUsers.owner = ColliderHandle();
		}

		template <typename ShapeDesc>
		ShapeDesc GetDescription(const ShapeHandle handle) const
		{
			constexpr ShapeType type = ShapeDesc::Type;
			QT_ASSERT(handle.GetShapeType() == type, "The shape handle is of a different type than the description asked for");

			return std::get<(size_t)type>(typeSets).shapes[handle.GetIndex()].ToDescription();
		}

		template <typename Shape>
		const Shape& Get(const ShapeHandle handle) const
		{
			QT_ASSERT(handle.GetShapeType() == Shape::Type, "The shape handle is of a different type than asked for");

			return std::get<ShapeTypeSet<Shape>>(typeSets).shapes[handle.GetIndex()];
		}

		template <typename Shape>
		Shape& Get(const ShapeHandle handle)
		{
			QT_ASSERT(handle.GetShapeType() == Shape::Type, "The shape handle is of a different type than asked for");

			return std::get<ShapeTypeSet<Shape>>(typeSets).shapes[handle.GetIndex()];
		}

		Math::Bounds ComputeBounds(const ShapeHandle handle, const Math::Pose& worldPose) const
		{
			QT_ASSERT(handle.GetShapeTypeIndex() < (int)ShapeType::Count, "Invalid shape handle: unknown shape type");
			
			const int shapeIndex = handle.GetIndex();

			switch (handle.GetShapeType())
			{
			case ShapeType::Sphere:
				return GetTypeSet<Sphere>().shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::Box:
				return GetTypeSet<Box>().shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::Capsule:
				return GetTypeSet<Capsule>().shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::ConvexHull:
				return GetTypeSet<ConvexHull>().shapes[shapeIndex].ComputeBounds(worldPose);

			case ShapeType::TriangleMesh:
				return GetTypeSet<TriangleMesh>().shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::HeightField:
				return GetTypeSet<HeightField>().shapes[shapeIndex].ComputeBounds(worldPose);
			
			case ShapeType::SoftbodyParticles:
				return GetTypeSet<SoftbodyParticlesShape>().shapes[shapeIndex].GetBounds();
			case ShapeType::SoftbodySegments:
				return GetTypeSet<SoftbodySegmentsShape>().shapes[shapeIndex].GetBounds();
			case ShapeType::SoftbodyTriangles:
				return GetTypeSet<SoftbodyTrianglesShape>().shapes[shapeIndex].GetBounds();
			default: QT_ASSERT(false, "Unknown shape type"); break;
			}

			return Math::Bounds(worldPose.position, worldPose.position); // We should never reach here, but if we do just return an empty bounds.
		}

		// Grows world bounds to account for the shape's rotation
		void ExpandBoundsForAngularVelocity(const ShapeHandle handle, Math::Bounds& bounds, const float turn) const
		{
			const int shapeIndex = handle.GetIndex();

			switch (handle.GetShapeType())
			{
			case ShapeType::Sphere:       GetTypeSet<Sphere>().shapes[shapeIndex].ExpandBoundsForRotation(bounds, turn); break;
			case ShapeType::Box:          GetTypeSet<Box>().shapes[shapeIndex].ExpandBoundsForRotation(bounds, turn); break;
			case ShapeType::Capsule:      GetTypeSet<Capsule>().shapes[shapeIndex].ExpandBoundsForRotation(bounds, turn); break;
			case ShapeType::ConvexHull:   GetTypeSet<ConvexHull>().shapes[shapeIndex].ExpandBoundsForRotation(bounds, turn); break;
			default: break;
			}
		}

		// The inertia tensor of a shape with mass of 1.
		Quanta::Math::Matrix3x3 ComputeUnitInertiaTensor(const ShapeHandle shape) const
		{
			switch (shape.GetShapeType())
			{
			case ShapeType::Sphere:
				return Get<Sphere>(shape).ComputeUnitInertiaTensor();
			case ShapeType::Box:
				return Get<Box>(shape).ComputeUnitInertiaTensor();
			case ShapeType::Capsule:
				return Get<Capsule>(shape).ComputeUnitInertiaTensor();
			case ShapeType::ConvexHull:
				return Get<ConvexHull>(shape).ComputeUnitInertiaTensor();
			default:
				return Math::Matrix3x3::FromNumber(0);
			}
		}

		// The volume of a shape.
		float ComputeVolume(const ShapeHandle shape) const
		{
			switch (shape.GetShapeType())
			{
			case ShapeType::Sphere:
				return Get<Sphere>(shape).ComputeVolume();
			case ShapeType::Box:
				return Get<Box>(shape).ComputeVolume();
			case ShapeType::Capsule:
				return Get<Capsule>(shape).ComputeVolume();
			case ShapeType::ConvexHull:
				return Get<ConvexHull>(shape).ComputeVolume();
			default:
				return 0.0f;
			}
		}

		// Calls f with the convex shape the handle points at, as its own type.
		template <typename F>
		void VisitConvex(const ShapeHandle handle, F&& f) const
		{
			switch (handle.GetShapeType())
			{
			case ShapeType::Sphere:     f(Get<Sphere>(handle)); break;
			case ShapeType::Box:        f(Get<Box>(handle)); break;
			case ShapeType::Capsule:    f(Get<Capsule>(handle)); break;
			case ShapeType::ConvexHull: f(Get<ConvexHull>(handle)); break;
			default:
				QT_ASSERT(false, "Not a convex shape");
				break;
			}
		}

		// ----- Non-Convex Shapes -----

		// Calls f with the non-convex shape the handle points at, as its own type.
		template <typename F>
		void VisitNonConvex(const ShapeHandle handle, F&& f) const
		{
			switch (handle.GetShapeType())
			{
			case ShapeType::TriangleMesh:
				f(GetTypeSet<TriangleMesh>().shapes[handle.GetIndex()]);
				break;
			case ShapeType::HeightField:
				f(GetTypeSet<HeightField>().shapes[handle.GetIndex()]);
				break;
			default:
				QT_ASSERT(false, "Not a non-convex shape");
				break;
			}
		}

		// ----- Dynamic Shapes -----

		static bool IsDynamic(const ShapeType type)
		{
			return type == ShapeType::SoftbodyParticles ||
				   type == ShapeType::SoftbodySegments ||
				   type == ShapeType::SoftbodyTriangles;
		}

		// Calls f(shape) with the dynamic shape as its own type: f is a generic lambda (auto& shape).
		// Adding a dynamic shape type means adding a case here.
		template <typename F>
		void VisitDynamic(const ShapeHandle handle, F&& f)
		{
			switch (handle.GetShapeType())
			{
			case ShapeType::SoftbodyParticles:
				f(GetTypeSet<SoftbodyParticlesShape>().shapes[handle.GetIndex()]);
				break;
			case ShapeType::SoftbodySegments:
				f(GetTypeSet<SoftbodySegmentsShape>().shapes[handle.GetIndex()]);
				break;
			case ShapeType::SoftbodyTriangles:
				f(GetTypeSet<SoftbodyTrianglesShape>().shapes[handle.GetIndex()]);
				break;
			default:
				QT_ASSERT(false, "Not a dynamic shape");
				break;
			}
		}

		template <typename F>
		void VisitDynamic(const ShapeHandle handle, F&& f) const
		{
			switch (handle.GetShapeType())
			{
			case ShapeType::SoftbodyParticles:
				f(GetTypeSet<SoftbodyParticlesShape>().shapes[handle.GetIndex()]);
				break;
			case ShapeType::SoftbodySegments:
				f(GetTypeSet<SoftbodySegmentsShape>().shapes[handle.GetIndex()]);
				break;
			case ShapeType::SoftbodyTriangles:
				f(GetTypeSet<SoftbodyTrianglesShape>().shapes[handle.GetIndex()]);
				break;
			default:
				QT_ASSERT(false, "Not a dynamic shape");
				break;
			}
		}
	
		void Clear()
		{
			std::apply([](auto&... sets) { (sets.Clear(), ...); }, typeSets);
			for (std::vector<ShapeUsers>& typeUsers : users)
				typeUsers.clear();
		}
	};
}