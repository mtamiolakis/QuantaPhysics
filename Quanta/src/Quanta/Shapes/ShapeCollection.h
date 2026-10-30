#pragma once

#include <vector>
#include <Quanta/Shapes/ShapeMemoryLocation.h>
#include <Quanta/Handles/ShapeHandle.h>

// Shapes
#include <Quanta/Shapes/ShapeTypeSet.h>
#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>

#include <tuple>

namespace Quanta
{
	class ShapeCollection
	{
	private:
		template <typename T>
		ShapeTypeSet<T>& GetTypeSet()
		{
			return std::get<ShapeTypeSet<T>>(typeSets);
		}

		// We never iterate over shapes directly. So it is acceptable to allow empty slots
		// within the shape arrays. This eliminates one extra lookup compared to the way we
		// handle mapping on other collections

		// Warning: The items in the tuple must match the ShapeType numbering.
		std::tuple<
			ShapeTypeSet<Sphere>,
			ShapeTypeSet<Box>,
			ShapeTypeSet<Capsule>
		> typeSets;

	public:
		ShapeCollection()
		{
		}

		template <typename T>
		ShapeHandle Add(const T& shape)
		{
			const int index = GetTypeSet<T>().Add(shape);

			return ShapeHandle(T::Type, index);
		}

		void Remove(const ShapeHandle handle)
		{
			assert(handle.GetShapeTypeIndex() < (int)ShapeType::Count);

			const int shapeIndex = handle.GetIndex();

			switch (handle.GetShapeType())
			{
				case ShapeType::Sphere:  
					std::get<(size_t)ShapeType::Sphere>(typeSets).Remove(shapeIndex);
					break;
				case ShapeType::Box:     
					std::get<(size_t)ShapeType::Box>(typeSets).Remove(shapeIndex);
					break;
				case ShapeType::Capsule:
					std::get<(size_t)ShapeType::Capsule>(typeSets).Remove(shapeIndex);
					break;
				default: assert(false); break;
			}
		}

		template <typename T>
		const T& Get(const ShapeHandle handle) const
		{
			assert(handle.GetShapeType() == T::Type);

			return std::get<ShapeTypeSet<T>>(typeSets).shapes[handle.GetIndex()];
		}

		Math::Bounds ComputeBounds(const ShapeHandle handle, const Math::Pose& worldPose) const
		{
			assert(handle.GetShapeTypeIndex() < (int)ShapeType::Count);
			
			const int shapeIndex = handle.GetIndex();

			switch (handle.GetShapeType())
			{
			case ShapeType::Sphere:
				return std::get<(size_t)ShapeType::Sphere>(typeSets).shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::Box:
				return 	std::get<(size_t)ShapeType::Box>(typeSets).shapes[shapeIndex].ComputeBounds(worldPose);
			case ShapeType::Capsule:
				return std::get<(size_t)ShapeType::Capsule>(typeSets).shapes[shapeIndex].ComputeBounds(worldPose);
			default: assert(false); break;
			}

			return Math::Bounds(worldPose.position, worldPose.position); // We should never reach here, but if we do just return an empty bounds.
		}

		// The inertia tensor of a shape with mass of 1.
		Quanta::Math::Vector3 ComputeUnitInertiaTensor(const ShapeHandle shape) const
		{
			switch (shape.GetShapeType())
			{
			case ShapeType::Sphere:
			{
				return Get<Sphere>(shape).ComputeUnitInertiaTensor();
			}
			case ShapeType::Box:
			{
				return Get<Box>(shape).ComputeUnitInertiaTensor();
			}
			case ShapeType::Capsule:
			{
				return Get <Capsule>(shape).ComputeUnitInertiaTensor();
			}
			default:
				return Math::Vector3::Zero();
			}
		}

		// The volume of a shape.
		float ComputeVolume(const ShapeHandle shape) const
		{
			switch (shape.GetShapeType())
			{
			case ShapeType::Sphere:
			{
				return Get<Sphere>(shape).ComputeVolume();
			}
			case ShapeType::Box:
			{
				return Get<Box>(shape).ComputeVolume();
			}
			case ShapeType::Capsule:
			{
				return Get <Capsule>(shape).ComputeVolume();
			}
			default:
				return 0.0f;
			}
		}
	
		void Clear()
		{
			GetTypeSet<Sphere>().Clear();
		}
	};
}