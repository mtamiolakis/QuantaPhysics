#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/LayerMask.h>
#include <Quanta/Forces/FluidFlow.h>

#include <cmath>

namespace Quanta
{
	// A region where the force field acts.
	struct FieldRegion
	{
		enum class Type { Infinite, Sphere, Box };

		Type type = Type::Infinite;
		Math::Pose pose = Math::Pose::Identity();
		Math::Vector3 halfExtents = Math::Vector3::Zero();   // For box regions only
		float radius = 0.0f;                                 // For sphere regions only

		static FieldRegion Infinite(const Math::Quaternion& rotation = Math::Quaternion::Identity())
		{
			FieldRegion region;
			region.pose.rotation = rotation;
			return region;
		}

		static FieldRegion Sphere(const Math::Vector3& center, float radius)
		{
			FieldRegion region;
			region.type = Type::Sphere;
			region.pose.position = center;
			region.radius = radius;
			return region;
		}

		static FieldRegion Box(const Math::Pose& pose, const Math::Vector3& halfExtents)
		{
			FieldRegion region;
			region.type = Type::Box;
			region.pose = pose;
			region.halfExtents = halfExtents;
			return region;
		}

		// World bounds of the region. Infinite regions cover everything.
		Math::Bounds ComputeBounds() const
		{
			switch (type)
			{
			case Type::Sphere:
				return Math::Bounds(pose.position, Math::Vector3(radius, radius, radius));
			case Type::Box:
			{
				const Math::Vector3 x = pose.rotation.Rotate(Math::Vector3(halfExtents.x, 0.0f, 0.0f));
				const Math::Vector3 y = pose.rotation.Rotate(Math::Vector3(0.0f, halfExtents.y, 0.0f));
				const Math::Vector3 z = pose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, halfExtents.z));
				const Math::Vector3 extent(
					std::abs(x.x) + std::abs(y.x) + std::abs(z.x),
					std::abs(x.y) + std::abs(y.y) + std::abs(z.y),
					std::abs(x.z) + std::abs(y.z) + std::abs(z.z));
				return Math::Bounds(pose.position, extent);
			}
			default:
			{
				const float huge = 1e30f;
				return Math::Bounds(Math::Vector3::Zero(), Math::Vector3(huge, huge, huge));
			}
			}
		}
	};

	// The effect of the force field
	struct FieldEffect
	{
		enum class Type { Force, Acceleration, RadialForce, RadialAcceleration, Gravity, RadialGravity, Fluid };

		Type type = Type::Force;
		Math::Vector3 vector = Math::Vector3::Zero();   // Directional: N or m/s^2, in the region's frame
		float strength = 0.0f;                          // Radial: N or m/s^2 away from the region's centre, negative pulls in

		// For gravity effects only. When two or more effect areas overlap, the one with the highest priority will win.
		// Fields with the same priority add up.
		int priority = 0;
					
		FluidFlow flow;                                 // Fluid only: its velocity is in the region's frame
		bool buoyancy = true;                           // Fluid only: floats what's lighter than the fluid. Box regions have their top face as the surface

		// The same force on every body, whatever its mass.
		static FieldEffect Force(const Math::Vector3& force)
		{
			FieldEffect effect;
			effect.vector = force;
			return effect;
		}

		// The same acceleration on every body, whatever its mass.
		static FieldEffect Acceleration(const Math::Vector3& acceleration)
		{
			FieldEffect effect;
			effect.type = Type::Acceleration;
			effect.vector = acceleration;
			return effect;
		}

		static FieldEffect RadialForce(float strength)
		{
			FieldEffect effect;
			effect.type = Type::RadialForce;
			effect.strength = strength;
			return effect;
		}

		static FieldEffect RadialAcceleration(float strength)
		{
			FieldEffect effect;
			effect.type = Type::RadialAcceleration;
			effect.strength = strength;
			return effect;
		}

		// Replaces world gravity inside the region, scaled by each body's gravity scale.
		static FieldEffect Gravity(const Math::Vector3& gravity, int priority = 0)
		{
			FieldEffect effect;
			effect.type = Type::Gravity;
			effect.vector = gravity;
			effect.priority = priority;
			return effect;
		}

		// Gravity away from the region's centre, negative pulls in.
		static FieldEffect RadialGravity(float strength, int priority = 0)
		{
			FieldEffect effect;
			effect.type = Type::RadialGravity;
			effect.strength = strength;
			effect.priority = priority;
			return effect;
		}

		// Wind or water: drag and lift on every collider inside, by its shape, and buoyancy unless turned off.
		// Falloff slows the flow towards the edge.
		static FieldEffect Fluid(const FluidFlow& flow, bool buoyancy = true)
		{
			FieldEffect effect;
			effect.type = Type::Fluid;
			effect.flow = flow;
			effect.buoyancy = buoyancy;
			return effect;
		}
	};

	// How the strength fades towards the region's edge
	enum class FieldFalloff
	{
		None,     // Full strength everywhere inside
		Linear    // Full at the centre, zero at the edge (for a box, by the largest ratio of offset to half extent)
	};

	// A region that pushes or pulls the bodies inside it
	struct ForceFieldDescription
	{
		FieldRegion region;
		FieldEffect effect;
		FieldFalloff falloff = FieldFalloff::None;
		LayerMask layerMask = LayerMask::All();   // The layers it affects

		ForceFieldDescription() = default;

		ForceFieldDescription(const FieldRegion& region, const FieldEffect& effect, FieldFalloff falloff = FieldFalloff::None, LayerMask layerMask = LayerMask::All())
			: region(region), effect(effect), falloff(falloff), layerMask(layerMask)
		{}
	};
}