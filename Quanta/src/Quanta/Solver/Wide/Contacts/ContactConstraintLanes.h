#pragma once

#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>

#include <cstdint>

namespace Quanta
{
	// One contact point of W manifolds. Every field is a 4 byte value: the arrays stay aligned to the register width.
	template <int W>
	struct ContactConstraintPointLanes
	{
		Vector3Lanes<W> anchorA;     // Local to the body, or world for a static side
		Vector3Lanes<W> anchorB;
		Vector3Lanes<W> offsetA;     // World offset from the center of mass at detection, or a world point for a static side
		Vector3Lanes<W> offsetB;
		float lambda[W];             // This substep's normal correction. 0 when not touching
		float solved[W];             // 1 once the point pushed during this step
		int32_t featureId[W];

		void Set(const int lane, const RigidRigidContactPoint& point)
		{
			anchorA.Set(lane, point.anchorA);
			anchorB.Set(lane, point.anchorB);
			offsetA.Set(lane, point.offsetA);
			offsetB.Set(lane, point.offsetB);
			lambda[lane] = point.correctionLambda;
			solved[lane] = (point.flags & (uint8_t)RigidRigidContactPointFlags::Solved) != 0 ? 1.0f : 0.0f;
			featureId[lane] = point.featureId;
		}

		void Get(const int lane, RigidRigidContactPoint& point) const
		{
			point.anchorA = anchorA.Get(lane);
			point.anchorB = anchorB.Get(lane);
			point.offsetA = offsetA.Get(lane);
			point.offsetB = offsetB.Get(lane);
			point.correctionLambda = lambda[lane];
			point.flags = solved[lane] != 0.0f ? (uint8_t)RigidRigidContactPointFlags::Solved : (uint8_t)0;
			point.featureId = (uint16_t)featureId[lane];
		}

		// Values that keep a padding lane's maths finite, and never touching.
		void Pad(const int lane)
		{
			anchorA.Set(lane, Math::Vector3::Zero());
			anchorB.Set(lane, Math::Vector3::Zero());
			offsetA.Set(lane, Math::Vector3::Zero());
			offsetB.Set(lane, Math::Vector3::Zero());
			lambda[lane] = 0.0f;
			solved[lane] = 0.0f;
			featureId[lane] = 0;
		}
	};

	template <int W>
	struct ContactMaterialLanes
	{
		float staticFriction[W];
		float kineticFriction[W];
		float restitution[W];
		float rollingResistance[W];

		void Set(const int lane, const ContactSurfaceMaterialProperties& material)
		{
			staticFriction[lane] = material.staticFriction;
			kineticFriction[lane] = material.kineticFriction;
			restitution[lane] = material.restitution;
			rollingResistance[lane] = material.rollingResistance;
		}

		ContactSurfaceMaterialProperties Get(const int lane) const
		{
			return { staticFriction[lane], kineticFriction[lane], restitution[lane], rollingResistance[lane] };
		}

		void Pad(const int lane)
		{
			Set(lane, { 0.0f, 0.0f, 0.0f, 0.0f });
		}
	};
}