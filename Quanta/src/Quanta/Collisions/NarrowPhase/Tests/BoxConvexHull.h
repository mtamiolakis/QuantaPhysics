#pragma once

#include <Quanta/Collisions/NarrowPhase/Tests/HullSat.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// The box as a scaled unit-cube hull, through the hull SAT.
	inline bool Test(const Box& a, const Math::Pose& poseA, const ConvexHull& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using namespace HullSatDetail;
		return CollideHulls(BoxHullRef{ a.halfExtents }, poseA, HullRef{ &b }, poseB, margin, out);
	}
}