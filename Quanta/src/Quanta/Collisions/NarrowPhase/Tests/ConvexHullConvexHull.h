#pragma once

#include <Quanta/Collisions/NarrowPhase/Tests/HullSat.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	inline bool Test(const ConvexHull& a, const Math::Pose& poseA, const ConvexHull& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using namespace HullSatDetail;
		return CollideHulls(HullRef{ &a }, poseA, HullRef{ &b }, poseB, margin, out);
	}
}