#include "qtpch.h"
#include "RaycastResult.h"

#include <Quanta/Queries/QueryHelpers.h>

namespace Quanta
{
	Math::Vector3 RaycastResult::GetPointVelocity() const { return QueryHelpers::GetPointVelocity(*this); }
	SurfaceMaterialHandle RaycastResult::GetSurfaceMaterial() const { return QueryHelpers::GetSurfaceMaterial(*this); }
	bool RaycastResult::GetTriangle(Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC) const { return QueryHelpers::GetTriangle(*this, outA, outB, outC); }
}