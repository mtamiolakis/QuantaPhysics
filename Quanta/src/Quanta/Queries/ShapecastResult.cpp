#include "qtpch.h"
#include "ShapecastResult.h"

#include <Quanta/Queries/QueryHelpers.h>

namespace Quanta
{
	Math::Vector3 ShapecastResult::GetPointVelocity() const { return QueryHelpers::GetPointVelocity(*this); }
	SurfaceMaterialHandle ShapecastResult::GetSurfaceMaterial() const { return QueryHelpers::GetSurfaceMaterial(*this); }
	bool ShapecastResult::GetTriangle(Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC) const { return QueryHelpers::GetTriangle(*this, outA, outB, outC); }
}