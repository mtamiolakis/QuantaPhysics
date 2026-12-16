#include "qphConvert.h"

bool qphWorld_Raycast(qphWorld* world, const qphRay* ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit)
{
	Quanta::RaycastResult hit;
	if (!ToCpp(world)->Raycast(ToCpp(*ray), ToCpp(layerMask), hitTriggers, hit))
		return false;

	*outHit = ToC(hit);
	return true;
}
