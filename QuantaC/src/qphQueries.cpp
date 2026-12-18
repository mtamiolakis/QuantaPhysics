#include "qphConvert.h"

bool qphWorld_Raycast(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit) { return ToCpp(world)->Raycast(ToCpp(ray), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
