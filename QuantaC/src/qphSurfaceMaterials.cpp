#include "qphConvert.h"

qphSurfaceMaterialDescription qphDefaultSurfaceMaterialDescription(void) { return ToC(Quanta::SurfaceMaterialDescription()); }

qphSurfaceMaterialHandle qphWorld_AddSurfaceMaterial(qphWorld* world, const qphSurfaceMaterialDescription* desc) { return ToC(ToCpp(world)->AddSurfaceMaterial(ToCpp(*desc))); }
bool qphWorld_SurfaceMaterialExists(const qphWorld* world, qphSurfaceMaterialHandle material) { return ToCpp(world)->SurfaceMaterialExists(ToCpp(material)); }
void qphWorld_UpdateSurfaceMaterial(qphWorld* world, qphSurfaceMaterialHandle material, const qphSurfaceMaterialDescription* desc) { ToCpp(world)->UpdateSurfaceMaterial(ToCpp(material), ToCpp(*desc)); }
qphSurfaceMaterialDescription qphWorld_GetSurfaceMaterialDescription(qphWorld* world, qphSurfaceMaterialHandle material) { return ToC(ToCpp(world)->GetSurfaceMaterialDescription(ToCpp(material))); }
void qphWorld_RemoveSurfaceMaterial(qphWorld* world, qphSurfaceMaterialHandle material) { ToCpp(world)->RemoveSurfaceMaterial(ToCpp(material)); }
