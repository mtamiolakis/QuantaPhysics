#include "qphConvert.h"

qphShapeHandle qphWorld_AddBoxShape(qphWorld* world, const qphBoxDescription* desc) { return ToC(ToCpp(world)->AddBoxShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSphereShape(qphWorld* world, const qphSphereDescription* desc) { return ToC(ToCpp(world)->AddSphereShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddCapsuleShape(qphWorld* world, const qphCapsuleDescription* desc) { return ToC(ToCpp(world)->AddCapsuleShape(ToCpp(*desc))); }

qphShapeHandle qphWorld_AddSoftbodyParticlesShape(qphWorld* world, const qphSoftbodyParticlesShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodyParticlesShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSoftbodySegmentsShape(qphWorld* world, const qphSoftbodySegmentsShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodySegmentsShape(ToCpp(*desc))); }
qphShapeHandle qphWorld_AddSoftbodyTrianglesShape(qphWorld* world, const qphSoftbodyTrianglesShapeDescription* desc) { return ToC(ToCpp(world)->AddSoftbodyTrianglesShape(ToCpp(*desc))); }

bool qphWorld_ShapeExists(const qphWorld* world, qphShapeHandle shape) { return ToCpp(world)->ShapeExists(ToCpp(shape)); }
void qphWorld_RemoveShape(qphWorld* world, qphShapeHandle shape) { ToCpp(world)->RemoveShape(ToCpp(shape)); }
