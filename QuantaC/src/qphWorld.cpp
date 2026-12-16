#include "qphConvert.h"

qphWorldOptions qphDefaultWorldOptions(void) { return ToC(Quanta::PhysicsWorldOptions::Default()); }
void qphWorldOptions_SetLayersCollide(qphWorldOptions* options, int32_t a, int32_t b, bool collide) { ToCpp(options)->collisionMatrix.Set(a, b, collide); }

qphWorld* qphCreateWorld(void) { return ToC(new Quanta::PhysicsWorld()); }
void qphDestroyWorld(qphWorld* world) { delete ToCpp(world); }
void qphWorld_TimeStep(qphWorld* world, float dt) { ToCpp(world)->TimeStep(dt); }
void qphWorld_Clear(qphWorld* world) { ToCpp(world)->Clear(); }

qphWorldOptions qphWorld_GetWorldOptions(const qphWorld* world) { return ToC(ToCpp(world)->GetWorldOptions()); }
void qphWorld_SetWorldOptions(qphWorld* world, const qphWorldOptions* options) { ToCpp(world)->SetWorldOptions(ToCpp(*options)); }
