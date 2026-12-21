#include "qphConvert.h"

qphWorldOptions qphDefaultWorldOptions(void) { return ToC(Quanta::PhysicsWorldOptions::Default()); }
void qphWorldOptions_SetLayersCollide(qphWorldOptions* options, int32_t a, int32_t b, bool collide) { ToCpp(options)->collisionMatrix.Set(a, b, collide); }

qphWorld* qphCreateWorld(void) { return ToC(new Quanta::PhysicsWorld()); }
void qphDestroyWorld(qphWorld* world) { delete ToCpp(world); }
void qphWorld_TimeStep(qphWorld* world, float dt) { ToCpp(world)->TimeStep(dt); }
void qphWorld_Clear(qphWorld* world) { ToCpp(world)->Clear(); }

qphWorldOptions qphWorld_GetWorldOptions(const qphWorld* world) { return ToC(ToCpp(world)->GetWorldOptions()); }
void qphWorld_SetWorldOptions(qphWorld* world, const qphWorldOptions* options) { ToCpp(world)->SetWorldOptions(ToCpp(*options)); }

qphWorldConfiguration qphDefaultWorldConfiguration(void) { return BitCast<qphWorldConfiguration>(Quanta::PhysicsWorldConfiguration::Default()); }
qphWorld* qphCreateWorldWithConfiguration(const qphWorldConfiguration* config, const qphWorldOptions* options) { return ToC(new Quanta::PhysicsWorld(reinterpret_cast<const Quanta::PhysicsWorldConfiguration&>(*config), ToCpp(*options))); }
qphWorldConfiguration qphWorld_GetConfiguration(const qphWorld* world) { return BitCast<qphWorldConfiguration>(ToCpp(world)->GetConfiguration()); }

int32_t qphWorld_GetSleepingIslandCount(const qphWorld* world) { return ToCpp(world)->GetSleepingIslandCount(); }
int32_t qphWorld_GetSleepingBodyCount(const qphWorld* world) { return ToCpp(world)->GetSleepingBodyCount(); }
void qphWorld_WakeAll(qphWorld* world) { ToCpp(world)->WakeAll(); }
int32_t qphWorld_GetBodyCount(const qphWorld* world) { return ToCpp(world)->GetBodyCount(); }

qphContactPairCacheStats qphWorld_GetContactCacheStats(const qphWorld* world) { return BitCast<qphContactPairCacheStats>(ToCpp(world)->GetContactCacheStats()); }
qphSolverColorStats qphWorld_GetSolverColorStats(const qphWorld* world) { return BitCast<qphSolverColorStats>(ToCpp(world)->GetSolverColorStats()); }
