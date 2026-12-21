#include "qphConvert.h"

namespace
{
	const Quanta::ContactBeginEvent& ToCpp(const qphContactBeginEvent* e) { return *reinterpret_cast<const Quanta::ContactBeginEvent*>(e); }
	const Quanta::TriggerBeginEvent& ToCpp(const qphTriggerBeginEvent* e) { return *reinterpret_cast<const Quanta::TriggerBeginEvent*>(e); }
	Quanta::ContactPointInfo* ToCpp(qphContactPointInfo* p) { return reinterpret_cast<Quanta::ContactPointInfo*>(p); }
	Quanta::TriggerElement* ToCpp(qphTriggerElement* e) { return reinterpret_cast<Quanta::TriggerElement*>(e); }
}

qphContactEvents qphWorld_GetContactEvents(const qphWorld* world) { return BitCast<qphContactEvents>(ToCpp(world)->GetContactEvents()); }
int32_t qphContactBeginEvent_GetContactPointCount(const qphContactBeginEvent* event) { return ToCpp(event).GetContactPointCount(); }
int32_t qphContactBeginEvent_GetContactPoints(const qphContactBeginEvent* event, qphContactPointInfo* outPoints, int32_t capacity) { return ToCpp(event).GetContactPoints(ToCpp(outPoints), capacity); }
int32_t qphWorld_GetContactPointCount(const qphWorld* world, qphColliderHandle a, qphColliderHandle b) { return ToCpp(world)->GetContactPointCount(ToCpp(a), ToCpp(b)); }
int32_t qphWorld_GetContactPoints(const qphWorld* world, qphColliderHandle a, qphColliderHandle b, qphContactPointInfo* outPoints, int32_t capacity) { return ToCpp(world)->GetContactPoints(ToCpp(a), ToCpp(b), ToCpp(outPoints), capacity); }

qphTriggerEvents qphWorld_GetTriggerEvents(const qphWorld* world) { return BitCast<qphTriggerEvents>(ToCpp(world)->GetTriggerEvents()); }
int32_t qphTriggerBeginEvent_GetElementCount(const qphTriggerBeginEvent* event) { return ToCpp(event).GetElementCount(); }
int32_t qphTriggerBeginEvent_GetElements(const qphTriggerBeginEvent* event, qphTriggerElement* outElements, int32_t capacity) { return ToCpp(event).GetElements(ToCpp(outElements), capacity); }
qphColliderHandleSpan qphWorld_GetTriggerOverlaps(const qphWorld* world, qphColliderHandle trigger) { return ToC(ToCpp(world)->GetTriggerOverlaps(ToCpp(trigger))); }
int32_t qphWorld_GetTriggerElementCount(qphWorld* world, qphColliderHandle trigger, qphColliderHandle visitor) { return ToCpp(world)->GetTriggerElementCount(ToCpp(trigger), ToCpp(visitor)); }
int32_t qphWorld_GetTriggerElements(qphWorld* world, qphColliderHandle trigger, qphColliderHandle visitor, qphTriggerElement* outElements, int32_t capacity) { return ToCpp(world)->GetTriggerElements(ToCpp(trigger), ToCpp(visitor), ToCpp(outElements), capacity); }

qphJointEvents qphWorld_GetJointEvents(const qphWorld* world) { return BitCast<qphJointEvents>(ToCpp(world)->GetJointEvents()); }
