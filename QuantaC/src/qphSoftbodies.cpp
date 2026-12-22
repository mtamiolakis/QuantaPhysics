#include "qphConvert.h"

#include <algorithm>

namespace
{
	// Copies the matching particles into the caller's buffer, as many as fit, and returns how many matched.
	int32_t CopyOut(const std::vector<uint32_t>& found, uint32_t* out, int32_t capacity)
	{
		const int32_t count = (int32_t)found.size();
		const int32_t written = std::min(count, capacity);
		if (written > 0)
			std::memcpy(out, found.data(), sizeof(uint32_t) * (size_t)written);
		return count;
	}

	// A view of a description's list, to edit in place.
	template <typename SpanC, typename C, typename Cpp>
	SpanC EditSpan(std::vector<Cpp>& list) { return { reinterpret_cast<C*>(list.data()), (int32_t)list.size() }; }

	// Replaces a description's list with a copy of the array. The new list is built first, so the array may be the old one.
	template <typename Cpp, typename C>
	void Assign(std::vector<Cpp>& list, const C* data, int32_t count)
	{
		static_assert(sizeof(C) == sizeof(Cpp), "The C struct must match the C++ one");
		const Cpp* first = reinterpret_cast<const Cpp*>(data);
		list = count > 0 ? std::vector<Cpp>(first, first + count) : std::vector<Cpp>();
	}

	// The C++ ref of a body. Getters take a const world in C; the ref only reads in them.
	Quanta::SoftbodyRef Ref(const qphWorld* world, qphSoftbodyHandle body) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world))->GetSoftbodyRef(ToCpp(body)); }
	Quanta::ParticleRef ParticleAt(const qphWorld* world, qphSoftbodyHandle body, int32_t particle) { return Ref(world, body).GetParticleRef(particle); }
}

// Description
qphSoftPhysicsMaterialDescription qphDefaultSoftPhysicsMaterialDescription(void) { return ToC(Quanta::SoftPhysicsMaterialDescription::Default()); }
qphSoftbodyDescription* qphCreateSoftbodyDescription(void) { return ToC(new Quanta::SoftbodyDescription()); }
void qphDestroySoftbodyDescription(qphSoftbodyDescription* desc) { delete ToCpp(desc); }
void qphSoftbodyDescription_ClearGeometry(qphSoftbodyDescription* desc) { ToCpp(desc)->ClearGeometry(); }

qphParticleDescriptionSpan qphSoftbodyDescription_GetParticles(qphSoftbodyDescription* desc)
{
	std::vector<Quanta::ParticleDescription>& particles = ToCpp(desc)->particles;
	return { reinterpret_cast<qphParticleDescription*>(particles.data()), (int32_t)particles.size() };
}

void qphSoftbodyDescription_SetParticles(qphSoftbodyDescription* desc, const qphParticleDescription* particles, int32_t count) { Assign(ToCpp(desc)->particles, particles, count); }

qphDistanceConstraintDescriptionSpan qphSoftbodyDescription_GetDistanceConstraints(qphSoftbodyDescription* desc) { return EditSpan<qphDistanceConstraintDescriptionSpan, qphDistanceConstraintDescription>(ToCpp(desc)->distanceConstraints); }
void qphSoftbodyDescription_SetDistanceConstraints(qphSoftbodyDescription* desc, const qphDistanceConstraintDescription* constraints, int32_t count) { Assign(ToCpp(desc)->distanceConstraints, constraints, count); }
qphTetrahedronVolumeConstraintDescriptionSpan qphSoftbodyDescription_GetTetrahedronVolumeConstraints(qphSoftbodyDescription* desc) { return EditSpan<qphTetrahedronVolumeConstraintDescriptionSpan, qphTetrahedronVolumeConstraintDescription>(ToCpp(desc)->tetrahedronVolumeConstraints); }
void qphSoftbodyDescription_SetTetrahedronVolumeConstraints(qphSoftbodyDescription* desc, const qphTetrahedronVolumeConstraintDescription* constraints, int32_t count) { Assign(ToCpp(desc)->tetrahedronVolumeConstraints, constraints, count); }
qphDihedralBendConstraintDescriptionSpan qphSoftbodyDescription_GetDihedralBendConstraints(qphSoftbodyDescription* desc) { return EditSpan<qphDihedralBendConstraintDescriptionSpan, qphDihedralBendConstraintDescription>(ToCpp(desc)->dihedralBendConstraints); }
void qphSoftbodyDescription_SetDihedralBendConstraints(qphSoftbodyDescription* desc, const qphDihedralBendConstraintDescription* constraints, int32_t count) { Assign(ToCpp(desc)->dihedralBendConstraints, constraints, count); }
qphSegmentBendConstraintDescriptionSpan qphSoftbodyDescription_GetSegmentBendConstraints(qphSoftbodyDescription* desc) { return EditSpan<qphSegmentBendConstraintDescriptionSpan, qphSegmentBendConstraintDescription>(ToCpp(desc)->segmentBendConstraints); }
void qphSoftbodyDescription_SetSegmentBendConstraints(qphSoftbodyDescription* desc, const qphSegmentBendConstraintDescription* constraints, int32_t count) { Assign(ToCpp(desc)->segmentBendConstraints, constraints, count); }
qphTetrahedronElasticityConstraintDescriptionSpan qphSoftbodyDescription_GetTetrahedronElasticityConstraints(qphSoftbodyDescription* desc) { return EditSpan<qphTetrahedronElasticityConstraintDescriptionSpan, qphTetrahedronElasticityConstraintDescription>(ToCpp(desc)->tetrahedronElasticityConstraints); }
void qphSoftbodyDescription_SetTetrahedronElasticityConstraints(qphSoftbodyDescription* desc, const qphTetrahedronElasticityConstraintDescription* constraints, int32_t count) { Assign(ToCpp(desc)->tetrahedronElasticityConstraints, constraints, count); }

int32_t qphSoftbodyDescription_GetParticleGroupCount(const qphSoftbodyDescription* desc) { return (int32_t)ToCpp(desc)->particleGroups.size(); }
qphUInt32Span qphSoftbodyDescription_GetParticleGroup(const qphSoftbodyDescription* desc, int32_t groupIndex) { return ToC(ToCpp(desc)->particleGroups[groupIndex].particles); }

int32_t qphSoftbodyDescription_AddParticleGroup(qphSoftbodyDescription* desc, const uint32_t* particles, int32_t count)
{
	Quanta::ParticleGroupDescription group;
	Assign(group.particles, particles, count);

	std::vector<Quanta::ParticleGroupDescription>& groups = ToCpp(desc)->particleGroups;
	groups.push_back(std::move(group));
	return (int32_t)groups.size() - 1;
}

void qphSoftbodyDescription_ClearParticleGroups(qphSoftbodyDescription* desc) { ToCpp(desc)->particleGroups.clear(); }

void qphSoftbodyDescription_PinParticles(qphSoftbodyDescription* desc, const uint32_t* indices, int32_t count) { ToCpp(desc)->PinParticles(SpanOf<uint32_t>(indices, count)); }

qphSoftPhysicsMaterialDescriptionSpan qphSoftbodyDescription_GetMaterials(qphSoftbodyDescription* desc)
{
	std::vector<Quanta::SoftPhysicsMaterialDescription>& materials = ToCpp(desc)->physicsMaterials;
	return { reinterpret_cast<qphSoftPhysicsMaterialDescription*>(materials.data()), (int32_t)materials.size() };
}

int32_t qphSoftbodyDescription_AddMaterial(qphSoftbodyDescription* desc, const qphSoftPhysicsMaterialDescription* material)
{
	std::vector<Quanta::SoftPhysicsMaterialDescription>& materials = ToCpp(desc)->physicsMaterials;
	materials.push_back(ToCpp(*material));
	return (int32_t)materials.size() - 1;
}

float qphSoftbodyDescription_GetParticleDamping(const qphSoftbodyDescription* desc) { return ToCpp(desc)->particleDamping; }
void qphSoftbodyDescription_SetParticleDamping(qphSoftbodyDescription* desc, float damping) { ToCpp(desc)->particleDamping = damping; }
float qphSoftbodyDescription_GetGravityScale(const qphSoftbodyDescription* desc) { return ToCpp(desc)->gravityScale; }
void qphSoftbodyDescription_SetGravityScale(qphSoftbodyDescription* desc, float scale) { ToCpp(desc)->gravityScale = scale; }
float qphSoftbodyDescription_GetSleepVelocityThreshold(const qphSoftbodyDescription* desc) { return ToCpp(desc)->sleepVelocityThreshold; }
void qphSoftbodyDescription_SetSleepVelocityThreshold(qphSoftbodyDescription* desc, float threshold) { ToCpp(desc)->sleepVelocityThreshold = threshold; }
float qphSoftbodyDescription_GetSleepTime(const qphSoftbodyDescription* desc) { return ToCpp(desc)->sleepTime; }
void qphSoftbodyDescription_SetSleepTime(qphSoftbodyDescription* desc, float time) { ToCpp(desc)->sleepTime = time; }

// Particle selection
int32_t qphParticleSelection_InBox(const qphSoftbodyDescription* desc, qphPose pose, qphVec3 halfExtents, uint32_t* outParticles, int32_t capacity)
{
	std::vector<uint32_t> found;
	Quanta::ParticleSelection::InBox(*ToCpp(desc), ToCpp(pose), ToCpp(halfExtents), found);
	return CopyOut(found, outParticles, capacity);
}

int32_t qphParticleSelection_InSphere(const qphSoftbodyDescription* desc, qphVec3 center, float radius, uint32_t* outParticles, int32_t capacity)
{
	std::vector<uint32_t> found;
	Quanta::ParticleSelection::InSphere(*ToCpp(desc), ToCpp(center), radius, found);
	return CopyOut(found, outParticles, capacity);
}

int32_t qphParticleSelection_Furthest(const qphSoftbodyDescription* desc, qphVec3 direction, float tolerance, uint32_t* outParticles, int32_t capacity)
{
	std::vector<uint32_t> found;
	Quanta::ParticleSelection::Furthest(*ToCpp(desc), ToCpp(direction), tolerance, found);
	return CopyOut(found, outParticles, capacity);
}

int32_t qphParticleSelection_InGroup(const qphSoftbodyDescription* desc, int32_t groupIndex, uint32_t* outParticles, int32_t capacity)
{
	std::vector<uint32_t> found;
	Quanta::ParticleSelection::InGroup(*ToCpp(desc), groupIndex, found);
	return CopyOut(found, outParticles, capacity);
}

// World
qphSoftbodyHandle qphWorld_AddSoftbody(qphWorld* world, const qphSoftbodyDescription* desc, qphPose spawnPose) { return ToC(ToCpp(world)->AddSoftbody(*ToCpp(desc), ToCpp(spawnPose))); }
void qphWorld_RemoveSoftbody(qphWorld* world, qphSoftbodyHandle body) { ToCpp(world)->RemoveSoftbody(ToCpp(body)); }
bool qphWorld_SoftbodyExists(const qphWorld* world, qphSoftbodyHandle body) { return ToCpp(world)->SoftbodyExists(ToCpp(body)); }
int32_t qphWorld_GetSoftbodyCount(const qphWorld* world) { return ToCpp(world)->GetSoftbodyCount(); }
qphSoftbodyHandleSpan qphWorld_GetActiveSoftbodies(const qphWorld* world) { return ToC(ToCpp(world)->GetActiveSoftbodies()); }

// Softbody
float qphSoftbody_GetDamping(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetDamping(); }
void qphSoftbody_SetDamping(qphWorld* world, qphSoftbodyHandle body, float damping) { Ref(world, body).SetDamping(damping); }
float qphSoftbody_GetGravityScale(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetGravityScale(); }
void qphSoftbody_SetGravityScale(qphWorld* world, qphSoftbodyHandle body, float scale) { Ref(world, body).SetGravityScale(scale); }
void qphSoftbody_StopMotion(qphWorld* world, qphSoftbodyHandle body) { Ref(world, body).StopMotion(); }
void qphSoftbody_MovePinnedParticles(qphWorld* world, qphSoftbodyHandle body, qphPose transform, float dt) { Ref(world, body).MovePinnedParticles(ToCpp(transform), dt); }
void qphSoftbody_MovePinnedParticleList(qphWorld* world, qphSoftbodyHandle body, const uint32_t* particles, int32_t count, qphPose transform, float dt) { Ref(world, body).MovePinnedParticles(SpanOf<uint32_t>(particles, count), ToCpp(transform), dt); }

int32_t qphSoftbody_GetParticleCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetParticleCount(); }
int32_t qphSoftbody_GetDistanceConstraintCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetDistanceConstraintCount(); }
int32_t qphSoftbody_GetTetrahedronVolumeConstraintCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetTetrahedronVolumeConstraintCount(); }
int32_t qphSoftbody_GetDihedralBendConstraintCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetDihedralBendConstraintCount(); }
int32_t qphSoftbody_GetSegmentBendConstraintCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetSegmentBendConstraintCount(); }
int32_t qphSoftbody_GetTetrahedronElasticityConstraintCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetTetrahedronElasticityConstraintCount(); }

bool qphSoftbody_IsSleepCandidate(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).IsSleepCandidate(); }
bool qphSoftbody_IsSleeping(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).IsSleeping(); }
void qphSoftbody_WakeUp(qphWorld* world, qphSoftbodyHandle body) { Ref(world, body).WakeUp(); }
float qphSoftbody_GetSleepVelocityThreshold(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetSleepVelocityThreshold(); }
void qphSoftbody_SetSleepVelocityThreshold(qphWorld* world, qphSoftbodyHandle body, float threshold) { Ref(world, body).SetSleepVelocityThreshold(threshold); }
float qphSoftbody_GetSleepTime(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetSleepTime(); }
void qphSoftbody_SetSleepTime(qphWorld* world, qphSoftbodyHandle body, float time) { Ref(world, body).SetSleepTime(time); }

int32_t qphSoftbody_GetMaterialCount(const qphWorld* world, qphSoftbodyHandle body) { return Ref(world, body).GetMaterialCount(); }
qphSoftPhysicsMaterialDescription qphSoftbody_GetMaterial(const qphWorld* world, qphSoftbodyHandle body, int32_t index) { return ToC(Ref(world, body).GetMaterial(index)); }
void qphSoftbody_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t index, const qphSoftPhysicsMaterialDescription* material) { Ref(world, body).SetMaterial(index, ToCpp(*material)); }

void qphSoftbody_ApplyForce(qphWorld* world, qphSoftbodyHandle body, qphVec3 force, bool wake) { Ref(world, body).ApplyForce(ToCpp(force), wake); }
qphVec3 qphSoftbody_GetAppliedForce(const qphWorld* world, qphSoftbodyHandle body) { return ToC(Ref(world, body).GetAppliedForce()); }
void qphSoftbody_ApplyImpulse(qphWorld* world, qphSoftbodyHandle body, qphVec3 impulse, bool wake) { Ref(world, body).ApplyImpulse(ToCpp(impulse), wake); }

int32_t qphSoftbody_QuerySphereParticles(const qphWorld* world, qphSoftbodyHandle body, const qphSphereDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity)
{
	return Ref(world, body).QueryParticles(ToCpp(*shape), ToCpp(pose), particleRadius, outParticles, capacity);
}

int32_t qphSoftbody_QueryBoxParticles(const qphWorld* world, qphSoftbodyHandle body, const qphBoxDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity)
{
	return Ref(world, body).QueryParticles(ToCpp(*shape), ToCpp(pose), particleRadius, outParticles, capacity);
}

int32_t qphSoftbody_QueryCapsuleParticles(const qphWorld* world, qphSoftbodyHandle body, const qphCapsuleDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity)
{
	return Ref(world, body).QueryParticles(ToCpp(*shape), ToCpp(pose), particleRadius, outParticles, capacity);
}

qphColliderHandleSpan qphSoftbody_GetAttachedColliders(const qphWorld* world, qphSoftbodyHandle body) { return ToC(Ref(world, body).GetAttachedColliders()); }
qphVec3StridedSpan qphSoftbody_GetParticlePositions(const qphWorld* world, qphSoftbodyHandle body) { return ToC(Ref(world, body).GetParticlePositions()); }
qphBounds qphSoftbody_ComputeBounds(const qphWorld* world, qphSoftbodyHandle body) { return ToC(Ref(world, body).ComputeBounds()); }

// Particle
bool qphParticle_IsPinned(const qphWorld* world, qphSoftbodyHandle body, int32_t particle) { return ParticleAt(world, body, particle).IsPinned(); }
void qphParticle_SetPinned(qphWorld* world, qphSoftbodyHandle body, int32_t particle, bool pinned) { ParticleAt(world, body, particle).SetPinned(pinned); }
void qphParticle_MovePinned(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 target, float dt) { ParticleAt(world, body, particle).MovePinned(ToCpp(target), dt); }
float qphParticle_GetMass(const qphWorld* world, qphSoftbodyHandle body, int32_t particle) { return ParticleAt(world, body, particle).GetMass(); }
void qphParticle_SetMass(qphWorld* world, qphSoftbodyHandle body, int32_t particle, float mass) { ParticleAt(world, body, particle).SetMass(mass); }
qphVec3 qphParticle_GetPosition(const qphWorld* world, qphSoftbodyHandle body, int32_t particle) { return ToC(ParticleAt(world, body, particle).GetPosition()); }
void qphParticle_SetPosition(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 position) { ParticleAt(world, body, particle).SetPosition(ToCpp(position)); }
qphVec3 qphParticle_GetVelocity(const qphWorld* world, qphSoftbodyHandle body, int32_t particle) { return ToC(ParticleAt(world, body, particle).GetVelocity()); }
void qphParticle_SetVelocity(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 velocity) { ParticleAt(world, body, particle).SetVelocity(ToCpp(velocity)); }
void qphParticle_ApplyForce(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 force, bool wake) { ParticleAt(world, body, particle).ApplyForce(ToCpp(force), wake); }
void qphParticle_ApplyImpulse(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 impulse, bool wake) { ParticleAt(world, body, particle).ApplyImpulse(ToCpp(impulse), wake); }
