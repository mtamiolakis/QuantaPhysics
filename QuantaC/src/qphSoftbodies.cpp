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
