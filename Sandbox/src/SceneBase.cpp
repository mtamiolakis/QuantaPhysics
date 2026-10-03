#include "SceneBase.h"
#include <Quanta.h>
#include <raylib.h>

Quanta::Sandbox::SceneBase::SceneBase()
	:isLoaded(false)
{

}

Quanta::Sandbox::SceneBase::~SceneBase()
{}

std::string Quanta::Sandbox::SceneBase::GetSceneName()
{
	return "Untitled";
}

void Quanta::Sandbox::SceneBase::Load()
{
	isLoaded = true;
}

void Quanta::Sandbox::SceneBase::Unload()
{
	isLoaded = false;
}

void Quanta::Sandbox::SceneBase::DrawSoftbodyParticles(const SoftbodyRef& body) const
{
	int particleCount = body.ParticleCount();

	Vector3* it = reinterpret_cast<::Vector3*>(body.GetInternalParticlePositions());

	for (int i = 0; i < particleCount; i++)
	{
		DrawSphereEx(*it++, 0.01f, 3, 5, RED);
	}
}

void Quanta::Sandbox::SceneBase::DrawSoftbodyWireframe(const SoftbodyRef& body) const
{
	int distanceConstraintCount = body.DistanceConstraintCount();

	DistanceConstraint* it = body.GetInternalDistanceConstraints();
	Vector3* partIt = reinterpret_cast<::Vector3*>(body.GetInternalParticlePositions());

	for (int i = 0; i < distanceConstraintCount; i++)
	{
		DrawLine3D(partIt[it->a], partIt[it->b], RED);
		it++;
	}

}
