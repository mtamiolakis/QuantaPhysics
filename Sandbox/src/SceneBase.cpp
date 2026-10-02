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
