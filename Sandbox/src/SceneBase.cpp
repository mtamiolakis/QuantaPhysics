#include "SceneBase.h"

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

inline void Quanta::Sandbox::SceneBase::Load()
{
	isLoaded = true;
}

inline void Quanta::Sandbox::SceneBase::Unload()
{
	isLoaded = false;
}
