#pragma once
#include "SceneBase.h"
#include <Quanta.h>

#include <raylib.h>

namespace Quanta::Sandbox
{

class BunnyScene : public SceneBase
{
private:
	Camera camera;
	
	Quanta::PhysicsWorld* physicsWorld;



public:
	BunnyScene();

	~BunnyScene();

	std::string GetSceneName() override;

	void Load() override;
	void Unload() override;
	void Start() override;
	void Update(float dt) override;
	void Render(float dt) override;
	void RenderGUI(float dt) override;
};

}
