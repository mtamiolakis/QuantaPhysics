#include "SimpleSoftbodyScene.h"
#include <stdio.h>

void Quanta::Rendering::SimpleSoftbodyScene::Load()
{
	printf("loading scene");
}

void Quanta::Rendering::SimpleSoftbodyScene::Unload()
{
	printf("unloading scene");
}

void Quanta::Rendering::SimpleSoftbodyScene::Start()
{
	printf("start");
}

void Quanta::Rendering::SimpleSoftbodyScene::Update(float dt)
{
	printf("update");
}

void Quanta::Rendering::SimpleSoftbodyScene::Render()
{
	printf("render");
}
