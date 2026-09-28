#pragma once
#include "SceneBase.h"

namespace Quanta::Rendering
{

class SimpleSoftbodyScene : public SceneBase
{
public:
	SimpleSoftbodyScene() {

	}

	~SimpleSoftbodyScene()
	{

	}

	std::string GetSceneName() override;

	void Load() override;
	void Unload() override;
	void Start() override;
	void Update(float dt) override;
	void Render() override;
};

}
