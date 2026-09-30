#pragma once

#include <string>

namespace Quanta::Sandbox
{

	class SceneBase
	{
	protected:
		bool isLoaded;

	public:
		SceneBase();
		~SceneBase();

		virtual std::string GetSceneName();

		virtual void Load();;
		virtual void Unload();;
		virtual void Start() {};
		virtual void Update(float dt) {};
		virtual void Render(float dt) {};
		virtual void RenderGUI(float dt) {};
	};
}