#pragma once

#include <string>

namespace Quanta::Rendering
{

	class SceneBase
	{
	public:
		SceneBase();
		~SceneBase();

		virtual std::string GetSceneName();

		virtual void Load() {};
		virtual void Unload() {};
		virtual void Start() {};
		virtual void Update(float dt) {};
		virtual void Render() {};
	};
}