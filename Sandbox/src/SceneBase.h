#pragma once
namespace Quanta::Rendering
{

	class SceneBase
	{
	public:
		SceneBase();
		~SceneBase();

		virtual void Load() {};
		virtual void Unload() {};
		virtual void Start() {};
		virtual void Update(float dt) {};
		virtual void Render() {};
	};
}