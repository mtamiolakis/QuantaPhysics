#pragma once

#include <string>
#include <Quanta.h>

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
		// Called zero or more times per frame with a constant time step (physics)
		virtual void FixedUpdate(float fixedDt) {};
		// Called once per frame (input, camera)
		virtual void Update(float dt) {};
		virtual void Render(float dt) {};
		virtual void RenderGUI(float dt) {};

		void DrawSoftbodyParticles(const SoftbodyRef& body) const;
		void DrawSoftbodyWireframe(const SoftbodyRef& body) const;
		
		// Draws a label with the time step (value in ms)
		void DrawSolverTimeStep(const float currTimeStep, const float targetTimeStep) const;
	};
}