#pragma once

#include <raylib.h>
#include <Input/InputEvent.h>

#include <string>

namespace QuantaRenderer
{
	struct CameraView
	{
		Vector3 position = { 6.0f, 4.0f, 6.0f };
		Vector3 target = { 0.0f, 1.0f, 0.0f };
		float fovy = 45.0f;
	};

	struct CameraSettings
	{
		float moveSpeed = 5.0f;        // m/s
		float fastMultiplier = 4.0f;   // while Shift is held
		float lookSpeed = 0.003f;      // radians per pixel
		float scrollStep = 0.5f;       // m per wheel notch, when not flying
		float panSpeed = 0.002f;	   // metres per pixel, per m/s of moveSpeed (0.01 m/px) at the default 
	};

	// Fly camera. 
	// Right mouse -> look around
	// WASD -> move
	// Q/E	-> move down/up, Shift is faster and the wheel changes the speed.
	class CameraController : public InputHandler
	{
	public:
		CameraController();

		void SetView(const CameraView& view);
		void Update(float dt);
		void SetInputEnabled(bool enabled);

		const Camera3D& Get() const { return camera; }
		void GetFloorAxes(Vector3& forward, Vector3& right) const;
		Ray GetCursorRay() const;

		bool OnInputEvent(const InputEvent& event) override;

		// Draws the help text, the controls of the camera
		void DrawHelpGUI();

		CameraSettings settings;

	private:
		enum Move { MoveForward, MoveBack, MoveLeft, MoveRight, MoveDown, MoveUp, MoveCount };

		static int MoveIndex(int key);
		Vector3 Forward() const;
		void UpdateTarget();

		void Pan(Vector2 delta);

		Camera3D camera = {};
		float yaw = 0.0f;     // around the vertical axis
		float pitch = 0.0f;   // up/down
		bool moving[MoveCount] = {};
		bool flying = false;  // right mouse button held
		bool panning = false;   // middle mouse button held
		bool inputEnabled = true;
	};
}