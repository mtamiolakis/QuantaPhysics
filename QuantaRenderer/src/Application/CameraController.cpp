#include "CameraController.h"

#include <raymath.h>
#include <cmath>

#include <string>

#include <imgui.h>

namespace QuantaRenderer
{
	CameraController::CameraController()
	{
		camera.up = { 0.0f, 1.0f, 0.0f };
		camera.projection = CAMERA_PERSPECTIVE;
		SetView({});
	}

	void CameraController::SetView(const CameraView& view)
	{
		const Vector3 dir = Vector3Normalize(Vector3Subtract(view.target, view.position));

		camera.position = view.position;
		camera.fovy = view.fovy;
		yaw = atan2f(dir.x, dir.z);
		pitch = asinf(Clamp(dir.y, -1.0f, 1.0f));

		UpdateTarget();
	}

	void CameraController::SetInputEnabled(bool enabled)
	{
		inputEnabled = enabled;
		if (!enabled)
		{
			flying = false;
			for (bool& m : moving)
				m = false;
		}
	}

	Vector3 CameraController::Forward() const
	{
		return { cosf(pitch) * sinf(yaw), sinf(pitch), cosf(pitch) * cosf(yaw) };
	}

	void CameraController::UpdateTarget()
	{
		camera.target = Vector3Add(camera.position, Forward());
	}

	// Moves the camera in its own image plane, so the scene follows the cursor.
	void CameraController::Pan(Vector2 delta)
	{
		const Vector3 forward = Forward();
		const Vector3 right = Vector3Normalize(Vector3CrossProduct(forward, camera.up));
		const Vector3 up = Vector3CrossProduct(right, forward);   // the camera's up, tilted with the view

		const float scale = settings.panSpeed * settings.moveSpeed;

		camera.position = Vector3Add(camera.position, Vector3Scale(right, -delta.x * scale));
		camera.position = Vector3Add(camera.position, Vector3Scale(up, delta.y * scale));
		UpdateTarget();
	}

	int CameraController::MoveIndex(int key)
	{
		switch (key)
		{
		case KEY_W: return MoveForward;
		case KEY_S: return MoveBack;
		case KEY_A: return MoveLeft;
		case KEY_D: return MoveRight;
		case KEY_Q: return MoveDown;
		case KEY_E: return MoveUp;
		default:    return -1;
		}
	}

	bool CameraController::OnInputEvent(const InputEvent& event)
	{
		if (!inputEnabled)
			return false;

		switch (event.type)
		{
		case InputEventType::MouseButtonPressed:
			if (event.button == MOUSE_BUTTON_RIGHT) { flying = true;  return true; }
			if (event.button == MOUSE_BUTTON_MIDDLE) { panning = true; return true; }
			return false;

		case InputEventType::MouseButtonReleased:
			if (event.button == MOUSE_BUTTON_RIGHT) { flying = false;  return true; }
			if (event.button == MOUSE_BUTTON_MIDDLE) { panning = false; return true; }
			return false;

		case InputEventType::MouseMoved:
			if (flying)
			{
				yaw -= event.delta.x * settings.lookSpeed;
				pitch -= event.delta.y * settings.lookSpeed;
				pitch = Clamp(pitch, -1.55f, 1.55f);
				UpdateTarget();
				return true;
			}
			if (panning)
			{
				Pan(event.delta);
				return true;
			}
			return false;

		case InputEventType::MouseWheel:
			if (panning) // Ignore accidental scroll while panning
				return true;
			if (flying)
				settings.moveSpeed = Clamp(settings.moveSpeed * powf(1.2f, event.wheel), 0.1f, 100.0f);
			else
			{
				camera.position = Vector3Add(camera.position, Vector3Scale(Forward(), event.wheel * settings.scrollStep));
				UpdateTarget();
			}
			return true;

		case InputEventType::KeyPressed:
		{
			// Take movement keys only while flying, so the demo gets WASD/QE otherwise.
			const int index = MoveIndex(event.key);
			if (!flying || index < 0)
				return false;
			moving[index] = true;
			return true;
		}

		case InputEventType::KeyReleased:
		{
			// Only arrives here for keys this camera captured (or that nobody did).
			const int index = MoveIndex(event.key);
			if (index < 0)
				return false;
			moving[index] = false;
			return true;
		}
		}

		return false;
	}

	void CameraController::DrawHelpGUI()
	{
		ImGui::SeparatorText("Camera");
		ImGui::Text("W/S - Move Forward/Backwards\nA/D - Move Left/Right\nQ/E - Move Down/Up\n+Shift - Increase Speed\n\nRMB - Look around\nMMB - Pan");
		ImGui::Spacing();
	}

	void CameraController::Update(float dt)
	{
		if (!flying)
			return;

		const Vector3 forward = Forward();
		const Vector3 right = Vector3Normalize(Vector3CrossProduct(forward, camera.up));
		const Vector3 up = { 0.0f, 1.0f, 0.0f };

		Vector3 move = {};
		if (moving[MoveForward]) move = Vector3Add(move, forward);
		if (moving[MoveBack])    move = Vector3Subtract(move, forward);
		if (moving[MoveRight])   move = Vector3Add(move, right);
		if (moving[MoveLeft])    move = Vector3Subtract(move, right);
		if (moving[MoveUp])      move = Vector3Add(move, up);
		if (moving[MoveDown])    move = Vector3Subtract(move, up);

		if (Vector3LengthSqr(move) == 0.0f)
			return;

		// Shift is a modifier, so reading its state directly is simpler than tracking its events.
		float speed = settings.moveSpeed;
		if (IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT))
			speed *= settings.fastMultiplier;

		// Normalised, so diagonal movement isn't faster.
		move = Vector3Scale(Vector3Normalize(move), speed * dt);
		camera.position = Vector3Add(camera.position, move);
		UpdateTarget();
	}

	void CameraController::GetFloorAxes(Vector3& forward, Vector3& right) const
	{
		forward = Forward();
		forward.y = 0.0f;
		forward = Vector3Normalize(forward);
		right = Vector3CrossProduct(forward, { 0.0f, 1.0f, 0.0f });
	}

	Ray CameraController::GetCursorRay() const
	{
		return GetScreenToWorldRay(GetMousePosition(), camera);
	}
}