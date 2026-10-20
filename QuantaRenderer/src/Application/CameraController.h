#pragma once

#include <raylib.h>

namespace QuantaRenderer
{
	struct CameraView
	{
		Vector3 position = { 6.0f, 4.0f, 6.0f };
		Vector3 target = { 0.0f, 1.0f, 0.0f };
		float fovy = 45.0f;
	};

	class CameraController
	{
	public:
		void SetView(const CameraView& view);
		void Update(float dt);                 // orbit, pan, zoom from mouse and keys
		void SetInputEnabled(bool enabled);    // a demo can take the mouse while dragging

		const Camera3D& Get() const;
		void GetFloorAxes(Vector3& forward, Vector3& right) const;   // moved from SoftContactsScene
		Ray GetMouseRay() const;
	};
}