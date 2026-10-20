#pragma once

#include <raygui.h>
#include <cmath>

namespace Quanta::Sandbox::GUIUtilities
{
	class GUILayout
	{
	protected:
		Vector2 pos = { 0, 0 };
		Vector2 dim = { 0, 0 };
		Vector4 padding = { 0, 0, 0, 0 }; // x:top, y:right, z:bottom, w:left

	public:
		~GUILayout() = default;

		// Rectangle for the next element
		virtual Rectangle Next() = 0;

		virtual Rectangle PeekNext() = 0;

		virtual float GetLabelWidth() = 0;

		virtual Rectangle GetLayoutRect() = 0;

		// Leave Space
		virtual void Space(float amount) = 0;
	};

	class VerticalLayout : public GUILayout
	{
		float spacing = 6.0f;

		float labelWidth = 100.0f;

		float currY = 0;

	public:
		float rowHeight = 20.0f;

		VerticalLayout(float x, float y, float width);
		VerticalLayout(float x, float y, float width, float spacing);
		VerticalLayout(float x, float y, Vector4 padding, float width, float spacing, float labelWidth);

		Rectangle Next() override;

		Rectangle PeekNext() override;

		float GetLabelWidth() override;

		Rectangle GetLayoutRect() override;

		void Space(float amount) override;
	};

	class GUIElements
	{
	public:
		static bool GuiSliderBarInt(GUILayout& layout, const char* label, int* value, int minValue, int maxValue);

		static bool GuiSliderBarFloat(GUILayout& layout, const char* label, float* value, float minValue, float maxValue);

		static bool GUIElements::GuiVector3(GUILayout& layout, const char* label, Vector3* value);

		static int GuiButton(GUILayout& layout, const char* text);
	};
}