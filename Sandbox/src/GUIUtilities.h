#pragma once

#include <raygui.h>
#include <cmath>

namespace Quanta::Sandbox::Utilities
{
	class GUIUtilities
	{
	public:
		static bool GuiSliderBarInt(float x, float y, const char* textLeft, const char* textRight, int* value, int minValue, int maxValue);
	};
}