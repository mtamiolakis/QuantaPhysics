#include "GUIUtilities.h"
#include <unordered_map>

namespace Quanta::Sandbox::Utilities
{

	bool GUIUtilities::GuiSliderBarInt(float x, float y, const char* textLeft, const char* textRight,
		int* value, int minValue, int maxValue)
	{
		constexpr float kSliderWidth = 200.0f;
		constexpr float kBoxWidth = 60.0f;
		constexpr float kHeight = 20.0f;
		constexpr float kGap = 8.0f;

		// The value box needs an edit-mode flag that survives between frames.
		// A static function has no members, so keep one flag per controlled variable.
		static std::unordered_map<const int*, bool> editModes;
		bool& editMode = editModes[value];

		const int oldValue = *value;

		// Left label: GuiSliderBar draws textLeft to the left of its bounds,
		// so shift the bar right by the label's width + the slider's text padding.
		float labelWidth = 0.0f;
		if (textLeft != nullptr)
			labelWidth = (float)GuiGetTextWidth(textLeft) + (float)GuiGetStyle(SLIDER, TEXT_PADDING);

		// Slider bar (float-based, rounded back to int)
		Rectangle sliderBounds = { x + labelWidth, y, kSliderWidth, kHeight };
		float sliderValue = (float)*value;
		GuiSliderBar(sliderBounds, textLeft, nullptr, &sliderValue, (float)minValue, (float)maxValue);
		if (!editMode)                                   // don't overwrite while the user is typing
			*value = (int)std::lround(sliderValue);

		// Value box on the right
		Rectangle boxBounds = { sliderBounds.x + kSliderWidth + kGap, y, kBoxWidth, kHeight };
		if (GuiValueBox(boxBounds, nullptr, value, minValue, maxValue, editMode))
			editMode = !editMode;

		// Optional right label, after the value box
		if (textRight != nullptr)
		{
			Rectangle rightBounds = { boxBounds.x + kBoxWidth + kGap, y,
									  (float)GuiGetTextWidth(textRight) + 4.0f, kHeight };
			GuiLabel(rightBounds, textRight);
		}

		return *value != oldValue;                       // true if changed this frame
	}
}