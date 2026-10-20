#include "GUIUtilities.h"
#include <unordered_map>
#include <algorithm>

namespace Quanta::Sandbox::GUIUtilities
{
	bool GUIElements::GuiSliderBarInt(GUILayout& layout, const char* label, int* value, int minValue, int maxValue)
	{
		auto rect = layout.Next();

		constexpr float kBoxWidth = 60.0f, kGap = 8.0f;

		static std::unordered_map<const int*, bool> editModes;
		bool& editMode = editModes[value];
		const int oldValue = *value;

		// Split the row: [label][slider][gap][box]
		Rectangle labelBounds = { rect.x, rect.y, layout.GetLabelWidth(), rect.height };
		Rectangle boxBounds = { rect.x + rect.width - kBoxWidth, rect.y, kBoxWidth, rect.height };
		Rectangle sliderBounds = { rect.x + layout.GetLabelWidth(), rect.y,
								   rect.width - layout.GetLabelWidth() - kBoxWidth - kGap, rect.height };

		if (label != nullptr)
			GuiLabel(labelBounds, label);                 // label in its own fixed column

		float sliderValue = (float)*value;
		GuiSliderBar(sliderBounds, nullptr, nullptr, &sliderValue, (float)minValue, (float)maxValue);
		if (!editMode)
			*value = (int)std::lround(sliderValue);

		if (GuiValueBox(boxBounds, nullptr, value, minValue, maxValue, editMode))
			editMode = !editMode;

		return *value != oldValue;
	}

	bool GUIElements::GuiSliderBarFloat(GUILayout& layout, const char* label, float* value, float minValue, float maxValue)
	{
		auto rect = layout.Next();

		constexpr float kBoxWidth = 60.0f, kGap = 8.0f;

		struct State { bool editMode = false; char text[33] = ""; };
		static std::unordered_map<const float*, State> states;
		State& s = states[value];

		const float oldValue = *value;

		// Split the row: [label][slider][gap][box]
		Rectangle labelBounds = { rect.x, rect.y, layout.GetLabelWidth(), rect.height };
		Rectangle boxBounds = { rect.x + rect.width - kBoxWidth, rect.y, kBoxWidth, rect.height };
		Rectangle sliderBounds = { rect.x + layout.GetLabelWidth(), rect.y,
								   rect.width - layout.GetLabelWidth() - kBoxWidth - kGap, rect.height };

		if (label != nullptr)
			GuiLabel(labelBounds, label);                 // label in its own fixed column

		float sliderValue = (float)*value;
		GuiSliderBar(sliderBounds, nullptr, nullptr, &sliderValue, (float)minValue, (float)maxValue);
		if (!s.editMode)
		{
			*value = sliderValue;
			snprintf(s.text, sizeof(s.text), "%.3f", *value);   // keep the box text in sync
		}

		if (GuiValueBoxFloat(boxBounds, nullptr, s.text, value, s.editMode))
		{
			s.editMode = !s.editMode;
			if (!s.editMode)                                     // finished typing: clamp
				*value = std::clamp(*value, minValue, maxValue);
		}

		return *value != oldValue;
	}

	bool GUIElements::GuiVector3(GUILayout& layout, const char* label, Vector3* value)
	{
		auto rect = layout.Next();

		constexpr float kGap = 4.0f;

		// Per-vector state that must survive between frames:
		// one text buffer and one edit flag per component
		struct State { bool editMode[3] = {}; char text[3][33] = {}; };
		static std::unordered_map<const Vector3*, State> states;
		State& s = states[value];

		const Vector3 oldValue = *value;
		float* components[3] = { &value->x, &value->y, &value->z };

		// Split the row: [label][x box][gap][y box][gap][z box]
		const float labelWidth = layout.GetLabelWidth();
		const float boxWidth = (rect.width - labelWidth - 2.0f * kGap) / 3.0f;

		Rectangle labelBounds = { rect.x, rect.y, labelWidth, rect.height };

		if (label != nullptr)
			GuiLabel(labelBounds, label);                 // label in its own fixed column

		for (int i = 0; i < 3; i++)
		{
			Rectangle boxBounds = { rect.x + labelWidth + i * (boxWidth + kGap), rect.y, boxWidth, rect.height };

			// The box displays its text buffer, so keep it in sync with the value
			// whenever the user isn't typing in it
			if (!s.editMode[i])
				snprintf(s.text[i], sizeof(s.text[i]), "%.3f", *components[i]);

			if (GuiValueBoxFloat(boxBounds, nullptr, s.text[i], components[i], s.editMode[i]))
				s.editMode[i] = !s.editMode[i];
		}

		return value->x != oldValue.x || value->y != oldValue.y || value->z != oldValue.z;   // true if changed this frame
	}

	int GUIElements::GuiButton(GUILayout& layout, const char* text)
	{
		auto rect = layout.Next();
		
		return ::GuiButton(rect, text);
	}

	// Layout

	VerticalLayout::VerticalLayout(float x, float y, float width)
		: VerticalLayout(x, y, width, 5.0f)
	{
	}

	VerticalLayout::VerticalLayout(float x, float y, float width, float spacing)
		: VerticalLayout(x, y, {0, 0, 0, 0}, width, spacing, 100.0f)
	{
	}

	VerticalLayout::VerticalLayout(float x, float y, Vector4 padding, float width, float spacing, float labelWidth)
	{
		pos = { x, y };
		this->padding = padding;
		this->dim = { width, padding.x + padding.z};

		currY = y + padding.x;
		this->spacing = spacing;

		this->labelWidth = (labelWidth < width) ? labelWidth : width;
	}

	// Rectangle for the next row; advances the cursor
	Rectangle VerticalLayout::Next()
	{
		Rectangle elemRect = { pos.x + padding.w, currY + spacing,  dim.x - padding.w - padding.y, rowHeight };

		currY += spacing + rowHeight;
		dim.y += spacing + rowHeight;

		return elemRect;
	}

	Rectangle VerticalLayout::PeekNext()
	{
		Rectangle elemRect = { pos.x + padding.w, currY + spacing,  dim.x - padding.w - padding.y, rowHeight };
		return elemRect;
	}
	
	float VerticalLayout::GetLabelWidth()
	{
		return labelWidth;
	}

	Rectangle VerticalLayout::GetLayoutRect()
	{
		return {pos.x, pos.y, dim.x, dim.y};
	}
	
	inline void VerticalLayout::Space(float amount)
	{
		currY += amount;
		dim.y += amount;
	}
}