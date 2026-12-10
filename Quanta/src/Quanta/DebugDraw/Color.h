#pragma once

#include <cstdint>
#include <cmath>

namespace Quanta
{
	/**
	 * @brief An 8-bit RGBA color, for debug drawing.
	 * @ingroup Debugging
	 */
	struct Color
	{
		uint8_t r;	///< The red channel, 0 to 255.
		uint8_t g;	///< The green channel, 0 to 255.
		uint8_t b;	///< The blue channel, 0 to 255.
		uint8_t a;	///< The alpha channel, 0 to 255. 255 is opaque.

		/** @brief Creates opaque white. */
		constexpr Color() : r(255), g(255), b(255), a(255) {}

		/** @brief Creates a color from 0 to 255 channels. */
		constexpr Color(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) : r(r), g(g), b(b), a(a) {}

		/** @brief Reads a hex string like `#43FF64FF`, or `#43FF64` for opaque. Returns magenta if it can't be read. */
		static constexpr Color FromHex(const char* hexString)
		{
			if (hexString == nullptr)
				return Magenta();

			if (*hexString == '#')
				hexString++;

			uint32_t value = 0;
			int digits = 0;
			for (; hexString[digits] != '\0'; digits++)
			{
				const int digit = HexDigit(hexString[digits]);
				if (digit < 0 || digits >= 8)
					return Magenta();

				value = (value << 4) | (uint32_t)digit;
			}

			if (digits == 6)
				return FromRGBA32((value << 8) | 0xFFu);
			if (digits == 8)
				return FromRGBA32(value);

			return Magenta();
		}

		/** @brief Creates a color from a `0xRRGGBBAA` value. */
		static constexpr Color FromRGBA32(uint32_t rgba)
		{
			return Color((uint8_t)(rgba >> 24), (uint8_t)(rgba >> 16), (uint8_t)(rgba >> 8), (uint8_t)rgba);
		}

		/** @brief Creates a color from 0 to 1 channels, clamped. */
		static constexpr Color FromFloats(float r, float g, float b, float a = 1.0f)
		{
			return Color(ToByte(r), ToByte(g), ToByte(b), ToByte(a));
		}

		/** @brief Gets the color as a `0xRRGGBBAA` value. */
		constexpr uint32_t ToRGBA32() const
		{
			return ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | a;
		}

		/** @brief Gets the color as a `0xAABBGGRR` value, which has the byte order most GPU APIs expect on little-endian machines. */
		constexpr uint32_t ToABGR32() const
		{
			return ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)g << 8) | r;
		}

		/** @brief Returns the color with another alpha. */
		constexpr Color WithAlpha(uint8_t alpha) const { return Color(r, g, b, alpha); }

		/** @brief Returns the color with red, green and blue multiplied by `factor`, clamped. Alpha is unchanged. */
		constexpr Color Scaled(float factor) const
		{
			return Color(ToByte(r * factor / 255.0f), ToByte(g * factor / 255.0f), ToByte(b * factor / 255.0f), a);
		}

		/** @brief Blends from `from` at `t` = 0 to `to` at `t` = 1. */
		static constexpr Color Lerp(const Color& from, const Color& to, float t)
		{
			return Color(
				(uint8_t)(from.r + (to.r - from.r) * t + 0.5f),
				(uint8_t)(from.g + (to.g - from.g) * t + 0.5f),
				(uint8_t)(from.b + (to.b - from.b) * t + 0.5f),
				(uint8_t)(from.a + (to.a - from.a) * t + 0.5f));
		}

		/** @brief Returns a color for an index, with hues spread out so neighboring indices look different. */
		static Color FromIndex(uint32_t index, uint8_t alpha = 255)
		{
			const float hue = std::fmod((float)index * 0.618033988f, 1.0f);
			return FromHSV(hue, 0.65f, 0.95f, alpha);
		}

		/** @brief Creates a color from hue, saturation and value, each from 0 to 1. */
		static Color FromHSV(float h, float s, float v, uint8_t alpha = 255)
		{
			const float h6 = std::fmod(h, 1.0f) * 6.0f;
			const int sector = (int)h6;
			const float f = h6 - (float)sector;

			const float p = v * (1.0f - s);
			const float q = v * (1.0f - s * f);
			const float t = v * (1.0f - s * (1.0f - f));

			float r, g, b;
			switch (sector)
			{
			case 0:  r = v; g = t; b = p; break;
			case 1:  r = q; g = v; b = p; break;
			case 2:  r = p; g = v; b = t; break;
			case 3:  r = p; g = q; b = v; break;
			case 4:  r = t; g = p; b = v; break;
			default: r = v; g = p; b = q; break;
			}

			return Color(ToByte(r), ToByte(g), ToByte(b), alpha);
		}

		/** @brief Returns `true` if all channels are equal, `false` otherwise. */
		constexpr bool operator==(const Color& other) const { return r == other.r && g == other.g && b == other.b && a == other.a; }
		/** @brief Returns `true` if any channel differs, `false` otherwise. */
		constexpr bool operator!=(const Color& other) const { return !(*this == other); }

		static constexpr Color White() { return Color(255, 255, 255); }		///< Opaque white.
		static constexpr Color Black() { return Color(0, 0, 0); }			///< Opaque black.
		static constexpr Color Gray() { return Color(128, 128, 128); }		///< Opaque gray.
		static constexpr Color Red() { return Color(255, 0, 0); }			///< Opaque red.
		static constexpr Color Green() { return Color(0, 255, 0); }			///< Opaque green.
		static constexpr Color Blue() { return Color(0, 0, 255); }			///< Opaque blue.
		static constexpr Color Yellow() { return Color(255, 255, 0); }		///< Opaque yellow.
		static constexpr Color Cyan() { return Color(0, 255, 255); }		///< Opaque cyan.
		static constexpr Color Magenta() { return Color(255, 0, 255); }		///< Opaque magenta.
		static constexpr Color Orange() { return Color(255, 165, 0); }		///< Opaque orange.
		static constexpr Color Clear() { return Color(0, 0, 0, 0); }		///< Fully transparent.

	private:
		static constexpr int HexDigit(char c)
		{
			if (c >= '0' && c <= '9') return c - '0';
			if (c >= 'a' && c <= 'f') return c - 'a' + 10;
			if (c >= 'A' && c <= 'F') return c - 'A' + 10;
			return -1;
		}

		static constexpr uint8_t ToByte(float value)
		{
			return value <= 0.0f ? 0 : value >= 1.0f ? 255 : (uint8_t)(value * 255.0f + 0.5f);
		}
	};
}