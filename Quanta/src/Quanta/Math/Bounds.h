#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Vector3.h>

namespace Quanta::Math
{
	/// <summary>
	/// An Axis Aligned Bounding Box
	/// </summary>
	struct QUANTA_API Bounds
	{
		Vector3 min;
		Vector3 max;
	
		Bounds()
			:min(0), max(0) {}

		Bounds(const Vector3& min, const Vector3& max)
			: min(min), max(max) {}

		Vector3 Center() const
		{
			return Vector3((min.x + max.x) / 2.0f, (min.y + max.y) / 2.0f, (min.z + max.z) / 2.0f);
		}

		/// <summary>
		/// Grow to encapsulate another bounds.
		/// </summary>
		/// <param name="b">The bounds to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		inline bool Encapsulate(const Bounds& b)
		{
			bool changed = false;
			if (b.min.x < min.x)
			{
				this->min.x = b.min.x;
				changed = true;
			}

			if (b.min.y < this->min.y)
			{
				this->min.y = b.min.y;
				changed = true;
			}

			if (b.min.z < this->min.z)
			{
				this->min.z = b.min.z;
				changed = true;
			}

			if (this->max.x < b.max.x)
			{
				this->max.x = b.max.x;
				changed = true;
			}

			if (this->max.y < b.max.y)
			{
				this->max.y = b.max.y;
				changed = true;
			}

			if (this->max.z < b.max.z)
			{
				this->max.z = b.max.z;
				changed = true;
			}

			return changed;
		}

		/// <summary>
		/// Grow to encapsulate a point.
		/// </summary>
		/// <param name="p">The point to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		inline bool Encapsulate(const Vector3& p)
		{
			bool changed = false;
			if (p.x < min.x)
			{
				this->min.x = p.x;
				changed = true;
			}

			if (p.y < this->min.y)
			{
				this->min.y = p.y;
				changed = true;
			}

			if (p.z < this->min.z)
			{
				this->min.z = p.z;
				changed = true;
			}

			if (this->max.x < p.x)
			{
				this->max.x = p.x;
				changed = true;
			}

			if (this->max.y < p.y)
			{
				this->max.y = p.y;
				changed = true;
			}

			if (this->max.z < p.z)
			{
				this->max.z = p.z;
				changed = true;
			}

			return changed;
		}
	};
}