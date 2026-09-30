#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Vector3.h>

#include <qtpch.h>

namespace Quanta::Math
{
	/// <summary>
	/// An Axis Aligned Bounding Box
	/// </summary>
	struct QUANTA_API Bounds
	{
		Vector3 min;
		Vector3 max;

		Bounds();

		Bounds(const Vector3& min, const Vector3& max);

		Vector3 Center() const;

		/// <summary>
		/// Grow to encapsulate another bounds.
		/// </summary>
		/// <param name="b">The bounds to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		inline bool Encapsulate(const Bounds& b);

		/// <summary>
		/// Grow to encapsulate a point.
		/// </summary>
		/// <param name="p">The point to encapsulate.</param>
		/// <returns>true if the bounds actually changed.</returns>
		inline bool Encapsulate(const Vector3& p);
	};
}