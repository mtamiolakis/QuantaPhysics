#pragma once

#include "QUANTA_API.h"

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta {
	struct QUANTA_API ShapeHandle
	{
	private:
		// Unlike other handles (SoftbodyHandle, RigidbodyHandle, ...) this handle directly stores the internal memory location of
		// the shape. This is not a problem, since the shapes never change memory location, unlike bodies which may change for performance reasons.

		unsigned int packedValue; // A packed value storing the shape type, the position in the shape collection and a validity bit.

	public:
		ShapeHandle();

		/// <summary>
		/// Creates a new shape location indexer.
		/// </summary>
		/// <param name="typeIndex">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		ShapeHandle(int typeIndex, int index);

		/// <summary>
		/// Creates a new shape location indexer.
		/// </summary>
		/// <param name="type">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		ShapeHandle(ShapeType type, int index);

		unsigned int GetRawValue() const;

		inline int GetShapeTypeIndex() const;

		inline ShapeType GetShapeType() const;

		inline int GetIndex() const;

		inline bool IsValid() const; // Use this to make sure that the index is valid. We set the MSB with 1 when the memory location is valid.

		inline void Invalidate();
	};
}