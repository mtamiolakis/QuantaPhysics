#include <qtpch.h>

#include "ShapeHandle.h"

namespace Quanta
{
	 ShapeHandle::ShapeHandle(int val)
		: value(val)
	{}

	 ShapeHandle::operator int() const
	 {
		 return this->value;
	 }

	 bool ShapeHandle::operator==(const ShapeHandle & other) const
	 {
		 return this->value == other.value;
	 }

	 bool ShapeHandle::operator!=(const ShapeHandle& other) const
	 {
		 return this->value != other.value;
	 }
}