#pragma once

#include <QUANTA_API.h>

#include "Base.h"

#include "SoftbodyHandle.h"
#include "SoftbodyCollection.h"

namespace Quanta {
	/// <summary>
	/// A struct used to get a sofbody's values from inside the solver.
	/// </summary>
	struct QUANTA_API SoftbodyReference
	{
	private:
		SoftbodyHandle handle;
		const SoftbodyCollection& softbodyCollection;

	public:
		SoftbodyReference(SoftbodyHandle handle, const SoftbodyCollection& softbodyCollection);

		SoftbodyHandle GetHandle() const;

		const SoftbodyMemoryLocation& GetMemoryLocation() const;


	};
}

