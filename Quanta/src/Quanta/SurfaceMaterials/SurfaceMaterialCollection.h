#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>

#include <vector>
#include <cassert>

namespace Quanta
{
	class SurfaceMaterialCollection
	{
	private:
		Collections::IdPool idPool;
		std::vector<SurfaceMaterial> materials;
	public:

		SurfaceMaterialCollection()
			: materials({SurfaceMaterial()})
		{
			idPool.Get(); // Get id 0 for the default material.
		}
	
		SurfaceMaterialHandle Add(const SurfaceMaterialDescription& desc)
		{
			SurfaceMaterialHandle handle(idPool.Get());

			// Ensure capacity
			const size_t index = (size_t)(int)handle;

			// Ensure size
			if (index >= materials.size())
			{
				materials.resize(index + 1);
			}

			materials[index] = SurfaceMaterial{ desc.staticFriction, desc.kineticFriction, desc.restitution, desc.rollingResistance };
		}

		void Update(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc)
		{
			materials[handle] = SurfaceMaterial{ desc.staticFriction, desc.kineticFriction, desc.restitution, desc.rollingResistance };
		}

		void Remove(const SurfaceMaterialHandle handle)
		{
			// material 0 should never be removed.
			assert((int)handle != 0);

			idPool.Release(handle);
		}

		// Converts the internal material values to a description.
		SurfaceMaterialDescription ExtractDescripion(const SurfaceMaterialHandle handle) const
		{
			const SurfaceMaterial& mat = materials[handle];

			return SurfaceMaterialDescription(mat.staticFriction, mat.kineticFriction, mat.restitution, mat.rollingResistance);
		}

		const SurfaceMaterial& GetInternalMaterial(const SurfaceMaterialHandle handle) const
		{
			return materials[handle];
		}

		// Gets if material exists. Warning Slow!
		bool MaterialExists(const SurfaceMaterialHandle handle) const
		{
			return idPool.IsIdUsed(handle);
		}
	};
}