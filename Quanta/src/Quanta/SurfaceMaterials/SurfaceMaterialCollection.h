#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>

#include <vector>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	class SurfaceMaterialCollection
	{
	private:
		Collections::IdPool idPool;
		std::vector<SurfaceMaterial> materials;
	public:

		SurfaceMaterialCollection()
			: materials({SurfaceMaterial::FromDescription(SurfaceMaterialDescription())})
		{
			idPool.Get(); // Get id 0 for the default material.
		}
	
		SurfaceMaterialHandle Add(const SurfaceMaterialDescription& desc)
		{
			SurfaceMaterialHandle handle(idPool.Get());

			// Ensure size
			if (handle >= materials.size())
			{
				materials.resize(handle + 1);
			}

			materials[handle] = SurfaceMaterial::FromDescription(desc);

			return handle;
		}

		void Update(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc)
		{
			materials[handle] = SurfaceMaterial::FromDescription(desc);
		}

		void Remove(const SurfaceMaterialHandle handle)
		{
			// material 0 should never be removed.
			QT_ASSERT((int)handle != 0, "The default material (0) can't be removed");

			idPool.Release(handle);
		}

		// Converts the internal material values to a description.
		SurfaceMaterialDescription GetDescription(const SurfaceMaterialHandle handle) const
		{
			return materials[handle].ToDescription();
		}

		const SurfaceMaterial& GetInternalMaterial(const SurfaceMaterialHandle handle) const
		{
			return materials[handle];
		}

		// Gets if material exists.
		bool SurfaceMaterialExists(const SurfaceMaterialHandle handle) const
		{
			return idPool.IsIdUsed(handle);
		}

		void Clear()
		{
			materials.clear();
			idPool.Clear();

			// Add the default material back
			materials.push_back(SurfaceMaterial::FromDescription(SurfaceMaterialDescription()));
			idPool.Get();
		}
	};
}