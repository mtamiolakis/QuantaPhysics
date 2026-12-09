#pragma once

#include <Quanta/Softbodies/SoftbodyView.h>

#include <algorithm>
#include <Quanta/Diagnostics/Assert.h>
#include <cstdint>
#include <vector>

namespace Quanta::Utilities
{
	// The particles the triangles use, each once, in index order. 
	// Appends to out without clearing first.
	inline void ComputeTriangleParticles(const std::vector<uint32_t>& triangles, size_t particleCount, std::vector<uint32_t>& outParticles)
	{
		std::vector<bool> used(particleCount, false);
		for (const uint32_t index : triangles)
			used[index] = true;

		for (uint32_t i = 0; i < (uint32_t)particleCount; i++)
			if (used[i])
				outParticles.push_back(i);
	}
}