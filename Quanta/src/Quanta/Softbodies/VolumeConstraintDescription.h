#pragma once

namespace Quanta {
	struct VolumeConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;
		int particleCIndex = 0;
		int particleDIndex = 0;

		float restVolume = 0;

		int physicsMaterialIndex = 0;
	};
}