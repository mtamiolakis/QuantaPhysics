#pragma once

#include <raylib.h>
#include <math.h>
#include <stdlib.h>
#include <algorithm>
#include <vector>
#include <string>
#include <sstream>
#include <iostream>

namespace QuantaRenderer
{


	class Application
	{
	private:
		// Fixed time step: physics runs at a constant rate, independent of the frame rate
		float fixedDt = 0.02f;
		// Longest frame time fed to the simulation, so a slow frame can't trigger an ever-growing number of catch-up steps
		float maxFrameTime = 0.25f;
		float accumulator = 0.0f;

	public:
		int Run();
	};

}