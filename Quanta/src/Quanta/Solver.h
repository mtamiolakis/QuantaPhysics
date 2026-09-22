#pragma once

namespace Quanta
{
	class SolverBase
	{
	public:
		virtual void Step() = 0;
		void SetDescription();
		SolverDescription
	};
};