#include <Quanta.h>

int main()
{
	Quanta::XPBDSolver* solver = new Quanta::XPBDSolver();

	solver->Step(0.0f);
}