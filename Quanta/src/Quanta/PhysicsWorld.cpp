#include "qtpch.h"
#include "PhysicsWorld.h"

Quanta::PhysicsWorld::PhysicsWorld()
	:PhysicsWorld(24, 2048)
{
	
}

Quanta::PhysicsWorld::PhysicsWorld(int expectedSoftbodyCount, int expectedRigidbodyCount)
	:softbodies(expectedSoftbodyCount), integrator(softbodies)
{}
