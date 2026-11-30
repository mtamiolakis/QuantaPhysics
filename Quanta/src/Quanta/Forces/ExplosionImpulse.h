#pragma once

#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	class PhysicsWorld;
	struct Explosion;

	// Pushes one collider's body as if the explosion went off, waking it in the proccess.
	void ApplyExplosion(PhysicsWorld& world, ColliderHandle collider, const Explosion& explosion);
}