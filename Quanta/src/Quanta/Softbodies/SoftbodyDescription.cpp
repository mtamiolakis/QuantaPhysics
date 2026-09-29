#include "qtpch.h"
#include "SoftbodyDescription.h"


Quanta::SoftbodyDescription::SoftbodyDescription() {
	this->particles = {};
	this->distanceConstraints = {};
	this->volumeConstraints = {};

	this->physicsMaterials = {};
	this->physicsMaterials.push_back(SoftPhysicsMaterialDescription::Default());
}