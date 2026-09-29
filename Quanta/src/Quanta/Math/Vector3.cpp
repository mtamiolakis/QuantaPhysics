#include "qtpch.h"
#include "Vector3.h"

Vector3::Vector3(float x, float y, float z)
{
	this->x = x;
	this->y = y;
	this->z = z;
}

inline Vector3 Vector3::operator+(const Vector3& v)
{
	return Vector3(this->x + v.x, this->y + v.y, this->z + v.z);
}
