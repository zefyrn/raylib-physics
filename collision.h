#pragma once
#include "body.h"
#include <limits>
bool AABB(const body& a, const body& b);
struct collisionInfo {
	bool hit = false;
	Vector2 normal = { 0,0 };
	float depth = std::numeric_limits<float>::max();
	Vector2 contactPoints[2] = { {0,0},{0,0} };
	int contactCount = 0;
};
collisionInfo collide(const body& b1, const body& b2);
bool testAxes(const body& a, const body& B, collisionInfo& info);
