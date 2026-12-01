#pragma once
#include <vector>
#include "body.h"
#include "raylib.h"

struct ropeConstraint {
	int a, b;
	float length;
	Color color;
};

void solveRopeSpeed(ropeConstraint& c, std::vector<body>& bodies, float dt);
void solveRopePositions(ropeConstraint& c, std::vector<body>& bodies);
