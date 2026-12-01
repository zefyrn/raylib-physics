#pragma once
#include "collision.h"
#include "body.h"
#include <unordered_map>
#include <cstdint>
#include "constraints.h"

struct world {
	std::vector<body> bodyList;
	std::vector<ropeConstraint> ropeList;
	std::vector<int> bigBodyList;
	std::unordered_map<int64_t, std::vector<int>> grid;
	int selectedBodyIndex=-1;
	void updateRopeIndex(int deletedIndex);
	void createRope(int aIndex, int bIndex);
	void createBody(Vector2 center, float size, int edgeNumber, float speedX, float speedY, Color pickedColor, bool isStatic,Vector2 rectSize);
	void step(float dt, float gravity);
	void applyGrab(float dt, float gravity,Vector2 mousePos);
	void resolveCollisions(const collisionInfo& info, body& a, body& b, float gravity, float dt);
	void buildGrid(float cellWidth, float cellHeight);
	void pickObject(Vector2 mousePos, bool ignoreStatic);
};
