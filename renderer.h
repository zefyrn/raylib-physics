#pragma once
#include "raylib.h"
#include <vector>
#include "constraints.h"
#include "body.h"

struct renderer {
	void init(int width, int height, const char* title);
	void draw(const std::vector<body>& renderQueue, const std::vector<ropeConstraint>& renderQueueRope, const Color& backgroundColor, const Vector3& Camera);	
	void shutdown();
};
