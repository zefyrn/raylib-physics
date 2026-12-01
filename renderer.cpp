#include "renderer.h"
Vector2 toScreen(Vector3 cam,Vector2 point) {
	return { (point.x + cam.x) * cam.z,(point.y + cam.y) * cam.z };
}
void renderer::init(int width, int height, const char* title) {
	InitWindow(width, height, title);
	SetTargetFPS(60);
}
void renderer::draw(const std::vector<body>& renderQueue, const std::vector<ropeConstraint>& renderQueueRope, const Color& backgroundColor, const Vector3& cam) {
	ClearBackground(backgroundColor);
	for (const body& object : renderQueue) {
		for (const triangle& triang : triangleFan(object.accuratePoints)) {
			DrawTriangle(toScreen(cam,triang.c),toScreen(cam,triang.b),toScreen(cam,triang.a), object.color);
		}

	}
	for (const ropeConstraint& rope : renderQueueRope) {
		DrawLineEx(toScreen(cam,renderQueue[rope.a].centerOfMass),toScreen(cam,renderQueue[rope.b].centerOfMass), 5, rope.color);
	}
	DrawFPS(10, 10);
}
void renderer::shutdown() {
	CloseWindow();
}
