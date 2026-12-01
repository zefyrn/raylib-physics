#include "renderer.h"
#include "world.h"
#include <algorithm>
#include "ui.h"
float screenWidth = 1800;
float screenHeight = 1200;
int main(void)
{
	int ropeX = -1;

	float size = 100.0f;
	float edgeNumber = 4;
	float speedX = 0;
	float speedY = 0;
	Vector2 rectSize = { 50,50 };
	Color pickedColor = RED;
	bool isStatic = false;
	
	bool menuOpen = false;
	bool paused = false;
	renderer rend1;
	rend1.init(screenWidth, screenHeight, "Physics Engine");
	world scene;
	Vector3 cam = { 0,0,1};
	scene.createBody({ 900, 1100 }, 1, 4, 0, 0, WHITE, true, { 1000,100 });
	while (!WindowShouldClose())
	{
		Vector2 mousePos = { (GetMousePosition().x /cam.z-cam.x) ,(GetMousePosition().y/cam.z-cam.y)};

		if (IsKeyDown(KEY_W)) {
			cam.y += 30*(1/cam.z);
		}
		else if (IsKeyDown(KEY_S)) {
			cam.y -= 30* (1 / cam.z);
		}
		if (IsKeyDown(KEY_D)) {
			cam.x -= 30 * (1 / cam.z);
		}
		else if (IsKeyDown(KEY_A)) {
			cam.x += 30 * (1 / cam.z);
		}
		if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
			scene.pickObject(mousePos,true);
		}
		if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && scene.selectedBodyIndex != -1) {
			scene.applyGrab(0.1, 8, mousePos);
		}
		if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
			scene.selectedBodyIndex = -1;
		}
		if (IsKeyPressed(KEY_Q)) scene.createBody({ mousePos.x, mousePos.y }, size, edgeNumber, speedX, speedY, pickedColor, isStatic, rectSize);
		if (IsKeyPressed(KEY_E)) scene.createBody({ mousePos.x, mousePos.y }, -size, edgeNumber, speedX, speedY, pickedColor, isStatic, {-rectSize.x,-rectSize.y});

		
		if (IsKeyPressed(KEY_R)) {
			scene.bodyList.clear();
			scene.ropeList.clear();
			scene.selectedBodyIndex = -1;
			scene.createBody({ 900, 1100 }, 1, 4, 0, 0, WHITE, true, { 1000,100 });
			ropeX = -1;
			cam = { 0,0,1};
		}
		if (IsKeyPressed(KEY_C)) {
			scene.pickObject(mousePos,false);
			if (ropeX == -1) { 
				ropeX = scene.selectedBodyIndex;
			}
			else {
				if (!(scene.selectedBodyIndex == ropeX)) {
					scene.createRope(ropeX, scene.selectedBodyIndex);
					ropeX = -1;
				}
				
			}
		}
		if (IsKeyPressed(KEY_BACKSPACE)) {
			scene.pickObject(mousePos, false);
			scene.updateRopeIndex(scene.selectedBodyIndex);	
			if(scene.selectedBodyIndex!=-1) scene.bodyList.erase(scene.bodyList.begin() + scene.selectedBodyIndex);
			scene.selectedBodyIndex = -1;
		}
		if (IsKeyPressed(KEY_SPACE)) paused = !paused;
		float wheel = GetMouseWheelMove();
		if (wheel != 0)
		{
			Vector2 mouseWorldBefore = {
				GetMousePosition().x / cam.z - cam.x,
				GetMousePosition().y / cam.z - cam.y
			};

			float zoomFactor = 1.1f;
			if (wheel > 0) cam.z *= zoomFactor;
			else           cam.z /= zoomFactor;

			Vector2 mouseWorldAfter = {
				GetMousePosition().x / cam.z - cam.x,
				GetMousePosition().y / cam.z - cam.y
			};

			cam.x += (mouseWorldAfter.x - mouseWorldBefore.x);
			cam.y += (mouseWorldAfter.y - mouseWorldBefore.y);
		}
		BeginDrawing();
		rend1.draw(scene.bodyList, scene.ropeList, BLACK,cam);
		drawUI(menuOpen, isStatic, size, edgeNumber, screenWidth, speedX, speedY, pickedColor, rectSize);
		EndDrawing();
		if (!paused) {
			scene.step(0.1f, 8.0f);
		}
	}

	rend1.shutdown();

	return 0;
}