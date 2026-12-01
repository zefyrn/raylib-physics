#define _CRT_SECURE_NO_WARNINGS
#define RAYGUI_IMPLEMENTATION
#include "ui.h"
#include "raygui.h"


void drawUI(bool& menuOpen, bool& isStatic, float& size, float& edgeCount, float screenWidth,float& speedX, float& speedY, Color& pickedColor,Vector2& rectSize){
	GuiSetStyle(DEFAULT, TEXT_SIZE, 40);
	if (GuiButton(Rectangle{ screenWidth - 200.0f, 10, 200, 60 }, menuOpen ? "Spawner" : "Spawner"))menuOpen = !menuOpen;
	if (menuOpen) {
		float x = screenWidth - 400;
		float y = 100.0f;
		GuiPanel(Rectangle{ x,y,400,600 }, nullptr);
		GuiSlider(Rectangle{ x + 120, y + 10, 200, 40 },"Edges", TextFormat("%d", (int)edgeCount),&edgeCount, 3, 12);
		GuiSlider(Rectangle{ x + 80, y + 65, 200, 40 }, "Size", TextFormat("%d", (int)size), &size, 3, 1000);
		GuiLabel(Rectangle{ x+100, y+120, 200, 30 }, "Speed");
		GuiSlider(Rectangle{ x + 30, y + 160, 100, 40 }, "x", TextFormat("%d", (int)speedX), &speedX, -200, 200);
		GuiSlider(Rectangle{ x + 220, y + 160, 100, 40 }, "y", TextFormat("%d", (int)speedY), &speedY, -200, 200);
		GuiColorPicker(Rectangle{ x + 10, y + 215, 150, 150 }, nullptr, &pickedColor);
		GuiCheckBox(Rectangle{ x + 10, y + 375, 40, 40 }, "isStatic", &isStatic);
		if (static_cast<int>(edgeCount) == 4) {
			GuiSlider(Rectangle{ x + 120, y + 430, 200, 40 }, "Width", TextFormat("%d", (int)rectSize.x), &rectSize.x, 10,400);
			GuiSlider(Rectangle{ x + 120, y + 485, 200, 40 }, "Heigth", TextFormat("%d", (int)rectSize.y), &rectSize.y,10, 400);
		}
	}
	
}