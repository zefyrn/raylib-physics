#include "world.h"
#include "math.h"
#include <algorithm>
#include "raymath.h"
#include <cmath>
void world::updateRopeIndex(int deletedIndex) {
	if (deletedIndex != -1) {
		for (int i = 0; i < ropeList.size();) {
			ropeConstraint& rope = ropeList[i];
			if (rope.a == deletedIndex || rope.b == deletedIndex) {
				ropeList.erase(ropeList.begin() + i);
				continue;
			}
			
			if (rope.a > deletedIndex) rope.a -= 1;
			if (rope.b > deletedIndex) rope.b -= 1;
			i++;
		}
	}

}
void world::buildGrid(float cellWidth, float cellHeight) {
	grid.clear();
	bigBodyList.clear();
	for (int i = 0; i < (int)bodyList.size(); i++) {
		const body& b = bodyList[i];

		if (b.bodyArea > cellWidth * cellHeight) {

			bigBodyList.push_back(i);
		}
		else {
			int gx = b.centerOfMass.x / cellWidth;
			int gy = b.centerOfMass.y / cellHeight;
			int64_t key = (static_cast<int64_t>(gx) << 32) | static_cast<uint32_t>(gy);
			grid[key].push_back(i);
		}
	}

}

void world::pickObject(Vector2 mousePos, bool ignoreStatic) {
	selectedBodyIndex = -1;
	for (int idx = 0; idx < (int)bodyList.size(); idx++) {
		const body& b = bodyList[idx];
		size_t n = b.accuratePoints.size();
		if (bodyList[idx].invMass == 0 && ignoreStatic) continue;
		bool inside = true;
		for (size_t i = 0; i < n; i++) {
			Vector2 v1 = b.accuratePoints[i];
			Vector2 v2 = b.accuratePoints[(i + 1) % n];
			Vector2 edge = { v2.x - v1.x, v2.y - v1.y };
			Vector2 toPoint = { mousePos.x - v1.x, mousePos.y - v1.y };
			if (perpDot(edge, toPoint) < 0.0f) {
				inside = false;
				break;
			}
		}
		if (inside) {
			selectedBodyIndex = idx;
		}
	}
}
void world::applyGrab(float dt, float gravity, Vector2 mousePos) {
	if (selectedBodyIndex < 0) return;
	body& b = bodyList[selectedBodyIndex];
	float m = 1.0f / b.invMass;
	float w0 = 5;
	float zeta = 0.7f;
	float k = m * w0 * w0;
	float c = 2 * m * zeta * w0;
	Vector2 F = (mousePos - b.centerOfMass) * k - b.speed * c;
	float len = std::sqrt(F.x * F.x + F.y * F.y);
	float Fmax = m * gravity * 20;
	if (len > Fmax) F = F * (Fmax / len);
	b.speed += F * (b.invMass * dt);
}
void world::resolveCollisions(const collisionInfo& info, body& a, body& b, float gravity, float dt) {
	float total = a.invMass + b.invMass;
	if (total == 0.0f) return;

	const float slop = 0.05f;
	const float percent = 0.4f;
	float corr = std::max(0.0f, info.depth - slop) * percent;
	float ca = corr * a.invMass / total;
	float cb = corr * b.invMass / total;
	a.centerOfMass.x -= ca * info.normal.x;
	a.centerOfMass.y -= ca * info.normal.y;
	b.centerOfMass.x += cb * info.normal.x;
	b.centerOfMass.y += cb * info.normal.y;

	for (int i = 0; i < info.contactCount;i++) {
		Vector2 cp = info.contactPoints[i];

		Vector2 rA = { cp.x - a.centerOfMass.x,cp.y - a.centerOfMass.y };
		Vector2 rB = { cp.x - b.centerOfMass.x,cp.y - b.centerOfMass.y };

		Vector2 vAp = { a.speed.x + perpScale(a.angVel,rA).x,a.speed.y + perpScale(a.angVel,rA).y };
		Vector2 vBp = { b.speed.x + perpScale(b.angVel,rB).x,b.speed.y + perpScale(b.angVel,rB).y };
		Vector2 rel = { vBp.x - vAp.x, vBp.y - vAp.y };
		float vn = dotProduct(rel, info.normal);
		if (vn < 0.0f) {
			Vector2 friction_impulse;
			float e = std::min(a.restitution, b.restitution);
			if (vn > -gravity * dt * 2.0f) e = 0.0f;
			float raN = perpDot(rA, info.normal);
			float rbN = perpDot(rB, info.normal);
			float denom = a.invMass + b.invMass
				+ raN * raN * a.invInertia
				+ rbN * rbN * b.invInertia;

			float j = -(1.0f + e) * vn / denom;


			Vector2 impulse = { j * info.normal.x, j * info.normal.y };
			a.speed.x -= j * a.invMass * info.normal.x;
			a.speed.y -= j * a.invMass * info.normal.y;
			b.speed.x += j * b.invMass * info.normal.x;
			b.speed.y += j * b.invMass * info.normal.y;
			a.angVel -= perpDot(rA, impulse) * a.invInertia;
			b.angVel += perpDot(rB, impulse) * b.invInertia;

			Vector2 rv = (b.speed + perpScale(b.angVel, rB)) - (a.speed + perpScale(a.angVel, rA));
			Vector2 t = rv - info.normal * dotProduct(rv, info.normal);
			float tLen = sqrt(t.x * t.x + t.y * t.y);
			if (tLen > 1e-6f) {
				t.x /= tLen;
				t.y /= tLen;
				float raT = perpDot(rA, t);
				float rbT = perpDot(rB, t);
				float denomT = a.invMass + b.invMass + raT * raT * a.invInertia + rbT * rbT * b.invInertia;
				float jt = -dotProduct(rv, t) / denomT;
				float mu_s = 0.3f;
				float mu_d = 0.2f;
				Vector2 frictionImpulse;
				if (fabs(jt) <= j * mu_s) {
					frictionImpulse = { jt * t.x, jt * t.y };
				}
				else {
					frictionImpulse = { -j * mu_d * t.x, -j * mu_d * t.y };
				}
				a.speed.x -= frictionImpulse.x * a.invMass;
				a.speed.y -= frictionImpulse.y * a.invMass;
				b.speed.x += frictionImpulse.x * b.invMass;
				b.speed.y += frictionImpulse.y * b.invMass;
				a.angVel -= perpDot(rA, frictionImpulse) * a.invInertia;
				b.angVel += perpDot(rB, frictionImpulse) * b.invInertia;
			}
		}
	}


	a.accuratePoints = a.updatedPoints();
	b.accuratePoints = b.updatedPoints();
}
void world::createRope(int aIndex, int bIndex) {
	ropeConstraint newRope;
	newRope.a = aIndex;
	newRope.b = bIndex;
	Vector2 d = { bodyList[aIndex].centerOfMass.x - bodyList[bIndex].centerOfMass.x,bodyList[aIndex].centerOfMass.y - bodyList[bIndex].centerOfMass.y };
	float len = length(d);
	newRope.length = len;
	ropeList.push_back(newRope);
}
void world::createBody(Vector2 center, float size, int edgeNumber, float speedX, float speedY, Color pickedColor, bool isStatic, Vector2 rectSize) {
	body b;
	if (edgeNumber == 4) {
		std::vector<Vector2> points;
		points.push_back({ -rectSize.x,-rectSize.y });
		points.push_back({ rectSize.x,-rectSize.y });
		points.push_back({ rectSize.x,rectSize.y });
		points.push_back({ -rectSize.x,rectSize.y });

		b.width = rectSize.x;
		b.height = rectSize.y;
		b.points = points;
	}
	else {
		const float pi = 3.14159265358979f;
		float radius = size / 2.0f;
		float maxX = 0.0f;
		float maxY = 0.0f;
		float startAngle = pi + pi / edgeNumber;
		std::vector<Vector2> points;
		for (int i = 0; i < edgeNumber;i++) {
			float angle = startAngle + 2.0f * pi * i / edgeNumber;
			Vector2 p = { radius * std::cos(angle), radius * std::sin(angle) };
			points.push_back(p);
			maxX = std::max(maxX, std::fabs(p.x));
			maxY = std::max(maxY, std::fabs(p.y));
		}



		b.width = maxX;
		b.height = maxY;
		b.points = points;

	}
	b.speed = { speedX,speedY };
	b.invMass = 1;
	if (isStatic) b.invMass = 0;
	b.calculateArea();
	b.calculateMomentOfInertia();
	b.centerOfMass = center;
	b.accuratePoints = b.updatedPoints();
	b.color = pickedColor;
	bodyList.push_back(b);
}
void world::step(float dt, float gravity) {
	for (body& b : bodyList) {
		if (b.invMass != 0.0f) {
			Vector2 acc = { b.force.x * b.invMass,b.force.y * b.invMass + gravity };
			b.speed.x += acc.x * dt;
			b.speed.y += acc.y * dt;



			Vector2 d = { b.speed.x * dt, b.speed.y * dt };
			b.centerOfMass.x += d.x;
			b.centerOfMass.y += d.y;
			b.angVel += b.torque * b.invInertia * dt;
			b.angle += b.angVel * dt;

			b.accuratePoints = b.updatedPoints();

		}
		b.force = { 0,0 };
		b.torque = 0.0f;
	}
	buildGrid(200, 200);
	for (int k = 0; k < 32; k++) {

		for (ropeConstraint& r : ropeList) {
			solveRopeSpeed(r, bodyList, dt);
			solveRopePositions(r, bodyList);
		}

		for (size_t i = 0; i < bodyList.size(); i++) {
			for (int ox : {-1, 0, 1}) {
				for (int oy : {-1, 0, 1}) {
					int gx = bodyList[i].centerOfMass.x / 200;
					int gy = bodyList[i].centerOfMass.y / 200;
					auto it = grid.find((static_cast<int64_t>(gx + ox) << 32) | static_cast<uint32_t>(gy + oy));
					if (it == grid.end()) continue;
					for (int j : it->second) {
						if (j <= (int)i) continue;
						collisionInfo info = collide(bodyList[i], bodyList[j]);
						if (info.hit) {

							resolveCollisions(info, bodyList[i], bodyList[j], gravity, dt);
						}
					}
				}
			}
			for (int j : bigBodyList) {
				if (j == (int)i) continue;
				if (bodyList[i].bodyArea > 200 * 200 && j < (int)i) continue;
				collisionInfo info = collide(bodyList[i], bodyList[j]);
				if (info.hit) resolveCollisions(info, bodyList[i], bodyList[j], gravity, dt);
			}
		}
	}

	for (body& b : bodyList) {
		if (b.invMass == 0.0f) continue;
		if (fabs(b.speed.x) < 0.1f && fabs(b.speed.y) < 0.1f && fabs(b.angVel) < 0.1f) {
			b.speed = { 0.0f, 0.0f };
			b.angVel = 0.0f;
		}
	}
}