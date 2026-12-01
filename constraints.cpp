#include "constraints.h"
#include "math.h"
#include "raylib.h"

void solveRopeSpeed(ropeConstraint& c, std::vector<body>& bodies, float dt) {
	float dist = length({ bodies[c.a].centerOfMass.x - bodies[c.b].centerOfMass.x,bodies[c.a].centerOfMass.y - bodies[c.b].centerOfMass.y });
	Vector2 n = normalizeVector({ bodies[c.a].centerOfMass.x - bodies[c.b].centerOfMass.x,bodies[c.a].centerOfMass.y - bodies[c.b].centerOfMass.y });
	float rel_v = dotProduct({ bodies[c.a].speed.x - bodies[c.b].speed.x,bodies[c.a].speed.y - bodies[c.b].speed.y }, n);
	float allowed=(c.length-dist) / dt;
	if (rel_v > 0) {
		float j =(rel_v-allowed)/(bodies[c.a].invMass+ bodies[c.b].invMass);	
		
		if (j <= 0) return;

		bodies[c.a].speed.x -= n.x * j * bodies[c.a].invMass;
		bodies[c.a].speed.y -= n.y * j * bodies[c.a].invMass;
		bodies[c.b].speed.x += n.x * j * bodies[c.b].invMass;
		bodies[c.b].speed.y += n.y * j * bodies[c.b].invMass;

	}
}
void solveRopePositions(ropeConstraint& c, std::vector<body>& bodies) {
	body& a = bodies[c.a];
	body& b = bodies[c.b];

	Vector2 d = {b.centerOfMass.x - a.centerOfMass.x,b.centerOfMass.y - a.centerOfMass.y };
	float dist = length(d);
	float tension = dist / c.length;
	c.color = { static_cast<unsigned char>(255 * tension),0,static_cast<unsigned char>(255 * (1 - tension)),255 };
	float sum = a.invMass + b.invMass;
	if (dist <= c.length || sum==0) return;
	Vector2 n = {d.x / dist,d.y/dist};

	a.centerOfMass.x += n.x * (dist - c.length) * a.invMass / sum;
	a.centerOfMass.y += n.y * (dist - c.length) * a.invMass / sum;
	b.centerOfMass.x -= n.x * (dist - c.length) * b.invMass / sum;
	b.centerOfMass.y -= n.y * (dist - c.length) * b.invMass / sum;
	
}
