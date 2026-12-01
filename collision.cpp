#include "collision.h"
#include <cmath>
#include <algorithm>
#include <limits>
#include "math.h"

bool AABB(const body& a, const body& b) {
	Vector2 aIntervalX = { std::numeric_limits<float>::max(),-std::numeric_limits<float>::max() };
	Vector2 aIntervalY = { std::numeric_limits<float>::max(),-std::numeric_limits<float>::max() };
	Vector2 bIntervalX = { std::numeric_limits<float>::max() ,-std::numeric_limits<float>::max() };
	Vector2 bIntervalY = { std::numeric_limits<float>::max() ,-std::numeric_limits<float>::max() };

	for (const Vector2& point : a.accuratePoints) {
		aIntervalX = { std::min(aIntervalX.x,point.x),std::max(aIntervalX.y,point.x) };
		aIntervalY = { std::min(aIntervalY.x,point.y),std::max(aIntervalY.y,point.y) };
	}
	for (const Vector2& point : b.accuratePoints) {
		bIntervalX = { std::min(bIntervalX.x,point.x),std::max(bIntervalX.y,point.x) };
		bIntervalY = { std::min(bIntervalY.x,point.y),std::max(bIntervalY.y,point.y) };
	}
	return (aIntervalX.x <= bIntervalX.y && aIntervalX.y >= bIntervalX.x && aIntervalY.x <= bIntervalY.y && aIntervalY.y >= bIntervalY.x);

}
void project(const body& b, const Vector2& axis, float& min, float& max) {
	min = std::numeric_limits<float>::max();
	max = -std::numeric_limits<float>::max();
	for (const Vector2& point : b.accuratePoints) {
		float product = dotProduct(point, axis);
		min = std::min(min, product);
		max = std::max(max, product);
	}
}


bool testAxes(const body& a, const body& B, collisionInfo& info) {
	size_t n = a.accuratePoints.size();
	for (size_t i = 0; i < n; i++) {
		Vector2 axis = normalizeVector(edgeVector(a.accuratePoints[i], a.accuratePoints[(i + 1) % n]));
		float minA, maxA, minB, maxB;
		project(a, axis, minA, maxA);
		project(B, axis, minB, maxB);
		float overlap = std::min(maxA, maxB) - std::max(minA, minB);
		if (overlap < 0.0f) {
			return false;
		}
		if (overlap < info.depth) {
			info.depth = overlap;
			info.normal = axis;
		}
	}
	return true;
}
Vector2 getSupport(const body& s, const Vector2& dir) {
	float best = -std::numeric_limits<float>::max();
	Vector2 out = s.accuratePoints[0];
	for (const auto& p : s.accuratePoints) {
		float d = dotProduct(p, dir);
		if (d > best) { best = d; out = p; }
	}
	return out;
}
bool pointInShape(const Vector2& p, const std::vector<Vector2>& points) {
	for (size_t i = 0; i < points.size(); i++) {
		const Vector2& v0 = points[i];
		const Vector2& v1 = points[(i + 1) % points.size()];
		if (perpDot({ v1.x - v0.x, v1.y - v0.y }, { p.x - v0.x, p.y - v0.y }) < 0.0f) {
			return false;
		}
	}
	return true;
}
std::vector<Vector2> findContactPoints(const body& a, const body& b, const Vector2& normal) {
	std::vector<Vector2> pen;
	for (const Vector2& p : a.accuratePoints) {
		if (pointInShape(p, b.accuratePoints)) {
			pen.push_back(p);
		}
	}
	for (const Vector2& p : b.accuratePoints) {
		if (pointInShape(p, a.accuratePoints)) {
			pen.push_back(p);
		}
	}
	if (pen.size() >= 2) {
		Vector2 t = { -normal.y,normal.x };
		size_t i0 = 0;
		size_t i1 = 0;

		float minT = dotProduct(pen[0], t);
		float maxT = minT;
		for (size_t i = 1;i < pen.size();i++) {
			float d = dotProduct(pen[i], t);
			if (d < minT) {
				minT = d;
				i0 = i;
			}
			if (d > maxT) {
				maxT = d;
				i1 = i;
			}
			
		}
		if (i0 == i1) {
			return { pen[0] };
		}
		return { pen[i0],pen[i1] };
	}
	if (pen.size() == 1) {
		return { pen[0] };
	}
	Vector2 pa = getSupport(a, normal);
	Vector2 pb = getSupport(b, { -normal.x, -normal.y });
	return { { (pa.x + pb.x) * 0.5f, (pa.y + pb.y) * 0.5f } };
}


collisionInfo collide(const body& b1, const body& b2) {
	collisionInfo info;
	if (!AABB(b1, b2)) {
		return {};
	}
	if (!testAxes(b1, b2, info) || !testAxes(b2, b1, info)) {
		return {};
	}
	info.hit = true;

	Vector2 d = { b2.centerOfMass.x - b1.centerOfMass.x,
			  b2.centerOfMass.y - b1.centerOfMass.y };
	if (dotProduct(d, info.normal) < 0.0f) {
		info.normal = { -info.normal.x, -info.normal.y };
	}
	std::vector<Vector2> pts = findContactPoints(b1, b2, info.normal);  
		info.contactPoints[0] = pts[0];
	info.contactPoints[1] = (pts.size() > 1) ? pts[1] : pts[0];
	info.contactCount = (int)pts.size();
	return info;
}

