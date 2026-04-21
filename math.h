#ifndef MATH_H
#define MATH_H

#include <cmath>
#include <vector>

struct Vec {
    double x, y;
    Vec(double _x = 0, double _y = 0) : x(_x), y(_y) {}
    Vec operator+(const Vec& v) const { return Vec(x + v.x, y + v.y); }
    Vec operator-(const Vec& v) const { return Vec(x - v.x, y - v.y); }
    Vec operator*(double k) const { return Vec(x * k, y * k); }
    double dot(const Vec& v) const { return x * v.x + y * v.y; }
    double cross(const Vec& v) const { return x * v.y - y * v.x; }
    double norm() const { return std::sqrt(x * x + y * y); }
};

#endif
