#ifndef SRC_HPP
#define SRC_HPP

#include <vector>
#include <cmath>
#include <algorithm>

class Controller {
public:
    Vec pos_cur, v_cur, pos_tar;
    double r, v_max;
    int id;
    Monitor* monitor;

    Controller(Vec pt, double vm, double _r, int _id, Monitor* m)
        : pos_tar(pt), v_max(vm), r(_r), id(_id), monitor(m) {}

    void set_v_cur(Vec v) { v_cur = v; }
    void set_pos_cur(Vec p) { pos_cur = p; }

    Vec get_v_next();
};

Vec Controller::get_v_next() {
    Vec dir = pos_tar - pos_cur;
    double dist = dir.norm();
    if (dist < 1e-6) return Vec(0, 0);

    double tau = 0.1;
    Vec v_pref = dir * (1.0 / tau);
    if (v_pref.norm() > v_max) {
        v_pref = dir.normalize() * v_max;
    }

    int n = monitor->get_robot_number();

    // Improved Artificial Potential Field with better symmetry breaking
    Vec force(0, 0);
    for (int i = 0; i < n; ++i) {
        if (i == id) continue;
        Vec other_pos = monitor->get_pos_cur(i);
        Vec other_v = monitor->get_v_cur(i);
        double other_r = monitor->get_r(i);

        Vec rel_pos = other_pos - pos_cur;
        double d = rel_pos.norm();
        double combined_r = r + other_r;

        // Safety distance
        double safety = 0.2;

        if (d < combined_r + 2.0) {
            Vec repel_dir = rel_pos * -1.0;
            if (repel_dir.norm() < 1e-9) repel_dir = Vec(1, 0);

            double mag = 0;
            if (d < combined_r + 0.01) {
                mag = 300.0;
            } else {
                mag = 30.0 / std::max(0.01, d - combined_r);
            }

            // Prefer passing to the right
            Vec tangent(rel_pos.y, -rel_pos.x);
            if (tangent.norm() > 1e-9) {
                force = force + repel_dir.normalize() * mag;
                force = force + tangent.normalize() * (mag * 0.8);
            }
        }

        // Anticipatory avoidance
        Vec rel_v = v_cur - other_v;
        double a = rel_v.dot(rel_v);
        double b = -2.0 * rel_pos.dot(rel_v);
        double c = rel_pos.dot(rel_pos) - (combined_r + safety) * (combined_r + safety);

        if (a > 1e-9) {
            double disc = b * b - 4.0 * a * c;
            if (disc > 0) {
                double t = (-b - sqrt(disc)) / (2.0 * a);
                if (t > 0 && t < 1.0) { // Collision within 1 second
                    Vec collision_pos = pos_cur + v_cur * t;
                    Vec other_collision_pos = other_pos + other_v * t;
                    Vec repel = (collision_pos - other_collision_pos).normalize();
                    force = force + repel * (50.0 / (t + 0.1));
                }
            }
        }
    }

    Vec v_next = v_pref + force;
    if (v_next.norm() > v_max) {
        v_next = v_next.normalize() * v_max;
    }

    return v_next;
}

#endif
