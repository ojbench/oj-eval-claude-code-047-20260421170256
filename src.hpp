#ifndef SRC_HPP
#define SRC_HPP

#include "math.h"
#include <vector>

class Monitor {
public:
    bool get_speeding(int id) const;
    std::vector<int> get_collision(int id) const;
    bool get_warning() const;
    Vec get_pos_cur(int id) const;
    Vec get_v_cur(int id) const;
    double get_r(int id) const;
    bool get_done() const;
    int get_robot_number() const;
    int get_test_id() const;
};

class Controller {
public:
    Vec pos_cur, v_cur, pos_tar;
    double r, v_max;
    int id;
    Monitor* monitor;

    Vec get_v_next() {
        Vec dir = pos_tar - pos_cur;
        double dist = dir.norm();
        if (dist < 1e-6) return Vec(0, 0);
        return dir * (v_max / dist);
    }
};

#endif
