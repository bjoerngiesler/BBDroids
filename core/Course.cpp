#include "Course.h"
#include <algorithm>
#include <cmath>

namespace simcore {

static const double G = 9.81;

Course::Course() {
    for(int i = 0; i < 5; i++) cones.push_back({3 + 1.5 * i, 0, 0.12, 0.45, false});
    double x = 12;
    for(double slope: {5.0, 10.0, 12.5, 15.0}) {
        double L = 2, P = 1, rise = L * slope / 100;
        ramps.push_back({x, L, P, rise, slope});
        x += 2 * L + P + 1.5;
    }
    double aMax = atan(0.10), plankL = 3;
    seesaw = {x + plankL / 2, plankL, 10, aMax, plankL / 2 * tan(aMax), aMax, 0, 6, 25};   // a > 0: the +x end is up
    length = seesaw.xp + plankL / 2 + 2;
}

// ramp profile along x (piecewise linear), rounded at the kinks by averaging over +-soft
double Course::rampRaw(const Ramp& r, double u) const {
    return u <= 0 ? 0 : u < r.L ? r.rise * u / r.L : u < r.L + r.P ? r.rise : u < 2 * r.L + r.P ? r.rise * (1 - (u - r.L - r.P) / r.L) : 0;
}
double Course::rampH(const Ramp& r, double u) const {
    double s = 0;
    for(int k = -2; k <= 2; k++) s += rampRaw(r, u + k * soft / 2);
    return s / 5;
}
// width profile: 1 inside, linear bevel to 0 at the sides
double Course::across(double z) const {
    double d = fabs(z) - W / 2;
    return d <= 0 ? 1 : d >= bevel ? 0 : 1 - d / bevel;
}
bool Course::onPlank(double x, double z) const { return fabs(x - seesaw.xp) <= seesaw.L / 2 && fabs(z) <= W / 2; }
double Course::plankH(double x) const { return seesaw.hp + (x - seesaw.xp) * tan(seesaw.a); }

double Course::heightAt(double x, double z) const {
    double h = 0, w = across(z);
    if(w > 0)
        for(const Ramp& r: ramps) {
            double u = x - r.x0;
            if(u > -soft && u < 2 * r.L + r.P + soft) h = std::max(h, w * rampH(r, u));
        }
    if(onPlank(x, z)) h = std::max(h, plankH(x));
    return h;
}

void Course::gradientAt(double x, double z, double& gx, double& gz) const {
    const double e = 0.02, lim = 0.5;
    gx = std::max(-lim, std::min(lim, (heightAt(x + e, z) - heightAt(x - e, z)) / (2 * e)));
    gz = std::max(-lim, std::min(lim, (heightAt(x, z + e) - heightAt(x, z - e)) / (2 * e)));
}

void Course::update(double dt, double x, double z, double mass) {
    Seesaw& s = seesaw;
    double tau = 0, I = s.mPlank * s.L * s.L / 12;
    if(onPlank(x, z)) { double d = x - s.xp; tau += -mass * G * d * cos(s.a); I += mass * d * d; }
    int n = std::max(1, (int)ceil(dt / 0.002));
    double h = dt / n;
    for(int i = 0; i < n; i++) {
        s.w += (tau - s.damping * s.w) / I * h;
        s.a += s.w * h;
        if(s.a > s.aMax) { s.a = s.aMax; if(s.w > 0) s.w = 0; }
        if(s.a < -s.aMax) { s.a = -s.aMax; if(s.w < 0) s.w = 0; }
    }
}

int Course::checkCones(double x, double z, double r) {
    int n = 0;
    for(Cone& c: cones) if(!c.hit && hypot(x - c.x, z - c.z) < r + c.r) { c.hit = true; n++; }
    return n;
}

void Course::reset() {
    for(Cone& c: cones) c.hit = false;
    seesaw.a = seesaw.aMax;
    seesaw.w = 0;
}

int Course::conesHit() const {
    int n = 0;
    for(const Cone& c: cones) if(c.hit) n++;
    return n;
}

} // namespace simcore
