// The obstacle course of the browser simulations (BBDroids Arduino/BB8Droid/sim/course.js), ported 1:1:
//  - start at the origin facing +x; z to the right
//  - slalom: 5 cones, 1.5 m apart, from x = 3 m
//  - ramps: up 2 m, plateau 1 m, down 2 m at 5 / 10 / 12.5 / 15 % slope, 1.5 m flat in between, from x = 12 m
//  - seesaw: 3 m plank, 10 % when resting on one end, tips under the droid's weight (one-way coupling)
// heightAt / gradientAt give the surface; the physics uses the gradient at the droid's contact point.
#pragma once

#include "Terrain.h"
#include <vector>

namespace simcore {

class Course: public Terrain {
public:
    struct Cone { double x, z, r, h; bool hit; };
    struct Ramp { double x0, L, P, rise, slope; };
    struct Seesaw { double xp, L, slope, aMax, hp, a, w, mPlank, damping; };

    Course();
    double heightAt(double x, double z) const;
    //! Rise per run in x and z, limited to +-50 % so falling off an edge stays bounded
    void gradientAt(double x, double z, double& gx, double& gz) const override;
    //! Seesaw dynamics: the droid's contact point and mass
    void update(double dt, double x, double z, double mass);
    //! Marks cones the droid touches (radius r around its contact point); returns how many were newly hit
    int checkCones(double x, double z, double r);
    void reset();
    int conesHit() const;

    std::vector<Cone> cones;
    std::vector<Ramp> ramps;
    Seesaw seesaw;
    double W = 3.2, bevel = 0.4, soft = 0.15, length = 0;   // width, side bevel, edge rounding (m)

private:
    double rampRaw(const Ramp& r, double u) const;
    double rampH(const Ramp& r, double u) const;
    double across(double z) const;
    bool onPlank(double x, double z) const;
    double plankH(double x) const;
};

} // namespace simcore
