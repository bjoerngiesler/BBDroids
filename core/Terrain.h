// Terrain: the ground under a simulated droid, as its physics sees it -- the slope at the contact point.
// Shared by the droid simulations (plugins) and the obstacle course (Course). World frame of the simulations:
// x forward at the start, z to the right, heights up.
#pragma once

namespace simcore {

struct Terrain {
    virtual ~Terrain() {}
    //! Rise per run in x and z at the point (x, z)
    virtual void gradientAt(double x, double z, double& gx, double& gz) const = 0;
};

} // namespace simcore
