// Controlled wheel motion for a reproducible SCM render and contact test.
// The axle height is prescribed to isolate unloading from suspension motion.
#include "Soil.hh"

#include <algorithm>
#include <iostream>
#include <stdexcept>

using namespace lunar;

int main(int argc, char **argv)
{
  if (argc != 2)
  {
    std::cerr << "usage: track_fixture OUTPUT.bin\n";
    return 2;
  }
  constexpr double offset = .89, radius = 1.20;
  Raster terrain{501, 301, -5, -3, .02, {}};
  for (int j = 0; j < terrain.ny; ++j)
    for (int i = 0; i < terrain.nx; ++i)
    {
      const double x = terrain.x0 + terrain.spacing*i;
      const double y = terrain.y0 + terrain.spacing*j - offset;
      const double bowl = std::max(0., 1 - (x*x + y*y)/(radius*radius));
      terrain.z.push_back(float(-.30*bowl*bowl));
    }

  Contact contact;
  Wheel wheel;
  wheel.center.z = wheel.radius - .015;
  wheel.velocity.x = 1;
  wheel.omega.y = wheel.velocity.x/wheel.radius;
  for (int i = 0; i <= 800; ++i)
  {
    wheel.center.x = (i - 400)*.01;
    wheel.center.y = offset;
    const auto left = contact.step(Mode::SCM, terrain, wheel, 1, i+1, .01);
    wheel.center.y = -offset;
    const auto right = contact.step(Mode::SCM, terrain, wheel, 2, i+1, .01);
    if (i == 200 || i == 400 || i == 600)
      std::cout << "x = " << wheel.center.x << " m, left " << left.force.z
                << " N, right " << right.force.z << " N\n";
    if (left.outside || right.outside || right.force.z <= 0 ||
        (i == 400 && (left.samples || left.force.z != 0)) ||
        ((i == 200 || i == 600) && left.force.z <= 0))
      throw std::runtime_error("unexpected axle support over crater");
  }

  // Check all 16 columns of both treads through the central 1.6 m.
  for (int ix = -40; ix <= 40; ++ix)
    for (int iy = 37; iy <= 52; ++iy)
      if (contact.depth(ix, iy) != 0 || contact.depth(ix, -iy) <= 0)
        throw std::runtime_error("wrong track across crater");
  if (contact.depth(-100, 44) <= 0 || contact.depth(100, 44) <= 0)
    throw std::runtime_error("missing left track before or after crater");
  std::cout << "Central rut depths, left " << 1000*contact.depth(0, 44)
            << " mm, right " << 1000*contact.depth(0, -44) << " mm\n";
  contact.writeDeformation(argv[1], 8.);
}
