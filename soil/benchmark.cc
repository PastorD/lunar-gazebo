// Cost of the contact kernel alone. The six wheels traverse two tracks.
// Kinematics are prescribed, so the resulting loads are not an equilibrium.
#include "Soil.hh"

#include <chrono>
#include <iostream>

int main()
{
  using namespace lunar;
  constexpr int steps = 2000;
  constexpr double dt = .001;
  const Raster flat{2, 2, -10, -10, 20, {0, 0, 0, 0}};
  for (auto cell : {0., .04, .02, .01})
  {
    Soil s;
    if (cell) s.cell = cell;
    const auto mode = cell ? Mode::SCM : Mode::BekkerWong;
    Contact contact(s);
    double checksum = 0;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 1; i <= steps; ++i)
    {
      for (int j = 0; j < 6; ++j)
      {
        Wheel w{};
        w.center = {1.05*(1-j/2)+.5*i*dt, j%2 ? .89 : -.89, w.radius-.01};
        w.velocity.x = .5;
        w.omega.y = .6/w.radius;
        checksum += contact.step(mode, flat, w, j+1, i, dt).force.z;
      }
    }
    const auto elapsed = std::chrono::steady_clock::now()-start;
    const auto us = std::chrono::duration<double, std::micro>(elapsed).count();
    std::cout << (cell ? "SCM" : "Bekker-Wong") << " cell=" << cell
              << " us/six wheels=" << us/steps << " checksum=" << checksum << '\n';
  }
}
