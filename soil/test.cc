#include "Soil.hh"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace lunar;
namespace fs = std::filesystem;

void check(bool valid, const char *test)
{
  if (!valid) throw std::runtime_error(test);
}

int main()
{
  // Exercise the file boundary used by the Python terrain exporter.
  const std::string file = "soil_grid_test.bin";
  const float h[] = {-1, 0, 0, 1};
  {
    std::ofstream f(file, std::ios::binary);
    f << "2 2 -1 -1 2\n";
    f.write(reinterpret_cast<const char *>(h), sizeof(h));
  }
  auto grid = Raster::load(file);
  auto g = grid.sample(0.5, 0.25);
  check(g && g->height == 0.375 && g->normal.x < 0 && g->normal.y < 0, "bilinear DEM");
  check(grid.sample(1., 1.)->height == 1 && !grid.sample(-1.1, 0.), "DEM extent");
  fs::resize_file(file, fs::file_size(file) - 1);
  bool rejected = false;
  try { Raster::load(file); } catch (const std::runtime_error &) { rejected = true; }
  fs::remove(file);
  check(rejected, "truncated DEM");

  const Raster flat{2, 2, -2, -2, 4, {0, 0, 0, 0}};
  const Raster ramp{2, 2, -2, -2, 4, {-0.2, 0.2, -0.2, 0.2}};
  Wheel wheel{};
  // Use 17 complete SCM columns centered on y = 0 for the analytic check.
  wheel.width = .34;
  wheel.center.z = wheel.radius - .01;
  Soil s;
  Contact model(s);
  for (auto mode : {Mode::BekkerWong, Mode::SCM})
  {
    auto solve = [&](Wheel w, const Raster &surface) {
      model.reset();
      return model.step(mode, surface, w, 42, 1, .01);
    };
    Wheel airborne = wheel;
    airborne.center.z += .2;
    check(solve(airborne, flat).samples == 0, "airborne");
    airborne.center.x = -3;
    check(solve(airborne, flat).outside, "no contact outside DEM");
    const auto atRest = solve(wheel, flat);
    check(std::abs(atRest.force.x) < 1e-8 && std::abs(atRest.force.y) < 1e-8,
          "no spurious traction");
    check(std::abs(atRest.sinkage - .01) < 1e-9, "wheel intrusion");
    const double r = wheel.radius, a = std::acos(wheel.center.z/r);
    const double load = (s.kc+s.kphi*wheel.width)*r*r*(a-std::sin(2*a)/2);
    check(std::abs(atRest.force.z/load-1.) < (mode == Mode::SCM ? .04 : .002),
          "analytical load n=1");
    const auto incline = solve(wheel, ramp);
    check(incline.force.z > 0 && std::abs(incline.force.x/incline.force.z + .1) < 1e-6,
          "normal follows terrain gradient");
    Wheel drive = wheel;
    drive.omega.y = 1.;
    auto forward = solve(drive, flat);
    check(forward.force.x > 0 && forward.torque.y < 0, "shear and wheel reaction");
    drive.omega.y = -1.;
    auto reverse = solve(drive, flat);
    check(std::abs(forward.force.x + reverse.force.x) < 1e-6, "reverse symmetry");
    drive.omega = {-1., 0, 0};
    drive.axis = {-1., 0, 0};
    auto turn = solve(drive, flat);
    check(std::abs(turn.force.y - forward.force.x) < 1e-6, "steering yaw invariance");
    drive = wheel;
    drive.velocity.y = .3;
    check(solve(drive, flat).force.y < 0, "side-slip resistance");
    drive.velocity = {.4, 0., 0.};
    check(solve(drive, flat).force.x < 0, "locked-wheel braking");
    std::cout << (mode == Mode::SCM ? "SCM" : "Bekker-Wong")
              << " static " << atRest.force.z << " N, exact " << load << " N\n";
  }

  model.reset();
  auto run = [&](Wheel w, int tick, int id = 1) {
    return model.step(Mode::SCM, flat, w, id, tick, .001);
  };
  wheel.omega.y = 1;
  const auto initial = run(wheel, 1);
  const auto loaded = run(wheel, 2);
  check(loaded.force.x > initial.force.x, "shear history");
  const auto rut = model.depth(0, 0);
  check(std::abs(rut - .01*(1 - (s.kc/wheel.width+s.kphi)/s.elastic)) < 1e-9,
        "elastic/plastic split");
  wheel.omega.y = 0;
  wheel.center.z += .1;
  run(wheel, 3);
  wheel.center.z = wheel.radius - rut/2;
  check(!run(wheel, 4, 2).samples && model.depth(0, 0) == rut,
        "subsequent wheel sees previous rut");
  wheel.center.z = wheel.radius - .01;
  const auto reloaded = run(wheel, 5, 2);
  check(std::abs(reloaded.force.z - initial.force.z) < 1e-6
        && std::abs(reloaded.force.x) < 1e-6, "reloading at old maximum, no stale shear");
  model.writeTracks("soil_track_test.csv");
  check(fs::file_size("soil_track_test.csv") > 30, "track snapshot");
  fs::remove("soil_track_test.csv");
  model.reset();
  check(model.depth(0, 0) == 0, "reset");
}
