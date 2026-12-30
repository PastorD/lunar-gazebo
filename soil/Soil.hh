#pragma once

// SI units. All vectors are expressed in the Gazebo world frame.
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace lunar
{
struct Vec
{
  double x{}, y{}, z{};
  Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
  Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
  Vec operator*(double s) const { return {x * s, y * s, z * s}; }
  double dot(Vec b) const { return x * b.x + y * b.y + z * b.z; }
  Vec cross(Vec b) const
  {
    return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x};
  }
  double length() const;
  Vec unit() const;
};

struct Ground
{
  double height;
  Vec normal;
};

struct Raster
{
  int nx, ny;
  double x0, y0, spacing;
  std::vector<float> z;  // lower left origin, x increases fastest
  static Raster load(const std::string &filename);
  std::optional<Ground> sample(double x, double y) const;
};

enum class Mode { BekkerWong, SCM };

struct Soil
{
  // Lunar Sourcebook Table 9.14, with Carrier's K = 1.78 cm.
  double kc{1400}, kphi{820000}, n{1}, cohesion{170}, phiDeg{35}, K{0.0178};
  // Engineering assumptions, not part of the Apollo trafficability data.
  double damping{35000}, elastic{4000000}, cell{0.02};
  double peak0{0.4}, peak1{0.2}, exitRatio{0.1};
  int steps{24};
  void validate() const;
};

struct Wheel
{
  Vec center;
  Vec axis{0, 1, 0}, velocity{}, omega{};
  double radius{0.26}, width{0.32};
};

struct Reaction
{
  Vec force{}, torque{};  // moment about wheel center
  double sinkage{};       // maximum normal intrusion below undeformed terrain
  int samples{};
  bool outside{};         // missing terrain under all or part of wheel
  void add(Vec arm, Vec f);
};

class Contact
{
public:
  explicit Contact(Soil soil = {});
  // tick must increment once per physics step. Share one Contact instance
  // among wheels to preserve tracks across successive passes.
  Reaction step(Mode mode, const Raster &terrain, const Wheel &wheel,
                std::uint64_t id, std::uint64_t tick, double dt);
  void reset() { cells.clear(); dirty = true; }
  void writeTracks(const std::string &path) const;
  // Atomically publish permanent vertical depths, including an empty field
  // after reset. Return false when the last published field is still current.
  bool writeDeformation(const std::string &path, double simTime);
  double depth(int ix, int iy) const;

private:
  struct Cell
  {
    int ix{}, iy{};
    double plastic{};  // positive vertical depression after unloading
    Vec displacement{};
    std::uint64_t tick{}, wheel{};
  };
  Soil soil;
  double tanPhi;
  std::unordered_map<std::uint64_t, Cell> cells;
  bool dirty{true};
  Vec shear(Vec displacement, double pressure) const;
  Reaction bekkerWong(const Ground &ground, const Wheel &wheel) const;
  Reaction scm(const Raster &, const Wheel &, std::uint64_t id,
               std::uint64_t tick, double dt);
};
}
