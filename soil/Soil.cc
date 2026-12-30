#include "Soil.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <utility>

namespace lunar
{
namespace
{
constexpr double radians = 0.017453292519943295;
void requireBinaryLayout()
{
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
  const std::uint16_t one = 1;
  if (*reinterpret_cast<const unsigned char *>(&one) != 1)
    throw std::runtime_error("soil files require a little-endian host");
}

bool finite(Vec v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::uint64_t key(int ix, int iy)
{
  return (std::uint64_t(std::uint32_t(ix)) << 32) | std::uint32_t(iy);
}

// Intersect a world vertical line with *both* the infinite cylinder and
// the interval between its end caps. Return the lowest point on the tire.
std::optional<double> bottom(double x, double y, const Wheel &w)
{
  const auto a = w.axis;
  const double u = a.x*x + a.y*y;
  const double A = a.x*a.x + a.y*a.y;
  const double B = -a.z*u;
  const double C = x*x + y*y - u*u - w.radius*w.radius;
  double lo = -std::numeric_limits<double>::infinity(), hi = -lo;
  if (A > 1e-14)
  {
    const double d = B*B - A*C;
    if (d < 0) return {};
    lo = (-B - std::sqrt(d))/A;
    hi = (-B + std::sqrt(d))/A;
  }
  else if (C > 0) return {};
  if (std::abs(a.z) > 1e-12)
  {
    const double mid = -u/a.z;
    const double span = w.width/(2*std::abs(a.z));
    lo = std::max(lo, mid - span);
    hi = std::min(hi, mid + span);
  }
  else if (std::abs(u) > w.width/2) return {};
  if (lo > hi) return {};
  return lo;
}
}

double Vec::length() const { return std::sqrt(dot(*this)); }
Vec Vec::unit() const
{
  const double d = length();
  if (!(d > 1e-12 && std::isfinite(d))) throw std::invalid_argument("invalid direction");
  return *this * (1/d);
}

Raster Raster::load(const std::string &filename)
{
  requireBinaryLayout();
  std::ifstream f(filename, std::ios::binary);
  Raster grid{};
  if (!(f >> grid.nx >> grid.ny >> grid.x0 >> grid.y0 >> grid.spacing)
      || f.get() != '\n' || grid.nx < 2 || grid.ny < 2 || grid.spacing <= 0
      || !finite({grid.x0, grid.y0, grid.spacing}))
    throw std::runtime_error("invalid soil raster header: " + filename);
  const std::uint64_t n = std::uint64_t(grid.nx)*grid.ny;
  const auto start = f.tellg();
  f.seekg(0, std::ios::end);
  if (n > (1u << 28) || f.tellg() - start != std::streamoff(n*sizeof(float)))
    throw std::runtime_error("invalid soil raster size: " + filename);
  f.seekg(start);
  grid.z.resize(n);
  if (!f.read(reinterpret_cast<char *>(grid.z.data()), n*sizeof(float))
      || !std::all_of(grid.z.begin(), grid.z.end(), [](float v){return std::isfinite(v);}))
    throw std::runtime_error("invalid soil raster samples: " + filename);
  return grid;
}

std::optional<Ground> Raster::sample(double x, double y) const
{
  const double u = (x - x0)/spacing, v = (y - y0)/spacing;
  if (!(u >= 0 && u <= nx - 1 && v >= 0 && v <= ny - 1)) return {};
  const int ix = std::min(int(u), nx - 2), iy = std::min(int(v), ny - 2);
  const int i = iy*nx + ix;
  const double a = u - ix, b = v - iy;
  const double h00 = z[i], h01 = z[i+nx], h10 = z[i+1], h11 = z[i+nx+1];
  const double h0 = h00*(1-a) + h10*a, h1 = h01*(1-a) + h11*a;
  const double dx = (h10-h00)*(1-b) + (h11-h01)*b;
  return Ground{h0*(1-b) + h1*b, Vec{-dx, h0-h1, spacing}.unit()};
}

void Soil::validate() const
{
  for (auto v : {kc, kphi, n, cohesion, phiDeg, K, damping, elastic, cell,
                 peak0, peak1, exitRatio})
    if (!std::isfinite(v) || v < 0) throw std::invalid_argument("invalid soil parameter");
  if (kphi+kc <= 0 || n <= 0 || phiDeg >= 90 || K <= 0 || elastic <= 0
      || cell <= 0 || peak0 + peak1 >= 1 || exitRatio > 1 || steps < 2)
    throw std::invalid_argument("soil parameter out of range");
}

void Reaction::add(Vec arm, Vec f)
{
  force = force + f;
  torque = torque + arm.cross(f);
  ++samples;
}

Contact::Contact(Soil s) : soil(s), tanPhi(std::tan(s.phiDeg*radians))
{
  soil.validate();
}

Vec Contact::shear(Vec j, double p) const
{
  const double d = j.length();
  if (d < 1e-14 || p <= 0) return {};
  const double tau = (soil.cohesion + p*tanPhi)*(-std::expm1(-d/soil.K));
  return j * (tau/d);
}

Reaction Contact::step(Mode mode, const Raster &terrain, const Wheel &wheel,
                       std::uint64_t id, std::uint64_t tick, double dt)
{
  Wheel w = wheel;
  if (!finite(w.center) || !finite(w.velocity) || !finite(w.omega)
      || !finite({dt, w.width, w.radius}) || dt <= 0 || w.width <= 0 || w.radius <= 0)
    throw std::invalid_argument("invalid wheel or timestep");
  w.axis = w.axis.unit();
  auto ground = terrain.sample(w.center.x, w.center.y);
  if (!ground)
  {
    Reaction off;
    off.outside = true;
    return off;
  }
  if (mode == Mode::BekkerWong) return bekkerWong(*ground, w);
  return scm(terrain, w, id, tick, dt);
}

Reaction Contact::bekkerWong(const Ground &ground, const Wheel &w) const
{
  Reaction out;
  const Vec n = ground.normal;
  const double r = w.radius;
  out.sinkage = std::max(0., r - (w.center.z - ground.height)*n.z);
  if (out.sinkage <= 0 || w.axis.cross(n).length() < 1e-6) return out;
  Vec t = w.axis.cross(n).unit();
  // Mirror the arc for reverse travel. Regularize Wong's slip ratio near
  // rest and recover symmetric static support with no spurious fore-aft force.
  const double speed = w.velocity.dot(t), rim = r*w.axis.dot(w.omega);
  const double dir = std::copysign(1., std::abs(speed) > 1e-4 ? speed : rim);
  t = t*dir;
  const Vec lateral = n.cross(t);
  constexpr double creep = 0.05;
  const double maxSpeed = std::max(std::abs(speed), std::abs(rim));
  const double ref = std::max(maxSpeed, creep);
  const double moving = std::tanh(maxSpeed/creep);
  const double slip = std::clamp(dir*(rim-speed)/ref, -1., 1.);
  const double entry = std::acos(std::max(0., 1-out.sinkage/r));
  const double exit = -entry*(1-moving*(1-soil.exitRatio));
  const double peak = moving*entry*std::clamp(soil.peak0+soil.peak1*slip, .01, .99);
  const double da = (entry-exit)/soil.steps;
  const double k = soil.kc/w.width+soil.kphi;
  for (int i = 0; i < soil.steps; ++i)
  {
    const double a = exit+(i+.5)*da;
    const double mapped = a >= peak ? a : entry-(a-exit)*(entry-peak)/(peak-exit);
    const double depth = r*std::max(0., std::cos(mapped)-std::cos(entry));
    const double pressure = std::max(0., k*std::pow(depth, soil.n)
                                      - soil.damping*w.velocity.dot(n));
    const Vec radial = n*std::cos(a) - t*std::sin(a);
    const Vec along = t*std::cos(a) + n*std::sin(a);
    const double time = (entry-a)*r/ref;
    // Signed Janosi-Hanamoto displacement along the contact arc, with
    // side slip using the same residence time and a common shear bound.
    const double j = dir*(rim*time - speed*r*(std::sin(entry)-std::sin(a))/ref);
    const Vec displacement = along*j - lateral*(w.velocity.dot(lateral)*time);
    out.add(radial*(-r), (radial*pressure + shear(displacement, pressure))*(w.width*r*da));
  }
  return out;
}

Reaction Contact::scm(const Raster &grid, const Wheel &w, std::uint64_t id,
                      std::uint64_t tick, double dt)
{
  Reaction out;
  const double d = soil.cell;
  const auto extent = [&](double a) {
    return w.radius*std::sqrt(std::max(0., 1-a*a)) + std::abs(a)*w.width/2;
  };
  const double dx = extent(w.axis.x), dy = extent(w.axis.y);
  if ((std::abs(w.center.x)+dx)/d >= 2.14e9 || (std::abs(w.center.y)+dy)/d >= 2.14e9)
    throw std::out_of_range("SCM cell index exceeds int32 range");
  const int xmin = int(std::ceil((w.center.x-dx)/d)), xmax = int(std::floor((w.center.x+dx)/d));
  const int ymin = int(std::ceil((w.center.y-dy)/d)), ymax = int(std::floor((w.center.y+dy)/d));
  const double k = soil.kc/w.width + soil.kphi;
  // Spinning a smooth cylinder does not compress the terrain any faster.
  const Vec tilt = w.omega - w.axis*w.axis.dot(w.omega);
  for (int iy = ymin; iy <= ymax; ++iy)
  {
    for (int ix = xmin; ix <= xmax; ++ix)
    {
      const double x = ix*d, y = iy*d;
      Vec arm{x-w.center.x, y-w.center.y, 0};
      auto z = bottom(arm.x, arm.y, w);
      if (!z) continue;
      arm.z = *z;
      auto g = grid.sample(x, y);
      if (!g) {out.outside = true; continue;}
      const Vec n = g->normal;
      const double depth = (g->height - w.center.z - arm.z)*n.z;
      if (depth <= 0) continue;
      Cell &c = cells.try_emplace(key(ix, iy), Cell{ix, iy}).first->second;
      const double old = c.plastic*n.z;
      if (depth <= old) continue;
      // Elastic unloading / reloading line limited by the Bekker envelope.
      const double trial = soil.elastic*(depth-old);
      const double p = std::min(trial, k*std::pow(depth, soil.n));
      const double rate = -(w.velocity + tilt.cross(arm)).dot(n);
      const double pressure = p + soil.damping*rate;
      // The cylinder can still intersect a column during rapid unloading
      // even though the unilateral reaction has fallen to zero.
      if (pressure <= 0) continue;
      if (p < trial)
      {
        const double plastic = (depth-p/soil.elastic)/n.z;
        if (float(plastic) > float(c.plastic)) dirty = true;
        c.plastic = std::max(c.plastic, plastic);
      }
      out.sinkage = std::max(out.sinkage, depth);

      if (c.tick+1 != tick || c.wheel != id) c.displacement = {};
      c.tick = tick;
      c.wheel = id;
      c.displacement = c.displacement - (w.velocity+w.omega.cross(arm))*dt;
      c.displacement = c.displacement - n*c.displacement.dot(n);
      const double length = c.displacement.length();
      if (length > 5*soil.K) c.displacement = c.displacement*(5*soil.K/length);
      out.add(arm, (n*pressure+shear(c.displacement, pressure))*(d*d/n.z));
    }
  }
  return out;
}

double Contact::depth(int ix, int iy) const
{
  const auto it = cells.find(key(ix, iy));
  return it == cells.end() ? 0 : it->second.plastic;
}

bool Contact::writeDeformation(const std::string &path, double simTime)
{
  if (!dirty) return false;
  requireBinaryLayout();
  // LSCM0001: float64 pitch and time, then packed (ix, iy, depth) rows.
  // The world indices remain fixed across rolling contact raster updates.
  struct Sample { std::int32_t ix, iy; float depth; };
  static_assert(sizeof(Sample) == 12);
  const auto temp = path + ".tmp";
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(temp, std::ios::binary);
  out.write("LSCM0001", 8);
  out.write(reinterpret_cast<const char *>(&soil.cell), sizeof(double));
  out.write(reinterpret_cast<const char *>(&simTime), sizeof(double));
  std::array<Sample, 1024> buffer;
  std::size_t count = 0;
  for (const auto &entry : cells)
  {
    const auto &c = entry.second;
    if (c.plastic <= 0) continue;
    buffer[count++] = {c.ix, c.iy, float(c.plastic)};
    if (count == buffer.size())
    {
      out.write(reinterpret_cast<const char *>(buffer.data()), count*sizeof(Sample));
      count = 0;
    }
  }
  out.write(reinterpret_cast<const char *>(buffer.data()), count*sizeof(Sample));
  out.close();
  std::filesystem::rename(temp, path);
  dirty = false;
  return true;
}

void Contact::writeTracks(const std::string &path) const
{
  const auto temp = path + ".tmp";
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(temp);
  out << "x,y,depth\n" << std::setprecision(12);
  for (const auto &entry : cells)
  {
    const auto &c = entry.second;
    if (c.plastic > 0) out << c.ix*soil.cell << ',' << c.iy*soil.cell << ',' << c.plastic << '\n';
  }
  out.close();
  std::filesystem::rename(temp, path);
}
}
