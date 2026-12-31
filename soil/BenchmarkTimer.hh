#pragma once

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace lunar
{
// One writer per system. Rows are deltas, timestamped by the last included
// simulation tick. Flush physics timers every 20 ms of simulated time and
// the sparse sensor timings once per frame.
class BenchmarkTimer
{
public:
  using Clock = std::chrono::steady_clock;
  using Seconds = std::chrono::duration<double>;

  explicit BenchmarkTimer(const char *file, double periodSeconds = .02)
      : period(periodSeconds), next(periodSeconds)
  {
    const char *dir = std::getenv("LUNAR_BENCHMARK_DIR");
    if (!dir || !*dir) return;
    const auto path = std::filesystem::path(dir) / file;
    stream.open(path);
    if (!stream) throw std::runtime_error("Cannot open benchmark file " + path.string());
    stream << "time_s,calls,wall_s,contact_calls,contact_s\n" << std::setprecision(12);
  }

  ~BenchmarkTimer() { flush(); }

  bool enabled() const { return stream.is_open(); }

  Clock::time_point start() const
  {
    return enabled() ? Clock::now() : Clock::time_point{};
  }

  void contact(Clock::time_point begin)
  {
    if (!enabled()) return;
    contactWall += Clock::now() - begin;
    ++contactCalls;
  }

  void finish(double time, Clock::time_point begin)
  {
    if (!enabled()) return;
    wall += Clock::now() - begin;
    ++calls;
    stamp = time;
    if (time + 1e-12 >= next)
    {
      flush();
      next = time + period;
    }
  }

private:
  void flush()
  {
    if (!calls) return;
    stream << stamp << ',' << calls << ',' << Seconds(wall).count() << ','
           << contactCalls << ',' << Seconds(contactWall).count() << std::endl;
    calls = contactCalls = 0;
    wall = contactWall = Clock::duration::zero();
  }

  std::ofstream stream;
  Clock::duration wall{}, contactWall{};
  std::uint64_t calls{}, contactCalls{};
  double stamp{}, period, next;
};
}
