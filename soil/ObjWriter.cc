#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace
{
// Keep the Python exporter's decimal precision, regardless of the C locale.
bool coordinates(std::FILE *file, const char *tag, std::size_t count,
                 const double *data, int width, int precision)
{
  // Even three DBL_MAX values in fixed notation fit on one line.
  char line[1024];
  const std::size_t prefix = std::strlen(tag);
  std::memcpy(line, tag, prefix);
  for (std::size_t row = 0; row < count; ++row)
  {
    char *p = line + prefix;
    for (int j = 0; j < width; ++j)
    {
      *p++ = ' ';
      const auto result = std::to_chars(p, line + sizeof(line) - 1, *data++,
                                        std::chars_format::fixed, precision);
      if (result.ec != std::errc{}) return false;
      p = result.ptr;
    }
    *p++ = '\n';
    if (std::fwrite(line, 1, p - line, file) != std::size_t(p - line)) return false;
  }
  return true;
}

bool triangles(std::FILE *file, std::size_t count, const std::int32_t *faces)
{
  // Vertex, UV and normal tables are aligned. Each field has at most ten digits.
  char line[128] = {'f'};
  for (std::size_t row = 0; row < count; ++row)
  {
    char *p = line + 1;
    for (int j = 0; j < 3; ++j)
    {
      *p++ = ' ';
      const char *start = p;
      p = std::to_chars(p, p + 10, std::uint32_t(*faces++) + 1).ptr;
      const auto digits = p - start;
      for (int k = 0; k < 2; ++k)
      {
        *p++ = '/';
        std::memcpy(p, start, digits);
        p += digits;
      }
    }
    *p++ = '\n';
    if (std::fwrite(line, 1, p - line, file) != std::size_t(p - line)) return false;
  }
  return true;
}
}

extern "C" int lunar_write_obj_v1(const char *path, int material, std::size_t count,
                               const double *vertices, const double *uv, const double *normals,
                               std::size_t faceCount, const std::int32_t *faces) noexcept
{
  std::FILE *file = std::fopen(path, "wb");
  if (!file) return errno ? errno : EIO;
  const bool ok =
      (!material || std::fputs("mtllib lunar.mtl\nusemtl ground\n", file) >= 0) &&
      std::fputs("o lunar_surface\n", file) >= 0 &&
      coordinates(file, "v", count, vertices, 3, 9) &&
      coordinates(file, "vt", count, uv, 2, 8) &&
      coordinates(file, "vn", count, normals, 3, 7) &&
      triangles(file, faceCount, faces);
  const int error = ok ? 0 : (errno ? errno : EIO);
  if (std::fclose(file) != 0 && !error) return errno ? errno : EIO;
  return error;
}
