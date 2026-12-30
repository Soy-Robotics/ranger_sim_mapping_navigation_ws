// Stream measured XYZRGB returns onto the nearest compatible surface.
// The Python front end owns the temporary directory and the UV allocation.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace {
struct Point {
  float x, y, z;
  std::uint8_t r, g, b, pad;
};
static_assert(sizeof(Point) == 16, "XYZRGBx input needs 16 bytes");

struct Texel {
  float r = 0, g = 0, b = 0, weight = 0;
  void add(const Point &p, float w) {
    // Geometric support is the primary filter. Suppress transient colours
    // after a texel has accrued several reliable observations.
    if (weight >= 4.f) {
      const float dr = p.r - r, dg = p.g - g, db = p.b - b;
      w /= 1.f + (dr*dr + dg*dg + db*db) / (3.f * 52.f * 52.f);
    }
    weight += w;
    const float f = w / weight;
    r += f * (p.r - r);
    g += f * (p.g - g);
    b += f * (p.b - b);
  }
};
static_assert(sizeof(Texel) == 16, "RGBA32F output needs 16 bytes");

struct Face {
  // H = horizontal plane, W = directed wall, C = cylinder.
  // H/W carry x0 y0 x1 y1 z0 z1. C carries cx cy radius 0 z0 z1.
  char kind;
  int left, top, width, height;
  float x0, y0, x1, y1, z0, z1, tolerance;
  float dx, dy, length;

  void read(std::istream &f, int size) {
    if (!(f >> kind >> left >> top >> width >> height >> x0 >> y0
            >> x1 >> y1 >> z0 >> z1 >> tolerance))
      throw std::runtime_error("incomplete surface description");
    if (left < 0 || top < 0 || width < 2 || height < 2 ||
        width > size - left || height > size - top ||
        !(tolerance > 0 && tolerance < 1))
      throw std::runtime_error("invalid UV rectangle or projection tolerance");
    dx = x1 - x0;
    dy = y1 - y0;
    length = std::hypot(dx, dy);
    if (kind == 'W' && length > 0 && z1 > z0) {
      dx /= length;
      dy /= length;
    } else if (!(kind == 'H' && dx > 0 && dy > 0) &&
               !(kind == 'C' && x1 > 0 && z1 > z0)) {
      throw std::runtime_error("invalid surface geometry");
    }
  }

  // Adjacent horizontal tiles never overlap except directly on the seam.
  // For a vertical face, measure distance to the finite segment instead
  // of its infinite plane. This keeps corners and small reveals distinct.
  bool project(const Point &p, float &best, float &u, float &v) const {
    float err;
    if (kind == 'H') {
      err = std::abs(p.z - z0);
      if (err >= best || err > tolerance ||
          p.x < x0 || p.x > x1 || p.y < y0 || p.y > y1) return false;
      u = (p.x - x0) / dx;
      v = (y1 - p.y) / dy;
    } else {
      if (p.z < z0 || p.z > z1) return false;
      const float x = p.x - x0, y = p.y - y0;
      if (kind == 'W') {
        const float q = x*dx + y*dy;
        err = std::abs(x*dy - y*dx) + 2.f * std::max({0.f, -q, q - length});
        if (err >= best || err > tolerance) return false;
        u = q / length;
      } else {
        err = std::abs(std::sqrt(x*x + y*y) - x1);
        if (err >= best || err > tolerance) return false;
        u = std::atan2(y, x) / 6.283185307179586f;
        if (u < 0) u += 1;
      }
      v = (z1 - p.z) / (z1 - z0);
    }
    best = err;
    return true;
  }
};

// A bounded spatial index maps each XY cell to a short list of candidate
// faces. Vertical overlap (e.g. a bench against a wall) is resolved in 3D.
struct Index {
  float xmin, ymin, step;
  int nx, ny;
  std::vector<std::vector<int>> bins;

  Index(const std::vector<Face> &faces, float l, float b, float r, float t)
      : xmin(l), ymin(b) {
    step = std::max({.16f, (r-l)/1400, (t-b)/1400});
    nx = int((r-l)/step) + 1;
    ny = int((t-b)/step) + 1;
    bins.resize(std::size_t(nx) * ny);
    std::size_t entries = 0;
    for (std::size_t i = 0; i < faces.size(); ++i) {
      const Face &f = faces[i];
      const bool cylinder = f.kind == 'C';
      const float pad = f.tolerance + (cylinder ? f.x1 : 0.f);
      const float x = cylinder ? f.x0 : f.x1, y = cylinder ? f.y0 : f.y1;
      const int x0 = std::max(0, int((std::min(f.x0, x)-pad-l)/step));
      const int y0 = std::max(0, int((std::min(f.y0, y)-pad-b)/step));
      const int x1 = std::min(nx-1, int((std::max(f.x0, x)+pad-l)/step));
      const int y1 = std::min(ny-1, int((std::max(f.y0, y)+pad-b)/step));
      for (int row = y0; row <= y1; ++row) {
        for (int col = x0; col <= x1; ++col) {
          if (++entries > 24000000)
            throw std::runtime_error("excessive overlap between surfaces");
          bins[row*nx+col].push_back(static_cast<int>(i));
        }
      }
    }
  }

  const std::vector<int> *lookup(const Point &p) const {
    const float u = (p.x-xmin)/step, v = (p.y-ymin)/step;
    if (!(u >= 0 && u < nx && v >= 0 && v < ny && std::isfinite(p.z)))
      return nullptr;
    return &bins[int(v)*nx + int(u)];
  }
};

void paint() {
  std::ifstream spec("surfaces.txt");
  int size, n;
  float x0, y0, x1, y1;
  if (!(spec >> size >> n >> x0 >> y0 >> x1 >> y1) ||
      size < 256 || size > 8192 || n < 1 || n > 500000 ||
      !(x0 < x1 && y0 < y1))
    throw std::runtime_error("invalid atlas header");
  std::vector<Face> faces(n);
  for (auto &f : faces) f.read(spec, size);
  const Index index(faces, x0, y0, x1, y1);
  std::vector<Texel> pixels(std::size_t(size)*size);
  std::vector<Point> block(1 << 17);
  std::uint64_t input = 0, projected = 0;
  while (std::cin) {
    std::cin.read(reinterpret_cast<char *>(block.data()), block.size()*sizeof(Point));
    const auto bytes = std::cin.gcount();
    if (std::cin.bad() || bytes % sizeof(Point))
      throw std::runtime_error("unreadable or truncated XYZRGBx input");
    const std::size_t count = bytes / sizeof(Point);
    input += count;
    for (std::size_t j = 0; j < count; ++j) {
      const Point &p = block[j];
      const auto *ids = index.lookup(p);
      if (!ids) continue;
      float best = 1.f, u = 0.f, v = 0.f;
      const Face *match = nullptr;
      for (int id : *ids) {
        const Face &face = faces[id];
        if (face.project(p, best, u, v)) match = &face;
      }
      if (!match) continue;
      const int col = match->left + int(.5f + std::clamp(u, 0.f, 1.f)*(match->width-1));
      const int row = match->top + int(.5f + std::clamp(v, 0.f, 1.f)*(match->height-1));
      pixels[row*size + col].add(p, 1.f/(1.f + 400.f*best*best));
      ++projected;
    }
  }
  if (!projected) throw std::runtime_error("no samples near reconstructed surfaces");
  std::ofstream output("texels.bin", std::ios::binary);
  output.write(reinterpret_cast<const char *>(pixels.data()), pixels.size()*sizeof(Texel));
  output.close();
  if (!output) throw std::runtime_error("unable to save texture accumulators");
  std::cout << input << ' ' << projected << '\n';
}
}  // namespace

int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
#endif
  std::ios::sync_with_stdio(false);
  try {
    paint();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "paint: " << e.what() << '\n';
    return 1;
  }
}
