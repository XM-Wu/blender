/* SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * CPU kernels for the interactive tetrahedral gel solver.
 * Arrays use contiguous row-major doubles and int32 indices. The Python
 * adapter checks their shapes before calling this private, versioned ABI.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>

#include <Eigen/Core>
#include <Eigen/Geometry>

#ifdef _WIN32
#  define GEL_EXPORT extern "C" __declspec(dllexport)
#else
#  define GEL_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
using ReadVec = Eigen::Map<const Vec>;
using WriteVec = Eigen::Map<Vec>;

struct Closest {
  Vec bary = Vec::Zero();
  Vec delta = Vec::Zero();
  double along = 0.0;
  double squared = std::numeric_limits<double>::infinity();

  void consider(const Vec &weights, const double t, const Vec &difference)
  {
    const double d2 = difference.squaredNorm();
    if (d2 < squared) {
      squared = d2;
      bary = weights;
      along = t;
      delta = difference;
    }
  }
};

Closest closest_triangle(const Vec (&p)[3], const Vec &start, const Vec &axis, Vec &normal)
{
  const Vec ab = p[1] - p[0], ac = p[2] - p[0];
  normal = ab.cross(ac);
  const double area2 = normal.squaredNorm(), length2 = axis.squaredNorm();
  Closest result;
  if (area2 > 1e-24) {
    const double slope = normal.dot(axis);
    const double crossing = std::abs(slope) > 1e-16 ? (p[0] - start).dot(normal) / slope : 0.0;
    const double samples[] = {0.0, 1.0, std::clamp(crossing, 0.0, 1.0)};
    for (const double t : samples) {
      const Vec d = start + t * axis - p[0];
      const double u = d.cross(ac).dot(normal) / area2;
      const double v = ab.cross(d).dot(normal) / area2;
      const Vec weights(1.0 - u - v, u, v);
      if (weights.minCoeff() >= 0.0) {
        result.consider(weights, t, u * ab + v * ac - d);
      }
    }
  }
  for (int i = 0; i < 3; i++) {
    const int j = (i + 1) % 3;
    const Vec d = p[i] - start, e = p[j] - p[i];
    const double ee = std::max(e.squaredNorm(), 1e-24);
    const double ea = e.dot(axis), ed = e.dot(d), ad = axis.dot(d);
    const double det = ee * length2 - ea * ea;
    double u = det > 1e-18 ? std::clamp((ea * ad - length2 * ed) / det, 0.0, 1.0) : 0.0;
    const double t = std::clamp((ad + ea * u) / std::max(length2, 1e-24), 0.0, 1.0);
    u = std::clamp((ea * t - ed) / ee, 0.0, 1.0);
    Vec weights = Vec::Zero();
    weights[i] = 1.0 - u;
    weights[j] = u;
    result.consider(weights, t, d + u * e - t * axis);
  }
  normal /= std::sqrt(std::max(area2, 1e-24));
  return result;
}
}  // namespace

namespace {
/* Mirrored in _xblender_gel_native.py. Topology and scratch storage belong to
 * one live session; positions, velocities and inverse masses are borrowed per call. */
struct Mesh {
  int nodes, tets, faces;
  const int32_t *tet, *face;
  const uint8_t *surface;
  const double *inverse, *volume, *orientation;
  double *scratch;
};
struct Contacts {
  double floor, radius, friction, altitude;
  double normal[3], offset;
  double start[3], end[3], speed0[3], speed1[3];
  int inclined, capsule;
};

Vec impulse(const Vec &relative, const Vec &normal, const double friction)
{
  const double vn = relative.dot(normal);
  const Vec tangent = relative - vn * normal;
  const double inward = std::min(0.0, vn);
  return -inward * normal -
         std::min(1.0, -friction * inward / std::max(1e-12, tangent.norm())) * tangent;
}

struct Capsule {
  Vec start, axis, low, high, fallback;
  double inv_length2;

  explicit Capsule(const Contacts &p) : start(ReadVec(p.start)), axis(ReadVec(p.end) - start)
  {
    low = start.cwiseMin(ReadVec(p.end)).array() - p.radius;
    high = start.cwiseMax(ReadVec(p.end)).array() + p.radius;
    inv_length2 = 1.0 / std::max(1e-20, axis.squaredNorm());
    const Vec direction = axis / std::max(axis.norm(), 1e-12);
    Eigen::Index i;
    direction.cwiseAbs().minCoeff(&i);
    fallback = (Vec::Unit(i) - direction * direction[i]).normalized();
  }

  double radial(const Vec &point, double &t, Vec &normal) const
  {
    t = std::clamp((point - start).dot(axis) * inv_length2, 0.0, 1.0);
    const Vec delta = point - (start + t * axis);
    const double d = delta.norm();
    normal = d > 1e-12 ? Vec(delta / d) : fallback;
    return d;
  }

  bool near(const Vec (&p)[3]) const
  {
    return !(p[0].cwiseMin(p[1]).cwiseMin(p[2]).array() > high.array()).any() &&
           !(p[0].cwiseMax(p[1]).cwiseMax(p[2]).array() < low.array()).any();
  }
};

void accumulate(const Mesh &m, const int i, const Vec &dx, const Vec &dv, const double count)
{
  double *s = m.scratch + 7 * i;
  WriteVec(s + 0) += dx;
  WriteVec(s + 3) += dv;
  s[6] += count;
}

void apply(const Mesh &m, double *x, double *v)
{
  for (int i = 0; i < m.nodes; i++) {
    const double *s = m.scratch + 7 * i;
    if (s[6] > 0) {
      WriteVec(x + 3 * i) += ReadVec(s) / s[6];
      WriteVec(v + 3 * i) += ReadVec(s + 3) / s[6];
    }
  }
}

Mat basis_at(const double *x, const int32_t *ids)
{
  Mat D;
  const Vec origin = ReadVec(x + 3 * ids[0]);
  for (int j = 0; j < 3; j++) {
    D.col(j) = ReadVec(x + 3 * ids[j + 1]) - origin;
  }
  return D;
}
}  // namespace

GEL_EXPORT void gel_forces_v1(
    const Mesh &m, const double *x, double shear, double bulk, double *out)
{
  std::fill_n(out, 3 * m.nodes, 0.);
  for (int i = 0; i < m.tets; i++) {
    const int32_t *ids = m.tet + 4 * i;
    const Eigen::Map<const Mat> inv(m.inverse + 9 * i);
    const Mat F = basis_at(x, ids) * inv;
    Mat cof;
    cof.col(0) = F.col(1).cross(F.col(2));
    cof.col(1) = F.col(2).cross(F.col(0));
    cof.col(2) = F.col(0).cross(F.col(1));
    const double J = F.col(0).dot(cof.col(0));
    const Mat stress = shear * F + ((bulk + shear / 3) * (J - 1) - shear) * cof;
    Vec sum = Vec::Zero();
    for (int j = 0; j < 3; j++) {
      const Vec force = -m.volume[i] * (stress * inv.row(j).transpose());
      WriteVec(out + 3 * ids[j + 1]) += force;
      sum += force;
    }
    WriteVec(out + 3 * ids[0]) -= sum;
  }
}

GEL_EXPORT void gel_ratios_v1(const Mesh &m, const double *x, double *out)
{
  for (int i = 0; i < m.tets; i++) {
    out[i] = basis_at(x, m.tet + 4 * i).determinant() * m.orientation[i] / (6 * m.volume[i]);
  }
}

GEL_EXPORT int gel_compression_v1(const Mesh &m,
                                  double *x,
                                  double *v,
                                  const double *inv_mass,
                                  const Contacts &p,
                                  double threshold)
{
  bool changed = false;
  const Capsule cap(p);
  const Vec normal = ReadVec(p.normal);
  for (int i = 0; i < m.tets; i++) {
    const int32_t *ids = m.tet + 4 * i;
    const Mat D = basis_at(x, ids);
    const double six = D.determinant() * m.orientation[i];
    if (six >= threshold * 6 * m.volume[i]) {
      continue;
    }
    if (!changed) {
      std::fill_n(m.scratch, 7 * m.nodes, 0.);
      changed = true;
    }
    Vec grad[4], weighted[4];
    grad[1] = m.orientation[i] * D.col(1).cross(D.col(2));
    grad[2] = m.orientation[i] * D.col(2).cross(D.col(0));
    grad[3] = m.orientation[i] * D.col(0).cross(D.col(1));
    grad[0] = -grad[1] - grad[2] - grad[3];
    double denom = 0., speed = 0.;
    for (int j = 0; j < 4; j++) {
      const int n = ids[j];
      const Vec point = ReadVec(x + 3 * n);
      Vec dir = grad[j];
      if (point.z() <= p.floor + 1e-8 * p.altitude) {
        dir.z() = std::max(0., dir.z());
      }
      if (p.inclined && point.dot(normal) <= p.offset + 1e-8 * p.altitude) {
        dir -= std::min(0., dir.dot(normal)) * normal;
      }
      if (p.capsule && m.surface[n]) {
        double t;
        Vec radial;
        if (cap.radial(point, t, radial) <= p.radius + .1 * p.altitude) {
          dir -= std::min(0., dir.dot(radial)) * radial;
        }
      }
      weighted[j] = inv_mass[n] * dir;
      denom += grad[j].dot(weighted[j]);
      speed += grad[j].dot(ReadVec(v + 3 * n));
    }
    const double inv = denom > 1e-20 ? 1. / denom : 0.;
    for (int j = 0; j < 4; j++) {
      accumulate(m,
                 ids[j],
                 ((.9 * m.volume[i] - six) * inv) * weighted[j],
                 (-std::min(speed, 0.) * inv) * weighted[j],
                 1.);
    }
  }
  if (changed) {
    apply(m, x, v);
  }
  return changed;
}

namespace {
/* For D = current edge basis and B = inverse rest basis, F = DB.
 * The nodal shear term F B^T = D (B B^T) is linear in D. The pressure term
 * cof(F) B^T = det(B) cof(D) holds even when the current element is singular.
 * Store the six distinct entries of -volume * shear * B B^T once for the batch. */
struct TetForceBasis {
  double xx, xy, xz, yy, yz, zz;
  double inverse_six_volume;
};

bool region_forces(const Mesh &m,
                   const TetForceBasis *basis,
                   const double *x,
                   const double *inv_mass,
                   const double shear,
                   const double bulk,
                   double *out)
{
  bool compressed = false;
  std::fill_n(out, 3 * m.nodes, 0.);
  for (int i = 0; i < m.tets; i++) {
    const int32_t *ids = m.tet + 4 * i;
    const Vec origin = ReadVec(x + 3 * ids[0]);
    const Vec a = ReadVec(x + 3 * ids[1]) - origin;
    const Vec b = ReadVec(x + 3 * ids[2]) - origin;
    const Vec c = ReadVec(x + 3 * ids[3]) - origin;
    const Vec bc = b.cross(c);
    const TetForceBasis &k = basis[i];
    const double signed_six = a.dot(bc) * m.orientation[i];
    const double ratio = signed_six * k.inverse_six_volume;
    compressed |= signed_six < .15 * 6. * m.volume[i];
    const double p = (shear + (bulk + shear / 3.) * (1. - ratio)) * (m.orientation[i] / 6.);
    const Vec f1 = k.xx * a + k.xy * b + k.xz * c + p * bc;
    const Vec f2 = k.xy * a + k.yy * b + k.yz * c + p * c.cross(a);
    const Vec f3 = k.xz * a + k.yz * b + k.zz * c + p * a.cross(b);
    if (inv_mass[ids[0]] != 0.) {
      WriteVec(out + 3 * ids[0]) -= f1 + f2 + f3;
    }
    WriteVec(out + 3 * ids[1]) += f1;
    WriteVec(out + 3 * ids[2]) += f2;
    WriteVec(out + 3 * ids[3]) += f3;
  }
  return compressed;
}
struct RegionGrab {
  int count;
  const int32_t *ids;
  const double *goals, *gain, *denominator;
};
}  // namespace

/* Advance contact-free substeps between the Python solver's viscosity updates.
 * A trial that needs line search (or contains a non-finite value) leaves the
 * last accepted position and momentum intact for the ordinary solver to retry. */
GEL_EXPORT int gel_region_steps_v2(const Mesh &m,
                                   double *x,
                                   double *v,
                                   const double * /*mass*/,
                                   const double *inv_mass,
                                   const double *acceleration,
                                   const int32_t *pins,
                                   const int pin_count,
                                   const double *pin_start,
                                   const double *pin_motion,
                                   const double *pin_velocity,
                                   const double shear,
                                   const double bulk,
                                   const double dt,
                                   const double drag,
                                   const int first,
                                   const int end,
                                   const int total,
                                   const int interactive,
                                   double *trial,
                                   const RegionGrab *grab)
{
  const std::unique_ptr<TetForceBasis[]> basis(new (std::nothrow) TetForceBasis[m.tets]);
  if (!basis) {
    return first;
  }
  for (int i = 0; i < m.tets; i++) {
    const Eigen::Map<const Mat> inv(m.inverse + 9 * i);
    const double scale = -m.volume[i] * shear;
    basis[i] = {scale * inv.row(0).squaredNorm(),
                scale * inv.row(0).dot(inv.row(1)),
                scale * inv.row(0).dot(inv.row(2)),
                scale * inv.row(1).squaredNorm(),
                scale * inv.row(1).dot(inv.row(2)),
                scale * inv.row(2).squaredNorm(),
                1. / (6. * m.volume[i])};
  }
  double *accepted_x = x;
  double *accepted_v = v;
  double *next_x = trial;
  double *next_v = trial + 3 * m.nodes;
  Contacts contacts{};
  contacts.floor = -std::numeric_limits<double>::infinity();
  region_forces(m, basis.get(), x, inv_mass, shear, bulk, m.scratch);
  int step = first;
  for (; step < end; step++) {
    for (int i = 0; i < m.nodes; i++) {
      if (inv_mass[i] == 0.) {
        continue; /* The target sample below sets both components of a pinned node's state. */
      }
      WriteVec velocity(next_v + 3 * i);
      velocity = drag *
                 (ReadVec(accepted_v + 3 * i) +
                  dt * (ReadVec(m.scratch + 3 * i) * inv_mass[i] + ReadVec(acceleration + 3 * i)));
      WriteVec(next_x + 3 * i) = ReadVec(accepted_x + 3 * i) + dt * velocity;
    }
    if (grab) {
      for (int j = 0; j < grab->count; j++) {
        const int i = grab->ids[j];
        if (inv_mass[i] == 0.) {
          continue;
        }
        const ReadVec position(accepted_x + 3 * i);
        WriteVec velocity(next_v + 3 * i);
        velocity = (velocity + grab->gain[j] * (ReadVec(grab->goals + 3 * j) - position)) /
                   grab->denominator[j];
        WriteVec(next_x + 3 * i) = position + dt * velocity;
      }
    }
    const double fraction = double(step + 1) / total;
    for (int i = 0; i < pin_count; i++) {
      WriteVec(next_x + 3 * pins[i]) = ReadVec(pin_start + 3 * i) +
                                       fraction * ReadVec(pin_motion + 3 * i);
      WriteVec(next_v + 3 * pins[i]) = ReadVec(pin_velocity + 3 * i);
    }
    /* The next elastic evaluation already computes every signed volume. Only
     * run the projection sweep if one falls below its compression threshold. */
    const bool more = step + 1 < end;
    const bool needs_check = !more ||
                             region_forces(
                                 m, basis.get(), next_x, inv_mass, shear, bulk, m.scratch);
    if (needs_check && gel_compression_v1(m, next_x, next_v, inv_mass, contacts, .15)) {
      if (interactive) {
        int retry = 0;
        while (retry < 6 && gel_compression_v1(m, next_x, next_v, inv_mass, contacts, .08)) {
          retry++;
        }
        if (retry == 6) {
          break;
        }
      }
      if (more) {
        region_forces(m, basis.get(), next_x, inv_mass, shear, bulk, m.scratch);
      }
    }
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(next_x, next_x + 3 * m.nodes, finite) ||
        !std::all_of(next_v, next_v + 3 * m.nodes, finite))
    {
      break;
    }
    std::swap(accepted_x, next_x);
    std::swap(accepted_v, next_v);
  }
  if (accepted_x != x) {
    std::copy_n(accepted_x, 3 * m.nodes, x);
    std::copy_n(accepted_v, 3 * m.nodes, v);
  }
  return step;
}

GEL_EXPORT int gel_region_steps_v1(const Mesh &m,
                                   double *x,
                                   double *v,
                                   const double *mass,
                                   const double *inv_mass,
                                   const double *acceleration,
                                   const int32_t *pins,
                                   const int pin_count,
                                   const double *pin_start,
                                   const double *pin_motion,
                                   const double *pin_velocity,
                                   const double shear,
                                   const double bulk,
                                   const double dt,
                                   const double drag,
                                   const int first,
                                   const int end,
                                   const int total,
                                   const int interactive,
                                   double *trial)
{
  return gel_region_steps_v2(m,
                             x,
                             v,
                             mass,
                             inv_mass,
                             acceleration,
                             pins,
                             pin_count,
                             pin_start,
                             pin_motion,
                             pin_velocity,
                             shear,
                             bulk,
                             dt,
                             drag,
                             first,
                             end,
                             total,
                             interactive,
                             trial,
                             nullptr);
}

/* The region has one attached apex per surface triangle. All incident face
 * corrections use the positions at the start of the Jacobi pass. */
GEL_EXPORT int gel_retain_surface_v1(const Mesh &m,
                                     const double *x,
                                     const double *inv_mass,
                                     const int surface_nodes,
                                     const uint8_t *open_faces,
                                     const double fraction,
                                     double *positions)
{
  if (m.faces != m.tets || surface_nodes != m.nodes - m.faces) {
    return -1;
  }
  for (int i = 0; i < 3 * m.faces; i++) {
    if (m.face[i] < 0 || m.face[i] >= surface_nodes) {
      return -1;
    }
  }
  bool moved = false;
  for (int pass = 0; pass < 32; pass++) {
    bool active = false;
    for (int f = 0; f < m.faces; f++) {
      if (!open_faces[f]) {
        continue;
      }
      const int32_t *ids = m.face + 3 * f;
      const Vec apex = ReadVec(x + 3 * (surface_nodes + f));
      const Vec u = ReadVec(positions + 3 * ids[0]) - apex;
      const Vec v = ReadVec(positions + 3 * ids[1]) - apex;
      const Vec w = ReadVec(positions + 3 * ids[2]) - apex;
      const Vec vw = v.cross(w);
      const double deficit = 6 * fraction * m.volume[f] - m.orientation[f] * u.dot(vw);
      if (deficit <= 6e-5 * m.volume[f]) {
        continue;
      }
      if (!active) {
        for (int i = 0; i < surface_nodes; i++) {
          double *s = m.scratch + 5 * i;
          std::fill_n(s, 4, 0.);
          s[4] = std::numeric_limits<double>::infinity();
        }
        active = true;
      }
      const Vec gradient[] = {vw, w.cross(u), u.cross(v)};
      double denom = 0.;
      for (int j = 0; j < 3; j++) {
        denom += inv_mass[ids[j]] * gradient[j].squaredNorm();
      }
      const double gain = denom > 1e-24 ? m.orientation[f] * deficit / denom : 0.;
      const double bound = 2 * m.volume[f] / std::max((v - u).cross(w - u).norm(), 1e-24);
      for (int j = 0; j < 3; j++) {
        double *s = m.scratch + 5 * ids[j];
        WriteVec(s + 0) += (gain * inv_mass[ids[j]]) * gradient[j];
        s[3]++;
        s[4] = std::min(s[4], bound);
      }
    }
    if (!active) {
      break;
    }
    bool changed = false;
    for (int i = 0; i < surface_nodes; i++) {
      const double *s = m.scratch + 5 * i;
      if (s[3] > 0.) {
        Vec delta = ReadVec(s) / s[3];
        delta *= std::min(1., s[4] / std::max(delta.norm(), 1e-24));
        WriteVec(positions + 3 * i) += delta;
        changed |= (delta.array() != 0.).any();
      }
    }
    if (!changed) {
      break;
    }
    moved = true;
  }
  return moved;
}

/* A single broad/narrow phase serves both projection and the line-search residual. */
static double surface_contacts(const Mesh &m,
                               const double *x,
                               const double *v,
                               const double *inv_mass,
                               const Contacts &p,
                               const Capsule &cap,
                               bool project,
                               bool &changed)
{
  double depth = 0.;
  for (int i = 0; i < m.faces; i++) {
    const int32_t *ids = m.face + 3 * i;
    const Vec tri[3] = {ReadVec(x + 3 * ids[0]), ReadVec(x + 3 * ids[1]), ReadVec(x + 3 * ids[2])};
    if (!cap.near(tri)) {
      continue;
    }
    Vec face_normal;
    const Closest hit = closest_triangle(tri, cap.start, cap.axis, face_normal);
    if (hit.squared >= p.radius * p.radius) {
      continue;
    }
    const double d = std::sqrt(hit.squared);
    depth = std::max(depth, p.radius - d);
    if (!project) {
      continue;
    }
    if (!changed) {
      std::fill_n(m.scratch, 7 * m.nodes, 0.);
      changed = true;
    }
    const Vec n = d < 1e-8 ? Vec(-face_normal) : Vec(hit.delta / d);
    Vec weights, relative = -(1 - hit.along) * ReadVec(p.speed0) - hit.along * ReadVec(p.speed1);
    for (int j = 0; j < 3; j++) {
      weights[j] = inv_mass[ids[j]] * hit.bary[j];
      relative += hit.bary[j] * ReadVec(v + 3 * ids[j]);
    }
    weights /= std::max(weights.dot(hit.bary), 1e-20);
    const Vec dx = (p.radius - d) * n, dv = impulse(relative, n, p.friction);
    for (int j = 0; j < 3; j++) {
      accumulate(m, ids[j], weights[j] * dx, weights[j] * dv, weights[j] > 0. ? 1. : 0.);
    }
  }
  return depth;
}

GEL_EXPORT double gel_depth_v1(const Mesh &m, const double *x, const Contacts &p)
{
  const Capsule cap(p);
  bool unused = false;
  if (m.faces) {
    return surface_contacts(m, x, nullptr, nullptr, p, cap, false, unused);
  }
  double depth = 0.;
  for (int i = 0; i < m.nodes; i++) {
    if (m.surface[i]) {
      double t;
      Vec n;
      depth = std::max(depth, p.radius - cap.radial(ReadVec(x + 3 * i), t, n));
    }
  }
  return depth;
}

GEL_EXPORT void gel_contacts_v1(
    const Mesh &m, double *x, double *v, const double *inv_mass, const Contacts &p)
{
  const Capsule cap(p);
  const Vec plane = ReadVec(p.normal);
  if (p.capsule) {
    bool changed = false;
    surface_contacts(m, x, v, inv_mass, p, cap, true, changed);
    if (changed) {
      apply(m, x, v);
    }
  }
  for (int i = 0; i < m.nodes; i++) {
    if (inv_mass[i] == 0.) {
      continue;
    }
    WriteVec point(x + 3 * i), vel(v + 3 * i);
    if (p.capsule && m.surface[i]) {
      double t;
      Vec n;
      const double d = cap.radial(point, t, n);
      if (d < p.radius) {
        point += (p.radius - d) * n;
        const Vec relative = vel - ((1 - t) * ReadVec(p.speed0) + t * ReadVec(p.speed1));
        vel += impulse(relative, n, p.friction);
      }
    }
    if (point.z() < p.floor) {
      point.z() = p.floor;
      vel += impulse(vel, Vec::UnitZ(), p.friction);
    }
    if (p.inclined) {
      const double depth = p.offset - point.dot(plane);
      if (depth > 0.) {
        point += depth * plane;
        vel += impulse(vel, plane, p.friction);
      }
    }
  }
}

/* Relax non-affine skin displacement on the render mesh. Jacobi reads one
 * buffer for an entire pass, so the result is independent of vertex order. */
GEL_EXPORT int gel_relax_skin_v1(const int vertices,
                                 const int entries,
                                 const int32_t *offsets,
                                 const int32_t *neighbors,
                                 const double amount,
                                 const int passes,
                                 double *detail,
                                 double *scratch)
{
  if (vertices <= 0 || vertices > std::numeric_limits<int>::max() / 3 || offsets[0] != 0 ||
      offsets[vertices] != entries || passes < 0)
  {
    return 0;
  }
  for (int i = 0; i < vertices; ++i) {
    if (offsets[i] >= offsets[i + 1] || offsets[i + 1] > entries) {
      return 0;
    }
  }
  for (int j = 0; j < entries; ++j) {
    if (neighbors[j] < 0 || neighbors[j] >= vertices) {
      return 0;
    }
  }
  double *src = detail;
  double *dst = scratch;
  for (int step = 0; step < passes; ++step) {
    for (int i = 0; i < vertices; ++i) {
      Vec sum = Vec::Zero();
      for (int j = offsets[i]; j < offsets[i + 1]; ++j) {
        sum += ReadVec(src + 3 * neighbors[j]);
      }
      const Vec point = ReadVec(src + 3 * i);
      WriteVec(dst + 3 * i) = point + amount * (sum / (offsets[i + 1] - offsets[i]) - point);
    }
    std::swap(src, dst);
  }
  if (src != detail) {
    std::copy_n(src, 3 * vertices, detail);
  }
  return 1;
}

/* Swept Collision modifier triangle meshes. Arrays and the balanced tree are
 * owned by the Python sampler. Use double precision throughout in world meters. */
namespace {
struct ColliderMesh {
  int leaves, moving, culling;
  const int32_t *ranges, *faces;
  const double *low, *high, *old_positions, *positions;
  double margin, friction;
};

struct MeshHit {
  double rank = 6.0, depth = 0.0;
  Vec normal = Vec::Zero(), speed = Vec::Zero();
};

bool inside_face(const Vec &p, const Vec (&tri)[3], Vec &weights)
{
  const Vec ab = tri[1] - tri[0], ac = tri[2] - tri[0], d = p - tri[0];
  const Vec n = ab.cross(ac);
  const double a2 = n.squaredNorm();
  if (a2 < 1e-32) {
    return false;
  }
  weights[1] = d.cross(ac).dot(n) / a2;
  weights[2] = ab.cross(d).dot(n) / a2;
  weights[0] = 1. - weights[1] - weights[2];
  return weights.minCoeff() >= -1e-8;
}

void swept_face(const ColliderMesh &m,
                const int face,
                const Vec &start,
                const Vec &p,
                const double t0,
                const double t1,
                const double seconds,
                MeshHit &best)
{
  Vec tri[3], old[3], motion[3];
  for (int j = 0; j < 3; ++j) {
    const int id = m.faces[3 * face + j];
    tri[j] = ReadVec(m.positions + 3 * id);
    if (m.moving) {
      const Vec ref = ReadVec(m.old_positions + 3 * id);
      motion[j] = tri[j] - ref;
      old[j] = ref + t0 * motion[j];
      tri[j] = ref + t1 * motion[j];
    }
  }
  Vec lo = tri[0].cwiseMin(tri[1]).cwiseMin(tri[2]);
  Vec hi = tri[0].cwiseMax(tri[1]).cwiseMax(tri[2]);
  if (m.moving) {
    lo = lo.cwiseMin(old[0]).cwiseMin(old[1]).cwiseMin(old[2]);
    hi = hi.cwiseMax(old[0]).cwiseMax(old[1]).cwiseMax(old[2]);
  }
  if ((start.cwiseMin(p).array() > hi.array() + m.margin).any() ||
      (start.cwiseMax(p).array() < lo.array() - m.margin).any()) {
    return;
  }
  Vec normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
  const double area = normal.norm();
  if (area <= 1e-16)
    return;
  normal /= area;
  double d0;
  if (m.moving) {
    Vec n = (old[1] - old[0]).cross(old[2] - old[0]);
    const double area0 = n.norm();
    if (area0 <= 1e-16)
      return;
    d0 = (start - old[0]).dot(n) / area0;
  }
  else {
    d0 = (start - tri[0]).dot(normal);
  }
  auto at_time = [&](const double t, Vec &weights) {
    Vec at[3];
    for (int j = 0; j < 3; ++j) {
      at[j] = m.moving ? Vec(old[j] + t * (tri[j] - old[j])) : tri[j];
    }
    return inside_face(start + t * (p - start), at, weights);
  };

  const double epsilon = 1e-9 * std::max(m.margin, std::sqrt(area));
  if (m.culling && d0 < -epsilon) {
    return;
  }
  if (!m.culling && d0 < 0.) {
    d0 = -d0;
    normal = -normal;
  }
  const double d1 = (p - tri[0]).dot(normal);
  double depth = m.margin - d1;
  if (depth <= 0.) {
    return;
  }
  const double closing = d0 - d1;
  const double toi = closing > 1e-12 ? std::clamp((d0 - m.margin) / closing, 0., 1.) : 0.;
  Vec weights;
  bool inside = at_time(toi, weights);
  const double crossing_time = closing > 1e-12 ? std::clamp(d0 / closing, 0., 1.) : 0.;
  Vec actual_weights;
  const bool crossing = d0 >= -epsilon && d1 <= 0. && closing > 1e-12 &&
                        at_time(crossing_time, actual_weights);
  if (crossing) {
    weights = actual_weights;
    inside = true;
  }
  else if (!inside && d1 >= 0.) {
    inside = inside_face(p, tri, weights);
  }
  // A physical face crossing takes priority over the offset shells of
  // adjacent triangles. A shell at an edge cannot push through its back.
  const double rank = crossing ? crossing_time : toi + (inside ? 2. : 4.);
  if (rank > best.rank) {
    return;
  }
  if (!inside) {
    if (d1 < -epsilon) {
      return;
    }
    double nearest = m.margin * m.margin;
    bool edge_hit = false;
    for (int j = 0; j < 3; ++j) {
      const int k = (j + 1) % 3;
      const Vec edge = tri[k] - tri[j];
      const double u = std::clamp(
          (p - tri[j]).dot(edge) / std::max(edge.squaredNorm(), 1e-20), 0., 1.);
      const Vec delta = p - (tri[j] + u * edge);
      const double dd = delta.squaredNorm();
      if (dd < nearest && dd > 1e-24) {
        edge_hit = true;
        nearest = dd;
        const double d = std::sqrt(dd);
        normal = delta / d;
        depth = m.margin - d;
        weights.setZero();
        weights[j] = 1. - u;
        weights[k] = u;
      }
    }
    if (!edge_hit)
      return;
  }
  if (rank == best.rank && depth <= best.depth)
    return;
  best.rank = rank;
  best.depth = depth;
  best.normal = normal;
  if (m.moving)
    best.speed = (weights[0] * motion[0] + weights[1] * motion[1] + weights[2] * motion[2]) /
                 seconds;
}
}  // namespace

GEL_EXPORT void gel_scene_contacts_v2(const ColliderMesh &m,
                                      int count,
                                      const double *start,
                                      double *positions,
                                      double *velocities,
                                      const uint8_t *mobile,
                                      double t0,
                                      double t1,
                                      double seconds,
                                      double friction)
{
  for (int i = 0; i < count; ++i) {
    if (!mobile[i])
      continue;
    const Vec a = ReadVec(start + 3 * i);
    WriteVec p(positions + 3 * i);
    const Vec lo = a.cwiseMin(p), hi = a.cwiseMax(p);
    int stack[64] = {1}, top = 1;
    MeshHit best;
    while (top) {
      const int cell = stack[--top];
      if ((lo.array() > ReadVec(m.high + 3 * cell).array()).any() ||
          (hi.array() < ReadVec(m.low + 3 * cell).array()).any())
        continue;
      if (cell < m.leaves) {
        stack[top++] = cell * 2 + 1;
        stack[top++] = cell * 2;
      }
      else {
        const int *range = m.ranges + 2 * (cell - m.leaves);
        for (int face = range[0]; face < range[1]; face++)
          swept_face(m, face, a, p, t0, t1, seconds, best);
      }
    }
    if (best.depth > 0.) {
      p += best.depth * best.normal;
      if (velocities) {
        WriteVec v(velocities + 3 * i);
        v += impulse(v - best.speed, best.normal, friction * m.friction);
      }
    }
  }
}

// Keep the entry point used by older installed Python scripts.
GEL_EXPORT void gel_scene_contacts_v1(const ColliderMesh &m,
                                      int count,
                                      const double *start,
                                      double *positions,
                                      double *velocities,
                                      const uint8_t *mobile,
                                      double t0,
                                      double t1,
                                      double seconds,
                                      double friction)
{
  gel_scene_contacts_v2(m, count, start, positions, velocities, mobile, t0, t1, seconds, friction);
}
