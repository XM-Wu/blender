/* SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * Straight-chain XBone preview solver. The Python adapter owns the numeric
 * buffers and chooses the reference solver for forks and scene-mesh contact.
 */

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#ifdef _WIN32
#  define XBONE_EXPORT extern "C" __declspec(dllexport)
#else
#  define XBONE_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {
using Vec = Eigen::Vector3d;
using ReadVec = Eigen::Map<const Vec>;
constexpr double eps = 1e-7;

struct Link {
  Vec rest, axis, bend_axis, direction;
  double length, rest_length, rest_angle, relaxation, decay, diagonal, impulse;
};

Vec unit_or(const Vec &v, const Vec &fallback)
{
  const double length = v.norm();
  return length > eps ? Vec(v / length) : fallback;
}

Vec clamp_swing(const Vec &direction, const Vec &axis, const double limit)
{
  const double dot = std::clamp(direction.dot(axis), -1., 1.);
  if (dot >= std::cos(limit)) {
    return direction;
  }
  const Vec tangent = unit_or(direction - dot * axis, axis.unitOrthogonal());
  return axis * std::cos(limit) + tangent * std::sin(limit);
}

Vec capsule_contact(Vec direction,
                    const Vec &parent,
                    const Link &link,
                    const double *params,
                    const double *capsules,
                    const int count)
{
  for (int pass = 0; pass < 6; pass++) {
    bool changed = false;
    for (int c = 0; c < count; c++) {
      const double *cap = capsules + c * 7;
      const Vec start = ReadVec(cap), axis = ReadVec(cap + 3) - start;
      const Vec edge = direction * link.length, delta = parent - start;
      const double uu = edge.squaredNorm(), vv = axis.squaredNorm();
      const double uv = edge.dot(axis), uw = edge.dot(delta), vw = axis.dot(delta);
      const double det = uu * vv - uv * uv;
      double s = det > eps * uu * vv ? std::clamp((uv * vw - vv * uw) / det, 0., 1.) : 0.;
      const double t = vv > eps * eps ? std::clamp((uv * s + vw) / vv, 0., 1.) : 0.;
      s = std::clamp((uv * t - uw) / uu, 0., 1.);
      const Vec normal = delta + s * edge - t * axis;
      const double depth = cap[6] + params[4] - normal.norm();
      if (depth <= eps || s < eps) {
        continue;
      }
      const Vec tangent = unit_or(normal - direction * normal.dot(direction),
                                  direction.unitOrthogonal());
      direction = clamp_swing(
          (direction + tangent * (depth / (s * link.length))).normalized(), link.axis, params[3]);
      changed = true;
    }
    if (!changed) {
      break;
    }
  }
  return direction;
}

void project_lengths(std::vector<Vec> &x, std::vector<Link> &links)
{
  for (size_t j = 1; j < x.size(); j++) {
    Link &l = links[j];
    const Vec edge = x[j] - x[j - 1];
    const double distance = edge.norm();
    l.direction = distance > eps ? Vec(edge / distance) : l.axis;
    l.diagonal = j == 1 ? 1. : 2.;
    l.impulse = l.length - distance;
    if (j > 1) {
      const double coupling = -links[j - 1].direction.dot(l.direction);
      const double factor = coupling / links[j - 1].diagonal;
      l.diagonal -= factor * coupling;
      l.impulse -= factor * links[j - 1].impulse;
    }
  }
  double next = 0.;
  for (int j = int(x.size()) - 1; j >= 1; j--) {
    const Link &l = links[j];
    const double rhs = l.impulse + (j + 1 < int(x.size()) ?
                                        l.direction.dot(links[j + 1].direction) * next :
                                        0.);
    next = rhs / l.diagonal;
    x[j] += next * l.direction;
    if (j > 1) {
      x[j - 1] -= next * l.direction;
    }
  }
}

void project_bend(std::vector<Vec> &x, const int j, const Link &l)
{
  Vec left = x[j - 1] - x[j - 2], right = x[j] - x[j - 1];
  const double a = left.norm(), b = right.norm();
  if (std::min(a, b) <= eps) {
    return;
  }
  left /= a;
  right /= b;
  Vec normal = left.cross(right);
  const double sine = normal.norm(), err = std::atan2(sine, left.dot(right)) - l.rest_angle;
  if (std::abs(err) < 1e-5) {
    return;
  }
  normal = sine > eps ? Vec(normal / sine) :
                        unit_or(l.bend_axis - left * l.bend_axis.dot(left), left.unitOrthogonal());
  const Vec g0 = normal.cross(left) / a, g2 = normal.cross(right) / b, g1 = -g0 - g2;
  const double amount = -l.relaxation * err /
                        (g1.squaredNorm() + g2.squaredNorm() + (j > 2 ? g0.squaredNorm() : 0.));
  if (j > 2) {
    x[j - 2] += amount * g0;
  }
  x[j - 1] += amount * g1;
  x[j] += amount * g2;
}
struct Strand {
  int n;
  const double *params;
  double gravity_z, dt, previous_dt;
  double min_ratio, max_ratio;
  std::vector<Vec> x, old, prev;
  std::vector<Link> links;
  Vec anchor, displacement;
  Strand(int n,
         const double *pose,
         const double *current,
         const double *previous,
         const double *params,
         double gravity_z,
         int passes,
         double dt,
         double previous_dt,
         double min_ratio,
         double max_ratio)
      : n(n),
        params(params),
        gravity_z(gravity_z),
        dt(dt),
        previous_dt(previous_dt),
        min_ratio(min_ratio),
        max_ratio(max_ratio),
        x(n),
        old(n),
        prev(n),
        links(n)
  {
    for (int j = 0; j < n; j++) {
      old[j] = ReadVec(current + 3 * j);
      prev[j] = ReadVec(previous + 3 * j);
      if (j == 0) {
        continue;
      }
      Link &l = links[j];
      const double *v = params + 5 * (j - 1);
      l.rest = ReadVec(pose + 3 * j) - ReadVec(pose + 3 * (j - 1));
      l.rest_length = l.length = l.rest.norm();
      l.axis = unit_or(l.rest, Vec::Zero());
      l.decay = std::exp(-v[2] * dt);
      l.relaxation = 1. - std::pow(1. - v[1], dt * 60. / passes);
      if (j > 1) {
        l.bend_axis = links[j - 1].axis.cross(l.axis);
        l.rest_angle = std::atan2(l.bend_axis.norm(), links[j - 1].axis.dot(l.axis));
      }
    }
    anchor = old[0];
    displacement = ReadVec(pose) - anchor;
  }
  void predict(double fraction, bool first)
  {
    x[0] = anchor + displacement * fraction;
    for (int j = 1; j < n; j++) {
      const Link &l = links[j];
      Vec acceleration = params[5 * (j - 1)] * ((j == 1 ? x[0] : old[j - 1]) + l.rest - old[j]);
      acceleration.z() += gravity_z;
      x[j] = old[j] + (old[j] - prev[j]) * (l.decay * (first ? dt / previous_dt : 1.)) +
             acceleration * (dt * dt);
    }
    if (min_ratio != 1. || max_ratio != 1.) {
      const double omega_dt = 25.132741228718345 * dt; /* 2 pi * 4 Hz. */
      const double damping_dt = 1.4 * omega_dt;
      for (int j = 1; j < n; j++) {
        Link &l = links[j];
        const double length = l.rest_length;
        const double error = (x[j] - x[j - 1]).norm() - length +
                             damping_dt * ((old[j] - old[j - 1]).norm() - length);
        l.length = std::clamp(length + error / (1. + damping_dt + omega_dt * omega_dt),
                              length * min_ratio,
                              length * max_ratio);
      }
    }
  }
  void sweep(int pass)
  {
    if (pass % 4 == 0) {
      project_lengths(x, links);
    }
    for (int i = 1; i < n; i++) {
      const int j = pass % 2 ? n - i : i;
      const Link &l = links[j];
      Vec edge = x[j] - x[j - 1];
      Vec direction = unit_or(edge, l.axis);
      if (l.length > eps) {
        direction = clamp_swing(direction, l.axis, params[5 * (j - 1) + 3]);
      }
      Vec correction = edge - direction * l.length;
      if (j > 1) {
        correction *= .5;
        x[j - 1] += correction;
      }
      x[j] -= correction;
      if (j > 1 && l.relaxation && std::min(l.length, links[j - 1].length) > eps) {
        project_bend(x, j, l);
      }
    }
  }
  void fit(const double *contacts, int count)
  {
    for (int j = 1; j < n; j++) {
      const Link &l = links[j];
      Vec direction = unit_or(x[j] - x[j - 1], l.axis);
      if (l.length > eps) {
        const double *v = params + 5 * (j - 1);
        direction = capsule_contact(
            clamp_swing(direction, l.axis, v[3]), x[j - 1], l, v, contacts, count);
      }
      x[j] = x[j - 1] + direction * l.length;
    }
    prev.swap(old);
    old.swap(x);
  }
  void write(double *current, double *previous) const
  {
    for (int j = 0; j < n; j++) {
      Eigen::Map<Vec>(current + 3 * j) = old[j];
      Eigen::Map<Vec>(previous + 3 * j) = prev[j];
    }
  }
};

struct LateralEdge {
  int a, i, b, j;
  Vec reference;
  double length;
};

void solve(Strand *strands,
           int strands_num,
           const double *previous_capsules,
           const double *capsules,
           int count,
           int substeps,
           int passes,
           int frames,
           const std::vector<LateralEdge> &edges,
           double factor)
{
  const int total_steps = substeps * frames;
  std::vector<double> sampled(previous_capsules != capsules ? size_t(count) * 7 : 0);
  for (int k = 1; k <= total_steps; k++) {
    const double fraction = double(k) / total_steps;
    const double *contacts = capsules;
    if (!sampled.empty() && k < total_steps) {
      for (size_t i = 0; i < sampled.size(); i++) {
        sampled[i] = previous_capsules[i] + (capsules[i] - previous_capsules[i]) * fraction;
      }
      contacts = sampled.data();
    }
    for (int c = 0; c < strands_num; c++) {
      strands[c].predict(fraction, k == 1);
    }
    for (int pass = 0; pass < passes; pass++) {
      for (int c = 0; c < strands_num; c++) {
        strands[c].sweep(pass);
      }
      for (size_t e = 0; e < edges.size(); e++) {
        const LateralEdge &link = edges[pass % 2 ? edges.size() - 1 - e : e];
        Vec &a = strands[link.a].x[link.i], &b = strands[link.b].x[link.j];
        const Vec delta = b - a;
        const double length = delta.norm();
        const Vec error = length > 1e-9 ? Vec(delta * (1. - link.length / length)) :
                                          -link.reference;
        const Vec correction = (.5 * factor) * error;
        a += correction;
        b -= correction;
      }
    }
    for (int c = 0; c < strands_num; c++) {
      strands[c].fit(contacts, count);
    }
  }
}
}  // namespace

XBONE_EXPORT void xbone_chain_step_v3(const int n,
                                      const double *pose,
                                      double *current,
                                      double *previous,
                                      const double *params,
                                      const double *previous_capsules,
                                      const double *capsules,
                                      const int count,
                                      const double gravity_z,
                                      const int substeps,
                                      const int passes,
                                      const double dt,
                                      const double previous_dt,
                                      const int frames,
                                      const double min_ratio,
                                      const double max_ratio)
{
  Strand chain(n,
               pose,
               current,
               previous,
               params,
               gravity_z,
               passes,
               dt,
               previous_dt,
               min_ratio,
               max_ratio);
  solve(&chain, 1, previous_capsules, capsules, count, substeps, passes, frames, {}, 0.);
  chain.write(current, previous);
}

XBONE_EXPORT int xbone_lateral_step_v2(int chains,
                                       int particles,
                                       const int *offsets,
                                       const double *pose,
                                       double *current,
                                       double *previous,
                                       const double *params,
                                       const double *meta,
                                       const double *previous_capsules,
                                       const double *capsules,
                                       int count,
                                       int substeps,
                                       int passes,
                                       double dt,
                                       int frames,
                                       int edges_num,
                                       const int *indices,
                                       const double *rest,
                                       double factor)
{
  if (chains < 2 || chains > particles / 2 || offsets[0] != 0 || offsets[chains] != particles) {
    return 0;
  }
  std::vector<Strand> strands;
  strands.reserve(chains);
  for (int c = 0; c < chains; c++) {
    int begin = offsets[c], end = offsets[c + 1];
    if (begin < 0 || end < begin || end > particles || end - begin < 2) {
      return 0;
    }
    strands.emplace_back(end - begin,
                         pose + begin * 3,
                         current + begin * 3,
                         previous + begin * 3,
                         params + (begin + 1) * 5,
                         meta[c * 4],
                         passes,
                         dt,
                         meta[c * 4 + 1],
                         meta[c * 4 + 2],
                         meta[c * 4 + 3]);
  }
  std::vector<LateralEdge> edges;
  edges.reserve(edges_num);
  for (int e = 0; e < edges_num; e++) {
    const int *v = indices + 4 * e;
    if (v[0] < 0 || v[0] >= chains || v[2] < 0 || v[2] >= chains || v[1] <= 0 ||
        v[1] >= strands[v[0]].n || v[3] <= 0 || v[3] >= strands[v[2]].n)
    {
      return 0;
    }
    const Vec reference = ReadVec(rest + 3 * e);
    edges.push_back({v[0], v[1], v[2], v[3], reference, reference.norm()});
  }
  solve(strands.data(),
        chains,
        previous_capsules,
        capsules,
        count,
        substeps,
        passes,
        frames,
        edges,
        factor);
  for (int c = 0; c < chains; c++) {
    strands[c].write(current + offsets[c] * 3, previous + offsets[c] * 3);
  }
  return 1;
}
