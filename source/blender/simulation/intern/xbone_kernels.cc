/* SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * Packed XBone preview solvers. The Python adapter owns the numeric buffers.
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#ifdef _WIN32
#  define XBONE_EXPORT extern "C" __declspec(dllexport)
#else
#  define XBONE_EXPORT extern "C" __attribute__((visibility("default")))
#endif

/* Row-major matrices; bind_points contains (x*w, y*w, z*w, w) per influence.
 * Point ranges and bone indices are packed once by the isolated mesh player. */
XBONE_EXPORT void xbone_preview_skin_v1(const float *matrices,
                                        const float *bind_points,
                                        const int *joints,
                                        const int *offsets,
                                        const int *vertices,
                                        const float *residual,
                                        float *output,
                                        const int count)
{
  for (int i = 0; i < count; i++) {
    const int v = vertices[i] * 3;
    float x = residual[v], y = residual[v + 1], z = residual[v + 2];
    for (int k = offsets[i]; k < offsets[i + 1]; k++) {
      const float *m = matrices + 16 * joints[k];
      const float *p = bind_points + 4 * k;
      x += m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3] * p[3];
      y += m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7] * p[3];
      z += m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11] * p[3];
    }
    output[v] = x;
    output[v + 1] = y;
    output[v + 2] = z;
  }
}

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
      const double *cap = capsules + c * 8;
      const Vec start = ReadVec(cap), axis = ReadVec(cap + 3) - start;
      const Vec edge = direction * link.length, delta = parent - start;
      const double uu = edge.squaredNorm(), vv = axis.squaredNorm();
      const double uv = edge.dot(axis), uw = edge.dot(delta), vw = axis.dot(delta);
      const double det = uu * vv - uv * uv;
      double s = det > eps * uu * vv ? std::clamp((uv * vw - vv * uw) / det, 0., 1.) : 0.;
      double t = vv > eps * eps ? std::clamp((uv * s + vw) / vv, 0., 1.) : 0.;
      s = std::clamp((uv * t - uw) / uu, 0., 1.);
      const double growth = cap[7] - cap[6];
      const double radius = cap[6] + params[4];
      if (growth != 0.) {
        // Boundary and interior minima of |delta + s*edge - t*axis|² - (radius + t*growth)².
        double best = std::numeric_limits<double>::infinity();
        const auto test = [&](double candidate) {
          if (candidate < 0. || candidate > 1.) {
            return;
          }
          const double u = std::clamp((uv * candidate - uw) / uu, 0., 1.);
          const double r = radius + candidate * growth;
          const double score = (delta + u * edge - candidate * axis).squaredNorm() - r * r;
          if (score < best) {
            best = score;
            t = candidate;
            s = u;
          }
        };
        test(0.);
        test(1.);
        const double v = vv - growth * growth, w = vw + radius * growth;
        if (v > 0.) {
          test(w / v);
          test((w + uv) / v);
          const double determinant = uu * v - uv * uv;
          if (determinant > 1e-12 * uu * v) {
            test((uu * w - uv * uw) / determinant);
          }
        }
      }
      const Vec normal = delta + s * edge - t * axis;
      const double depth = radius + t * growth - normal.norm();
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

/* A run has a pinned first joint, including runs that start at a fork. */
void project_lengths(std::vector<Vec> &x, std::vector<Link> &links, int size, const int *run)
{
  const auto index = [run](int i) { return run ? run[i] : i; };
  for (int i = 1; i < size; i++) {
    const int j = index(i), p = index(i - 1);
    Link &l = links[j];
    const Vec edge = x[j] - x[p];
    const double distance = edge.norm();
    l.direction = distance > eps ? Vec(edge / distance) : l.axis;
    l.diagonal = i == 1 ? 1. : 2.;
    l.impulse = l.length - distance;
    if (i > 1) {
      const double coupling = -links[p].direction.dot(l.direction);
      const double factor = coupling / links[p].diagonal;
      l.diagonal -= factor * coupling;
      l.impulse -= factor * links[p].impulse;
    }
  }
  double next = 0.;
  for (int i = size - 1; i >= 1; i--) {
    const int j = index(i);
    const Link &l = links[j];
    const double rhs = l.impulse +
                       (i + 1 < size ? l.direction.dot(links[index(i + 1)].direction) * next : 0.);
    next = rhs / l.diagonal;
    x[j] += next * l.direction;
    if (i > 1) {
      x[index(i - 1)] -= next * l.direction;
    }
  }
}

void project_bend(std::vector<Vec> &x, int g, int p, int j, const Link &l)
{
  Vec left = x[p] - x[g], right = x[j] - x[p];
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
                        (g1.squaredNorm() + g2.squaredNorm() + (g ? g0.squaredNorm() : 0.));
  if (g) {
    x[g] += amount * g0;
  }
  x[p] += amount * g1;
  x[j] += amount * g2;
}
struct Strand {
  int n;
  const double *params;
  double gravity_z, dt, previous_dt;
  double min_ratio, max_ratio;
  std::vector<Vec> x, old, prev;
  std::vector<Link> links;
  const int *parents;
  std::vector<std::vector<int>> children, runs;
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
         double max_ratio,
         const int *parents = nullptr)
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
        links(n),
        parents(parents),
        children(parents ? n : 0)
  {
    for (int j = 0; j < n; j++) {
      old[j] = ReadVec(current + 3 * j);
      prev[j] = ReadVec(previous + 3 * j);
      if (j == 0) {
        continue;
      }
      Link &l = links[j];
      const double *v = params + 5 * (j - 1);
      const int p = parent(j);
      l.rest = ReadVec(pose + 3 * j) - ReadVec(pose + 3 * p);
      l.rest_length = l.length = l.rest.norm();
      l.axis = unit_or(l.rest, Vec::Zero());
      l.decay = std::exp(-v[2] * dt);
      l.relaxation = 1. - std::pow(1. - v[1], dt * 60. / passes);
      if (p) {
        l.bend_axis = links[p].axis.cross(l.axis);
        l.rest_angle = std::atan2(l.bend_axis.norm(), links[p].axis.dot(l.axis));
      }
      if (parents) {
        children[p].push_back(j);
      }
    }
    if (parents) {
      for (int p = 0; p < n; p++) {
        if (p && children[p].size() == 1) {
          continue;
        }
        for (int child : children[p]) {
          std::vector<int> &run = runs.emplace_back();
          run.push_back(p);
          run.push_back(child);
          while (children[child].size() == 1) {
            child = children[child].front();
            run.push_back(child);
          }
        }
      }
    }
    anchor = old[0];
    displacement = ReadVec(pose) - anchor;
  }
  int parent(int j) const
  {
    return parents ? parents[j] : j - 1;
  }
  void predict(double fraction, bool first)
  {
    x[0] = anchor + displacement * fraction;
    for (int j = 1; j < n; j++) {
      const Link &l = links[j];
      const int p = parent(j);
      Vec acceleration = params[5 * (j - 1)] * ((p ? old[p] : x[0]) + l.rest - old[j]);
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
      if (parents) {
        for (const auto &run : runs) {
          project_lengths(x, links, int(run.size()), run.data());
        }
      }
      else {
        project_lengths(x, links, n, nullptr);
      }
    }
    for (int i = 1; i < n; i++) {
      const int j = pass % 2 ? n - i : i;
      const Link &l = links[j];
      const int p = parent(j);
      Vec edge = x[j] - x[p];
      Vec direction = unit_or(edge, l.axis);
      if (l.length > eps) {
        direction = clamp_swing(direction, l.axis, params[5 * (j - 1) + 3]);
      }
      Vec correction = edge - direction * l.length;
      if (p) {
        correction *= .5;
        x[p] += correction;
      }
      x[j] -= correction;
      if (p && l.relaxation && std::min(l.length, links[p].length) > eps) {
        project_bend(x, parent(p), p, j, l);
      }
    }
  }
  /* All outgoing bones share a rotation. Fit in world space only when the
   * adapter has verified a similarity transform and no axial deformation. */
  void fit_fork(int p, const std::vector<int> &kids, const double *contacts, int count)
  {
    for (int j : kids) {
      Link &l = links[j];
      const double limit = params[5 * (j - 1) + 3];
      l.direction = unit_or(x[j] - x[p], l.axis);
      if (l.length > eps) {
        l.direction = capsule_contact(clamp_swing(l.direction, l.axis, limit),
                                      x[p], l, params + 5 * (j - 1), contacts, count);
      }
    }
    if (kids.size() == 1) {
      const Link &l = links[kids.front()];
      x[kids.front()] = x[p] + l.direction * l.length;
      return;
    }
    Eigen::Quaterniond turn = Eigen::Quaterniond::Identity();
    const Link &first = links[kids.front()];
    if (kids.size() == 2 && first.rest == links[kids[1]].rest) {
      /* Coincident control/deform siblings have a rank-one fit. */
      const Vec target = first.length * (first.direction + links[kids[1]].direction);
      if (first.length * target.norm() > eps * eps) {
        turn = Eigen::Quaterniond::FromTwoVectors(first.rest, target);
      }
    }
    else {
      Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
      for (int j : kids) {
        const Link &l = links[j];
        covariance += l.rest * (l.length * l.direction).transpose();
      }
      Eigen::JacobiSVD<Eigen::Matrix3d> fit(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
      const auto &singular = fit.singularValues();
      if (singular[0] > eps * eps) {
        const Eigen::Matrix3d &u = fit.matrixU(), &v = fit.matrixV();
        if (singular[1] <= singular[0] * 1e-7) {
          turn = Eigen::Quaterniond::FromTwoVectors(u.col(0), v.col(0));
        }
        else {
          Eigen::Matrix3d proper = v;
          if ((v * u.transpose()).determinant() < 0.) {
            proper.col(2) *= -1.;
          }
          turn = Eigen::Quaterniond(proper * u.transpose());
        }
      }
    }
    for (int pass = 0; pass < 4; pass++) {
      bool changed = false;
      for (int j : kids) {
        const Link &l = links[j];
        if (l.length <= eps) {
          continue;
        }
        const Vec edge = turn * l.axis;
        const double *v = params + 5 * (j - 1);
        const Vec limited = capsule_contact(clamp_swing(edge, l.axis, v[3]),
                                            x[p], l, v, contacts, count);
        if ((limited - edge).squaredNorm() > 1e-10) {
          turn = Eigen::Quaterniond::FromTwoVectors(edge, limited) * turn;
          changed = true;
        }
      }
      if (!changed) {
        break;
      }
    }
    /* Later siblings can undo an earlier cone correction. Back off the shared
     * rotation exactly as in the reference solver. */
    const auto admissible = [&](const Eigen::Quaterniond &rotation) {
      for (int j : kids) {
        const Link &l = links[j];
        const double angle = std::acos(std::clamp(l.axis.dot(rotation * l.axis), -1., 1.));
        if (l.length > eps && angle > params[5 * (j - 1) + 3] + 1e-5) {
          return false;
        }
      }
      return true;
    };
    if (!admissible(turn)) {
      double lo = 0., hi = 1.;
      const Eigen::Quaterniond identity = Eigen::Quaterniond::Identity();
      for (int i = 0; i < 12; i++) {
        const double mid = .5 * (lo + hi);
        if (admissible(identity.slerp(mid, turn))) {
          lo = mid;
        }
        else {
          hi = mid;
        }
      }
      turn = identity.slerp(lo, turn);
    }
    for (int j : kids) {
      x[j] = x[p] + turn * links[j].rest;
    }
  }
  void fit(const double *contacts, int count)
  {
    if (parents) {
      for (int p = 0; p < n; p++) {
        if (!children[p].empty()) {
          fit_fork(p, children[p], contacts, count);
        }
      }
    }
    else {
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
  std::vector<double> sampled(previous_capsules != capsules ? size_t(count) * 8 : 0);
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

XBONE_EXPORT void xbone_chain_step_v4(const int n,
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

XBONE_EXPORT int xbone_fork_step_v2(const int n,
                                    const int *parents,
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
                                    const int frames)
{
  if (n < 2 || parents[0] != -1) {
    return 0;
  }
  for (int j = 1; j < n; j++) {
    if (parents[j] < 0 || parents[j] >= j) {
      return 0;
    }
  }
  Strand chain(
      n, pose, current, previous, params, gravity_z, passes, dt, previous_dt, 1., 1., parents);
  solve(&chain, 1, previous_capsules, capsules, count, substeps, passes, frames, {}, 0.);
  chain.write(current, previous);
  return 1;
}

XBONE_EXPORT int xbone_fork_step_v1(const int n,
                                    const int *parents,
                                    const double *pose,
                                    double *current,
                                    double *previous,
                                    const double *params,
                                    const double gravity_z,
                                    const int substeps,
                                    const int passes,
                                    const double dt,
                                    const double previous_dt,
                                    const int frames)
{
  return xbone_fork_step_v2(n, parents, pose, current, previous, params, nullptr, nullptr, 0,
                            gravity_z, substeps, passes, dt, previous_dt, frames);
}

XBONE_EXPORT int xbone_lateral_step_v3(int chains,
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
