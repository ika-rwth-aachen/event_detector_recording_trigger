// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <event_detector_recording_trigger_plugin/rules/lidar_object_detection/box_utils.hpp>

namespace event_detector_recording_trigger_plugin {

Point::Point(double x, double y, double z) : x(x), y(y), z(z) {}

Point Point::operator-() { return Point(-x, -y, -z); }

Point Point::operator+(const Point& p) { return Point(x + p.x, y + p.y, z + p.z); }

Point Point::operator-(const Point& p) { return Point(x - p.x, y - p.y, z - p.z); }

Point Point::operator+(const double k) { return Point(x + k, y + k, z + k); }

Point Point::operator-(const double k) { return Point(x - k, y - k, z - k); }

Point Point::operator*(const double k) { return Point(x * k, y * k, z * k); }

Point Point::operator/(const double k) { return Point(x / k, y / k, z / k); }

Point& Point::operator+=(const Point& p) {
  x += p.x;
  y += p.y;
  z += p.z;
  return *this;
}

Point& Point::operator-=(const Point& p) {
  x -= p.x;
  y -= p.y;
  z -= p.z;
  return *this;
}

Point& Point::operator+=(const double k) {
  x += k;
  y += k;
  z += k;
  return *this;
}

Point& Point::operator-=(const double k) {
  x -= k;
  y -= k;
  z -= k;
  return *this;
}

Point& Point::operator*=(const double k) {
  x *= k;
  y *= k;
  z *= k;
  return *this;
}

Point& Point::operator/=(const double k) {
  x /= k;
  y /= k;
  z /= k;
  return *this;
}

Point Point::rotate2D(double yaw) {
  double c = cos(yaw);
  double s = sin(yaw);
  double rx = c * x - s * y;
  double ry = s * x + c * y;
  return Point(rx, ry, z);
}

BoundingBox::BoundingBox(double x, double y, double dx, double dy, double yaw) : BoundingBox(x, y, 0.0, dx, dy, 0.0, yaw) {}

BoundingBox::BoundingBox(double x, double y, double z, double dx, double dy, double dz, double yaw)
    : center(Point(x, y, z)), dim(Point(dx, dy, dz)), yaw(yaw) {
  corners.push_back(Point(-dim.x / 2.0, -dim.y / 2.0, -dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(-dim.x / 2.0, +dim.y / 2.0, -dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(+dim.x / 2.0, +dim.y / 2.0, -dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(+dim.x / 2.0, -dim.y / 2.0, -dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(-dim.x / 2.0, -dim.y / 2.0, +dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(-dim.x / 2.0, +dim.y / 2.0, +dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(+dim.x / 2.0, +dim.y / 2.0, +dim.z / 2.0).rotate2D(yaw));
  corners.push_back(Point(+dim.x / 2.0, -dim.y / 2.0, +dim.z / 2.0).rotate2D(yaw));
  for (auto& corner : corners) corner += center;
}

BoundingBox doTransform(const BoundingBox& box, const geometry_msgs::msg::TransformStamped& transform) {
  geometry_msgs::msg::Pose pose, tf_pose;
  tf2::Quaternion q, tf_q;
  double tf_roll, tf_pitch, tf_yaw;

  // convert box to geometry_msgs::Pose
  pose.position.x = box.center.x;
  pose.position.y = box.center.y;
  pose.position.z = box.center.z;
  q.setRPY(0.0, 0.0, box.yaw);
  pose.orientation = tf2::toMsg(q);

  // transform pose
  tf2::doTransform(pose, tf_pose, transform);

  // extract transformed yaw angle
  tf2::fromMsg(tf_pose.orientation, tf_q);
  tf2::Matrix3x3 tf_q_mat(tf_q);
  tf_q_mat.getRPY(tf_roll, tf_pitch, tf_yaw);

  BoundingBox tf_box(tf_pose.position.x, tf_pose.position.y, tf_pose.position.z, box.dim.x, box.dim.y, box.dim.z, tf_yaw);
  return tf_box;
}

BGPoint asPoint(const Point& point) { return BGPoint(point.x, point.y); }

BGPolygon asPolygon(const BoundingBox& box) {
  BGPolygon polygon;
  for (int i = 0; i < 4; i++) polygon.outer().push_back(BGPoint(box.corners[i].x, box.corners[i].y));
  polygon.outer().push_back(BGPoint(box.corners[0].x, box.corners[0].y));

  return polygon;
}

bool contains(const BoundingBox& box, const Point& point) { return bg::covered_by(asPoint(point), asPolygon(box)); }

double area(const BoundingBox& box) { return bg::area(asPolygon(box)); }

namespace {

using Vertex = std::pair<double, double>;

// Ground-plane footprint of a box (its first four corners), counter-clockwise.
std::vector<Vertex> footprint(const BoundingBox& box) {
  std::vector<Vertex> polygon;
  for (int i = 0; i < 4; i++) polygon.emplace_back(box.corners[i].x, box.corners[i].y);
  double signed_area = 0.0;
  for (size_t i = 0; i < polygon.size(); i++) {
    const Vertex& p = polygon[i];
    const Vertex& q = polygon[(i + 1) % polygon.size()];
    signed_area += p.first * q.second - q.first * p.second;
  }
  if (signed_area < 0.0) std::reverse(polygon.begin(), polygon.end());
  return polygon;
}

double polygonArea(const std::vector<Vertex>& polygon) {
  double twice_area = 0.0;
  for (size_t i = 0; i < polygon.size(); i++) {
    const Vertex& p = polygon[i];
    const Vertex& q = polygon[(i + 1) % polygon.size()];
    twice_area += p.first * q.second - q.first * p.second;
  }
  return 0.5 * std::abs(twice_area);
}

// Sutherland-Hodgman clipping of a convex polygon by a convex counter-clockwise polygon. Exact for the
// intersection of two boxes and robust for collinear / overlapping edges, where boost::geometry::intersection
// can return no or an invalid polygon (e.g. two nearly identical boxes with a common center and yaw).
std::vector<Vertex> clipConvex(const std::vector<Vertex>& subject, const std::vector<Vertex>& clip) {
  constexpr double kTolerance = 1e-9;  // [m] points closer to a clip edge count as inside
  std::vector<Vertex> output = subject;
  for (size_t i = 0; i < clip.size() && !output.empty(); i++) {
    const Vertex& a = clip[i];
    const Vertex& b = clip[(i + 1) % clip.size()];
    const double ex = b.first - a.first, ey = b.second - a.second;
    const double edge_length = std::hypot(ex, ey);
    const auto distance = [&](const Vertex& p) {  // signed distance to the edge line, > 0 inside
      return (ex * (p.second - a.second) - ey * (p.first - a.first)) / edge_length;
    };
    const std::vector<Vertex> input = output;
    output.clear();
    for (size_t j = 0; j < input.size(); j++) {
      const Vertex& p = input[j];
      const Vertex& q = input[(j + 1) % input.size()];
      const double dp = distance(p), dq = distance(q);
      const bool p_inside = dp >= -kTolerance, q_inside = dq >= -kTolerance;
      if (p_inside != q_inside) {
        const double t = dp / (dp - dq);
        output.emplace_back(p.first + t * (q.first - p.first), p.second + t * (q.second - p.second));
      }
      if (q_inside) output.push_back(q);
    }
  }
  return output;
}

}  // namespace

double intersection2D(const BoundingBox& box1, const BoundingBox& box2) {
  return polygonArea(clipConvex(footprint(box1), footprint(box2)));
}

double union2D(const BoundingBox& box1, const BoundingBox& box2) { return area(box1) + area(box2) - intersection2D(box1, box2); }

double iou2D(const BoundingBox& box1, const BoundingBox& box2) {
  const double intersection = intersection2D(box1, box2);
  const double unio = area(box1) + area(box2) - intersection;
  return unio > 0.0 ? intersection / unio : 0.0;
}

}  // namespace event_detector_recording_trigger_plugin
