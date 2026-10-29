// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <boost/geometry.hpp>
#include <event_detector/datatypes.hpp>
#include <vector>

namespace event_detector_recording_trigger_plugin {

namespace bg = boost::geometry;
typedef bg::model::point<double, 2, bg::cs::cartesian> BGPoint;
typedef bg::model::polygon<BGPoint, true, true> BGPolygon;

/**
 * @brief Minimal 3D point with basic vector arithmetic used for bounding-box geometry.
 */
struct Point {
 public:
  /**
   * @brief Constructs a point from its coordinates.
   * @param x x coordinate
   * @param y y coordinate
   * @param z z coordinate
   */
  Point(double x = 0.0, double y = 0.0, double z = 0.0);
  /**
   * @brief Returns the component-wise negation of this point.
   * @return negated point
   */
  Point operator-();
  /**
   * @brief Adds two points component-wise.
   * @param p point to add
   * @return sum of the two points
   */
  Point operator+(const Point& p);
  /**
   * @brief Subtracts two points component-wise.
   * @param p point to subtract
   * @return difference of the two points
   */
  Point operator-(const Point& p);
  /**
   * @brief Adds a scalar to each component.
   * @param k scalar summand
   * @return resulting point
   */
  Point operator+(const double k);
  /**
   * @brief Subtracts a scalar from each component.
   * @param k scalar subtrahend
   * @return resulting point
   */
  Point operator-(const double k);
  /**
   * @brief Multiplies each component by a scalar.
   * @param k scalar factor
   * @return resulting point
   */
  Point operator*(const double k);
  /**
   * @brief Divides each component by a scalar.
   * @param k scalar divisor
   * @return resulting point
   */
  Point operator/(const double k);
  /**
   * @brief Adds another point in place.
   * @param p point to add
   * @return reference to this point
   */
  Point& operator+=(const Point& p);
  /**
   * @brief Subtracts another point in place.
   * @param p point to subtract
   * @return reference to this point
   */
  Point& operator-=(const Point& p);
  /**
   * @brief Adds a scalar to each component in place.
   * @param k scalar summand
   * @return reference to this point
   */
  Point& operator+=(const double k);
  /**
   * @brief Subtracts a scalar from each component in place.
   * @param k scalar subtrahend
   * @return reference to this point
   */
  Point& operator-=(const double k);
  /**
   * @brief Multiplies each component by a scalar in place.
   * @param k scalar factor
   * @return reference to this point
   */
  Point& operator*=(const double k);
  /**
   * @brief Divides each component by a scalar in place.
   * @param k scalar divisor
   * @return reference to this point
   */
  Point& operator/=(const double k);
  /**
   * @brief Rotates the point around the z-axis.
   * @param yaw rotation angle in radians
   * @return rotated point (z unchanged)
   */
  Point rotate2D(double yaw);

 public:
  double x;  ///< x coordinate
  double y;  ///< y coordinate
  double z;  ///< z coordinate
};

/**
 * @brief Oriented 3D bounding box with pre-computed corner points.
 */
struct BoundingBox {
 public:
  /**
   * @brief Constructs a flat (2D) bounding box with zero height.
   * @param x   center x coordinate
   * @param y   center y coordinate
   * @param dx  extent along x
   * @param dy  extent along y
   * @param yaw orientation around the z-axis in radians
   */
  BoundingBox(double x, double y, double dx, double dy, double yaw);
  /**
   * @brief Constructs a 3D bounding box.
   * @param x   center x coordinate
   * @param y   center y coordinate
   * @param z   center z coordinate
   * @param dx  extent along x
   * @param dy  extent along y
   * @param dz  extent along z
   * @param yaw orientation around the z-axis in radians
   */
  BoundingBox(double x, double y, double z, double dx, double dy, double dz, double yaw);

 public:
  Point center;                ///< box center
  Point dim;                   ///< box dimensions (dx, dy, dz)
  double yaw;                  ///< orientation around the z-axis in radians
  std::vector<Point> corners;  ///< the eight corner points in world coordinates
};

/**
 * @brief Transforms a bounding box into another frame.
 * @param box       bounding box to transform
 * @param transform target transform
 * @return transformed bounding box
 */
BoundingBox doTransform(const BoundingBox& box, const geometry_msgs::msg::TransformStamped& transform);

/**
 * @brief Converts a Point to a 2D Boost.Geometry point (x, y only).
 * @param point point to convert
 * @return Boost.Geometry point
 */
BGPoint asPoint(const Point& point);

/**
 * @brief Builds the 2D footprint polygon of a bounding box.
 * @param box bounding box
 * @return closed Boost.Geometry polygon
 */
BGPolygon asPolygon(const BoundingBox& box);

/**
 * @brief Tests whether a point lies within the 2D footprint of a bounding box.
 * @param box   bounding box
 * @param point point to test
 * @return true if the point is covered by the box footprint
 */
bool contains(const BoundingBox& box, const Point& point);

/**
 * @brief Computes the 2D footprint area of a bounding box.
 * @param box bounding box
 * @return area
 */
double area(const BoundingBox& box);

/**
 * @brief Computes the 2D intersection area of two bounding box footprints.
 * @param box1 first bounding box
 * @param box2 second bounding box
 * @return intersection area
 */
double intersection2D(const BoundingBox& box1, const BoundingBox& box2);

/**
 * @brief Computes the 2D union area of two bounding box footprints.
 * @param box1 first bounding box
 * @param box2 second bounding box
 * @return union area
 */
double union2D(const BoundingBox& box1, const BoundingBox& box2);

/**
 * @brief Computes the 2D intersection-over-union of two bounding box footprints.
 * @param box1 first bounding box
 * @param box2 second bounding box
 * @return IoU value in [0, 1]
 */
double iou2D(const BoundingBox& box1, const BoundingBox& box2);

}  // namespace event_detector_recording_trigger_plugin
