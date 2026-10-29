// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <event_detector_recording_trigger_plugin/rules/lidar_object_detection/box_utils.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/discrepancy.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/hungarian.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/temporal.hpp>

#include <cmath>
#include <random>

using namespace event_detector_recording_trigger_plugin::shadow_mode;

namespace {

DetectedObject box(double x, double y, double l = 4.0, double w = 2.0, double yaw = 0.0, uint8_t cls = 1) {
  DetectedObject o;
  o.x = x;
  o.y = y;
  o.length = l;
  o.width = w;
  o.height = 1.5;
  o.yaw = yaw;
  o.confidence = 0.8;
  o.object_class = cls;
  return o;
}

const ObjectResult* findByBaseline(const FrameResult& f, int idx) {
  for (const auto& o : f.objects)
    if (o.baseline_index == idx) return &o;
  return nullptr;
}

const ObjectResult* findByCandidate(const FrameResult& f, int idx) {
  for (const auto& o : f.objects)
    if (o.candidate_index == idx) return &o;
  return nullptr;
}

}  // namespace

// ---------------------------------------------------------------------------
// Geometry / assignment
// ---------------------------------------------------------------------------

/** BEV IoU is 1 for identical and 0 for disjoint boxes. */
TEST(IouBev, IdenticalAndDisjoint) {
  EXPECT_NEAR(iouBev(box(10, 0), box(10, 0)), 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(iouBev(box(10, 0), box(20, 0)), 0.0);
}

/** BEV IoU of a box shifted by half its length. */
TEST(IouBev, HalfShift) {
  // shift by half the length: intersection 2*2=4, union 8+8-4=12
  EXPECT_NEAR(iouBev(box(10, 0), box(12, 0)), 4.0 / 12.0, 1e-9);
}

/** BEV IoU of rotated squares (90 deg invariance, 45 deg octagon intersection). */
TEST(IouBev, RotatedSquareIsInvariant) {
  EXPECT_NEAR(iouBev(box(0, 0, 2, 2, 0.0), box(0, 0, 2, 2, M_PI / 2)), 1.0, 1e-9);
  // square rotated by 45 deg: intersection is a regular octagon with area 8(sqrt(2)-1)
  const double inter = 8.0 * (std::sqrt(2.0) - 1.0);
  EXPECT_NEAR(iouBev(box(0, 0, 2, 2, 0.0), box(0, 0, 2, 2, M_PI / 4)), inter / (8.0 - inter), 1e-6);
}

// Regression: nearly identical boxes from a test dataset. Most pairs share center, yaw and one dimension,
// so two box edges are collinear and overlapping. Boost.Geometry can return no or an invalid intersection
// polygon for such boxes, which intersection2D() / iou2D() turned into "no overlap" (IoU 0).
// Values: {x, y, length, width, yaw} of baseline / candidate as recorded, expected IoU from an independent
// re-implementation (Sutherland-Hodgman clipping).
struct RecordedBoxPair {
  double a[5];
  double b[5];
  double iou;
};
const RecordedBoxPair kRecordedBoxPairs[] = {
    {{-17.1928279643138, -0.61586395926684112, 4.094879150390625, 1.6471213102340698, 2.4074999999999993},
     {-17.1928279643138, -0.61586395926684112, 4.0943794250488281, 1.6471213102340698, 2.4074999999999993},
     0.999878},
    {{-18.830451738947538, 11.123554729802768, 9.7233076095581055, 2.5840058326721191, -1.8190625000000005},
     {-18.830451738947538, 11.123554729802768, 9.7233076095581055, 2.5843214988708496, -1.8190625000000005},
     0.999878},
    {{-18.740335289273709, 10.873601944904577, 9.6606035232543945, 2.5852677822113037, -1.9518750000000007},
     {-18.740335289273709, 10.873601944904577, 9.6606035232543945, 2.5849523544311523, -1.9518750000000007},
     0.999878},
    {{-18.711805945926685, 10.878926667454715, 9.6476402282714844, 2.5896899700164795, -1.9792187500000002},
     {-18.711805945926685, 10.878926667454715, 9.6499958038330078, 2.5896899700164795, -1.9792187500000002},
     0.999756},
    {{-18.705532905350701, 11.103097123040085, 9.6783084869384766, 2.5877938270568848, -1.9245312500000005},
     {-18.705532905350701, 11.103097123040085, 9.6806716918945312, 2.5877938270568848, -1.9245312500000005},
     0.999756},
    {{10.792334360595557, -21.092448519477564, 0.42503970861434937, 0.47251209616661072, -2.5592790571795869},
     {10.793040181703798, -21.09271235054004, 0.42483219504356384, 0.47239676117897034, -2.5592790571795869},
     0.995346},
    {{11.122486385737563, -21.204724429634943, 0.41906347870826721, 0.47866585850715637, -2.4811540571795869},
     {11.123096115444387, -21.203524955183546, 0.41926813125610352, 0.47889962792396545, -2.4811540571795869},
     0.991837},
    {{11.418300778278724, -21.234746940225378, 0.42193800210952759, 0.48300936818122864, -2.6295915571795869},
     {11.417290409138001, -21.262804621836757, 0.42317596077919006, 0.49518841505050659, -2.6295915571795869},
     0.848542},
    {{-18.713704502536118, 10.851650254439347, 9.5550498962402344, 2.5868463516235352, -1.9987500000000009},
     {-18.713704502536118, 10.851650254439347, 9.5562152862548828, 2.5868463516235352, -1.9987500000000009},
     0.999878},
    {{-18.566888513792854, 11.037549072475292, 9.624114990234375, 2.5811686515808105, -1.9596875000000005},
     {-18.566888513792854, 11.037549072475292, 9.6194171905517578, 2.5811686515808105, -1.9596875000000005},
     0.999512},
    {{-18.666411890696445, 10.608464926681284, 9.5865936279296875, 2.5814836025238037, -1.9596875000000005},
     {-18.666411890696445, 10.608464926681284, 9.584254264831543, 2.5814836025238037, -1.9596875000000005},
     0.999756},
};

/** BEV IoU of recorded nearly identical boxes with collinear edges. */
TEST(IouBev, RecordedNearlyIdenticalBoxes) {
  for (size_t k = 0; k < std::size(kRecordedBoxPairs); ++k) {
    const auto& p = kRecordedBoxPairs[k];
    EXPECT_NEAR(iouBev(box(p.a[0], p.a[1], p.a[2], p.a[3], p.a[4]), box(p.b[0], p.b[1], p.b[2], p.b[3], p.b[4])), p.iou, 1e-5)
        << "recorded box pair " << k;
  }
}

/** box_utils intersection / IoU / union of recorded nearly identical boxes with collinear edges. */
TEST(BoxUtils, RecordedNearlyIdenticalBoxes) {
  namespace plugin = event_detector_recording_trigger_plugin;
  for (size_t k = 0; k < std::size(kRecordedBoxPairs); ++k) {
    const auto& p = kRecordedBoxPairs[k];
    const plugin::BoundingBox a(p.a[0], p.a[1], p.a[2], p.a[3], p.a[4]);
    const plugin::BoundingBox b(p.b[0], p.b[1], p.b[2], p.b[3], p.b[4]);
    const double inter = plugin::intersection2D(a, b);
    EXPECT_NEAR(inter / (plugin::area(a) + plugin::area(b) - inter), p.iou, 1e-5) << "recorded box pair " << k;
    EXPECT_NEAR(plugin::iou2D(a, b), p.iou, 1e-5) << "recorded box pair " << k;
    EXPECT_NEAR(plugin::union2D(a, b), plugin::area(a) + plugin::area(b) - inter, 1e-9) << "recorded box pair " << k;
  }
}

/** box_utils intersection / IoU of boxes with shared or touching edges. */
TEST(BoxUtils, SharedAndTouchingEdges) {
  namespace plugin = event_detector_recording_trigger_plugin;
  // identical boxes
  EXPECT_NEAR(plugin::iou2D(plugin::BoundingBox(3, 4, 4, 2, 0.7), plugin::BoundingBox(3, 4, 4, 2, 0.7)), 1.0, 1e-9);
  // same center / yaw / width, length differs by 0.5 mm: both long edges collinear and overlapping
  const plugin::BoundingBox a(-17.2, -0.6, 4.0, 1.6, 2.4075), b(-17.2, -0.6, 4.0005, 1.6, 2.4075);
  EXPECT_NEAR(plugin::intersection2D(a, b), plugin::area(a), 1e-9);
  EXPECT_NEAR(plugin::iou2D(a, b), 4.0 / 4.0005, 1e-9);
  // boxes that only touch along an edge do not overlap
  EXPECT_NEAR(plugin::iou2D(plugin::BoundingBox(0, 0, 4, 2, 0), plugin::BoundingBox(4, 0, 4, 2, 0)), 0.0, 1e-12);
  EXPECT_NEAR(plugin::intersection2D(plugin::BoundingBox(0, 0, 4, 2, 0), plugin::BoundingBox(4, 0, 4, 2, 0)), 0.0, 1e-12);
}

/** box_utils intersection agrees with Boost.Geometry for random boxes in general position. */
TEST(BoxUtils, AgreesWithBoostGeometryInGeneralPosition) {
  // random box pairs in general position: the convex clipping must agree with boost::geometry wherever
  // boost returns a single intersection polygon
  namespace plugin = event_detector_recording_trigger_plugin;
  namespace bg = boost::geometry;
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> pos(-3.0, 3.0), size(0.3, 10.0), yaw(-M_PI, M_PI);
  int compared = 0;
  for (int k = 0; k < 20000; ++k) {
    const plugin::BoundingBox a(pos(rng), pos(rng), size(rng), size(rng), yaw(rng));
    const plugin::BoundingBox b(pos(rng), pos(rng), size(rng), size(rng), yaw(rng));
    std::vector<plugin::BGPolygon> boost_intersection;
    bg::intersection(plugin::asPolygon(a), plugin::asPolygon(b), boost_intersection);
    if (boost_intersection.size() > 1) continue;
    const double expected = boost_intersection.empty() ? 0.0 : bg::area(boost_intersection[0]);
    EXPECT_NEAR(plugin::intersection2D(a, b), expected, 1e-9 * std::max(1.0, expected)) << "random box pair " << k;
    ++compared;
  }
  EXPECT_GT(compared, 19000);
}

/** Hungarian assignment finds the optimum where greedy assignment does not. */
TEST(Hungarian, BeatsGreedy) {
  // greedy would pick (0,0)=1 first and then (1,1)=10 -> 11; optimum is (0,1)+(1,0)=2+3=5
  const std::vector<std::vector<double>> cost = {{1, 2}, {3, 10}};
  const auto a = solveAssignment(cost);
  EXPECT_EQ(a[0], 1);
  EXPECT_EQ(a[1], 0);
}

/** Hungarian assignment of non-square cost matrices. */
TEST(Hungarian, Rectangular) {
  const std::vector<std::vector<double>> wide = {{5, 1, 9}, {1, 5, 9}};
  EXPECT_EQ(solveAssignment(wide), (std::vector<int>{1, 0}));
  const std::vector<std::vector<double>> tall = {{5, 1}, {1, 5}, {9, 9}};
  const auto a = solveAssignment(tall);
  EXPECT_EQ(a[0], 1);
  EXPECT_EQ(a[1], 0);
  EXPECT_EQ(a[2], -1);
}

// ---------------------------------------------------------------------------
// Categorization / residuals / score
// ---------------------------------------------------------------------------

/** Identical object lists yield only AGREEMENT and a zero discrepancy score. */
TEST(EvaluateFrame, IdenticalListsAgree) {
  const std::vector<DetectedObject> objs = {box(10, 0), box(20, 5), box(-15, 3)};
  const FrameResult f = evaluateFrame(objs, objs, DiscrepancyParams());
  EXPECT_EQ(f.matched_count, 3);
  EXPECT_EQ(f.category_counts[AGREEMENT], 3);
  EXPECT_DOUBLE_EQ(f.discrepancy_score, 0.0);
  EXPECT_NEAR(f.mean_offset, 0.0, 1e-12);
}

/** An object missing in the candidate list is BASELINE_ONLY. */
TEST(EvaluateFrame, DroppedObjectIsBaselineOnly) {
  const FrameResult f = evaluateFrame({box(10, 0), box(20, 5)}, {box(10, 0)}, DiscrepancyParams());
  EXPECT_EQ(f.category_counts[AGREEMENT], 1);
  EXPECT_EQ(f.category_counts[BASELINE_ONLY], 1);
  EXPECT_EQ(findByBaseline(f, 1)->category, BASELINE_ONLY);
  EXPECT_TRUE(std::isnan(findByBaseline(f, 1)->dx));
  EXPECT_NEAR(f.discrepancy_score, 0.5, 1e-9);
  EXPECT_NEAR(f.score_components[BASELINE_ONLY], 0.5, 1e-9);
}

/** An object missing in the baseline list is CANDIDATE_ONLY. */
TEST(EvaluateFrame, GhostIsCandidateOnly) {
  const FrameResult f = evaluateFrame({box(10, 0)}, {box(10, 0), box(30, -10)}, DiscrepancyParams());
  EXPECT_EQ(findByCandidate(f, 1)->category, CANDIDATE_ONLY);
}

/** A longitudinal offset is LOCALIZATION with a signed longitudinal residual. */
TEST(EvaluateFrame, LongitudinalOffsetIsLocalizationWithSignedResidual) {
  // candidate shifted by 1 m along the heading: IoU = 6/10 -> LOCALIZATION at t_f=0.7
  DiscrepancyParams p;
  p.iou_fg = 0.7;
  const FrameResult f = evaluateFrame({box(20, 0)}, {box(21, 0)}, p);
  ASSERT_EQ(f.matched_count, 1);
  const ObjectResult& o = f.objects.front();
  EXPECT_EQ(o.category, LOCALIZATION);
  EXPECT_NEAR(o.dx, 1.0, 1e-9);
  EXPECT_NEAR(o.d_lon, 1.0, 1e-9);
  EXPECT_NEAR(o.d_lat, 0.0, 1e-9);
}

/** Lateral residuals are computed along the baseline heading. */
TEST(EvaluateFrame, LateralOffsetUsesBaselineHeading) {
  // object heading along +y, candidate shifted along -x -> lateral offset (to the right) of 0.5 m
  const FrameResult f = evaluateFrame({box(0, 20, 4, 2, M_PI / 2)}, {box(-0.5, 20, 4, 2, M_PI / 2)}, DiscrepancyParams());
  const ObjectResult& o = f.objects.front();
  EXPECT_NEAR(o.d_lon, 0.0, 1e-9);
  EXPECT_NEAR(o.d_lat, 0.5, 1e-9);
}

/** A scene-wide translation shows up as common-mode mean offset. */
TEST(EvaluateFrame, CommonModeOffset) {
  // all candidate objects shifted by (0.3, -0.4): mean offset 0.5 m regardless of the object headings
  const std::vector<DetectedObject> b = {box(10, 0, 4, 2, 0.3), box(-20, 5, 4, 2, 2.0), box(5, 30, 4, 2, -1.0)};
  std::vector<DetectedObject> c = b;
  for (auto& o : c) {
    o.x += 0.3;
    o.y -= 0.4;
  }
  const FrameResult f = evaluateFrame(b, c, DiscrepancyParams());
  EXPECT_EQ(f.matched_count, 3);
  EXPECT_NEAR(f.mean_dx, 0.3, 1e-9);
  EXPECT_NEAR(f.mean_dy, -0.4, 1e-9);
  EXPECT_NEAR(f.mean_offset, 0.5, 1e-9);
}

/** A class swap is CLASSIFICATION and size / yaw residuals are computed. */
TEST(EvaluateFrame, ClassSwapAndScale) {
  DetectedObject c = box(10, 0, 4.4, 2.0, 0.1, 2);
  const FrameResult f = evaluateFrame({box(10, 0)}, {c}, DiscrepancyParams());
  const ObjectResult& o = f.objects.front();
  EXPECT_EQ(o.category, CLASSIFICATION);
  EXPECT_EQ(f.class_mismatches, 1);
  EXPECT_NEAR(o.dl_rel, 0.1, 1e-9);
  EXPECT_NEAR(o.dw_rel, 0.0, 1e-9);
  EXPECT_NEAR(o.dyaw, 0.1, 1e-9);
}

/** A baseline object split into two candidate objects is DUPLICATE_SPLIT. */
TEST(EvaluateFrame, SplitIsDuplicate) {
  // one baseline truck, candidate splits it into two halves
  const FrameResult f = evaluateFrame({box(20, 0, 10, 2.5)}, {box(17.5, 0, 5, 2.5), box(22.5, 0, 5, 2.5)}, DiscrepancyParams());
  EXPECT_EQ(f.matched_count, 1);
  EXPECT_EQ(f.category_counts[DUPLICATE_SPLIT], 1);
  EXPECT_EQ(f.category_counts[CANDIDATE_ONLY], 0);
}

/** Two baseline objects merged into one candidate object is MERGE. */
TEST(EvaluateFrame, MergeIsMerge) {
  const FrameResult f = evaluateFrame({box(17.5, 0, 5, 2.5), box(22.5, 0, 5, 2.5)}, {box(20, 0, 10, 2.5)}, DiscrepancyParams());
  EXPECT_EQ(f.matched_count, 1);
  EXPECT_EQ(f.category_counts[MERGE], 1);
  EXPECT_EQ(f.category_counts[BASELINE_ONLY], 0);
}

/** Discrepancy score and its per-category components. */
TEST(EvaluateFrame, ScoreComponents) {
  // 2 agreement, 1 baseline-only, 1 candidate-only -> D_t = 2/4
  const FrameResult f =
      evaluateFrame({box(10, 0), box(20, 5), box(40, 0)}, {box(10, 0), box(20, 5), box(-30, 0)}, DiscrepancyParams());
  EXPECT_NEAR(f.discrepancy_score, 0.5, 1e-9);
  EXPECT_NEAR(f.score_components[BASELINE_ONLY], 0.25, 1e-9);
  EXPECT_NEAR(f.score_components[CANDIDATE_ONLY], 0.25, 1e-9);
  EXPECT_DOUBLE_EQ(f.score_components[AGREEMENT], 0.0);
}

/** Object-pooled discrepancy rate over multiple frames. */
TEST(EvaluateFrame, PooledDiscrepancyRate) {
  // frame 1: 1 agreement; frame 2: 1 agreement + 1 baseline-only + 1 candidate-only
  // -> pooled 2/4 = 0.5, while the frame-averaged D_t would be (0 + 2/3) / 2 = 0.33
  std::array<int64_t, NUM_CATEGORIES> counts{};
  for (const auto& f : {evaluateFrame({box(10, 0)}, {box(10, 0)}, DiscrepancyParams()),
                        evaluateFrame({box(10, 0), box(30, 0)}, {box(10, 0), box(-30, 0)}, DiscrepancyParams())}) {
    for (int k = 0; k < NUM_CATEGORIES; ++k) counts[k] += f.category_counts[k];
  }
  EXPECT_NEAR(pooledDiscrepancyRate(counts), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(pooledDiscrepancyRate(std::array<int64_t, NUM_CATEGORIES>{}), 0.0);
}

/** Discrepancy score of empty object lists. */
TEST(EvaluateFrame, EmptyLists) {
  const FrameResult f = evaluateFrame({}, {}, DiscrepancyParams());
  EXPECT_TRUE(f.objects.empty());
  EXPECT_DOUBLE_EQ(f.discrepancy_score, 0.0);
  const FrameResult g = evaluateFrame({}, {box(5, 5)}, DiscrepancyParams());
  EXPECT_DOUBLE_EQ(g.discrepancy_score, 1.0);
}

// ---------------------------------------------------------------------------
// Temporal logic
// ---------------------------------------------------------------------------

/** Intermittent discrepancies below M-of-N are not confirmed. */
TEST(PersistenceTracker, FlickerIsNotConfirmed) {
  PersistenceTracker tracker({3, 5, 1.5});
  for (int k = 0; k < 10; ++k) {
    // observed every third frame only -> max 2 hits within 5 frames
    std::vector<PersistenceTracker::Observation> obs;
    if (k % 3 == 0) obs.push_back({10.0, 0.0, BASELINE_ONLY});
    for (const auto& s : tracker.update(obs)) EXPECT_FALSE(s.confirmed);
  }
}

/** A persistent discrepancy is confirmed and reported as newly confirmed only once. */
TEST(PersistenceTracker, PersistentIsConfirmedOnce) {
  PersistenceTracker tracker({3, 5, 1.5});
  int newly_confirmed = 0;
  for (int k = 0; k < 10; ++k) {
    // small jitter within the gate
    const auto states = tracker.update({{10.0 + 0.1 * (k % 2), 0.0, BASELINE_ONLY}});
    if (k >= 2) {
      EXPECT_TRUE(states[0].confirmed);
    }
    newly_confirmed += states[0].newly_confirmed;
  }
  EXPECT_EQ(newly_confirmed, 1);
  EXPECT_EQ(tracker.size(), 1u);
}

/** Candidates are separated by category and gate, and expire after n frames. */
TEST(PersistenceTracker, CategoriesAndGateSeparateCandidates) {
  PersistenceTracker tracker({2, 3, 1.0});
  tracker.update({{10.0, 0.0, BASELINE_ONLY}, {10.0, 0.0, CANDIDATE_ONLY}, {20.0, 0.0, BASELINE_ONLY}});
  EXPECT_EQ(tracker.size(), 3u);
  const auto states = tracker.update({{12.0, 0.0, BASELINE_ONLY}});  // outside gate of (10, 0)
  EXPECT_FALSE(states[0].confirmed);
  for (int k = 0; k < 3; ++k) tracker.update({});
  EXPECT_EQ(tracker.size(), 0u);
}

/** Few false alarms on stationary noise after warm-up, timely alarm on a 1 sigma step. */
TEST(Cusum, NoAlarmOnStationaryNoiseAlarmOnStep) {
  CusumParams p;
  p.reference_frames = 200;
  Cusum cusum("x", false, 1e-3, p);
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.1, 0.02);

  int alarms = 0;
  for (int k = 0; k < 2000; ++k) alarms += cusum.update(noise(rng)) != Cusum::NONE;
  EXPECT_TRUE(cusum.referenceReady());
  EXPECT_NEAR(cusum.mu(), 0.1, 0.01);
  EXPECT_LE(alarms, 5);  // ARL0 at k=0.5, h=5 is ~930 frames -> ~2 false alarms expected in 1800 frames

  // small persistent shift of 1 sigma, never extreme in a single frame
  int delay = -1;
  for (int k = 0; k < 200; ++k) {
    if (cusum.update(noise(rng) + 0.02) == Cusum::UPPER) {
      delay = k;
      break;
    }
  }
  EXPECT_GE(delay, 0);
  EXPECT_LT(delay, 50);
}

/** A two-sided CUSUM detects a negative shift and keeps the static reference. */
TEST(Cusum, TwoSidedDetectsNegativeShiftWithStaticReference) {
  Cusum cusum("x", true, 1e-3);
  cusum.setStaticReference(0.0, 0.1);
  Cusum::Alarm alarm = Cusum::NONE;
  for (int k = 0; k < 20 && alarm == Cusum::NONE; ++k) alarm = cusum.update(-0.2);
  EXPECT_EQ(alarm, Cusum::LOWER);
  EXPECT_DOUBLE_EQ(cusum.mu(), 0.0);  // static reference is kept
}

/** A sustained shift alarms once and the CUSUM re-arms after returning to control. */
TEST(Cusum, SustainedShiftAlarmsOnceAndRearms) {
  Cusum cusum("x", false, 1e-3);
  cusum.setStaticReference(0.0, 0.1);
  int alarms = 0;
  for (int k = 0; k < 100; ++k) alarms += cusum.update(0.3) != Cusum::NONE;  // sustained 3 sigma shift
  EXPECT_EQ(alarms, 1);
  for (int k = 0; k < 30; ++k) EXPECT_EQ(cusum.update(0.0), Cusum::NONE);  // back in control, statistic decays
  EXPECT_DOUBLE_EQ(cusum.upper(), 0.0);
  alarms = 0;
  for (int k = 0; k < 20; ++k) alarms += cusum.update(0.3) != Cusum::NONE;  // new episode
  EXPECT_EQ(alarms, 1);
}

/** Isolated outlier frames do not alarm due to clipping. */
TEST(Cusum, SingleOutlierDoesNotAlarm) {
  Cusum cusum("x", false, 1e-3);
  cusum.setStaticReference(0.0, 0.1);
  // isolated extreme frames (z = 10) separated by in-control frames
  for (int k = 0; k < 50; ++k) EXPECT_EQ(cusum.update(k % 10 == 0 ? 1.0 : 0.0), Cusum::NONE);
}

/** With default parameters, at least three elevated frames are needed to alarm. */
TEST(Cusum, AlarmNeedsThreeElevatedFrames) {
  Cusum cusum("x", false, 1e-3);
  cusum.setStaticReference(0.0, 0.1);
  EXPECT_EQ(cusum.update(1.0), Cusum::NONE);   // S = 2
  EXPECT_EQ(cusum.update(1.0), Cusum::NONE);   // S = 4
  EXPECT_EQ(cusum.update(1.0), Cusum::UPPER);  // S = 6 > h
}

/** Without clipping, a single extreme frame alarms immediately. */
TEST(Cusum, ClippingCanBeDisabled) {
  CusumParams p;
  p.z_clip = 0.0;
  Cusum cusum("x", false, 1e-3, p);
  cusum.setStaticReference(0.0, 0.1);
  EXPECT_EQ(cusum.update(1.0), Cusum::UPPER);  // unclipped z = 10 alarms immediately
}

/** The estimated reference standard deviation is raised to the sigma floor. */
TEST(Cusum, SigmaFloor) {
  CusumParams p;
  p.reference_frames = 10;
  Cusum cusum("x", false, 0.05, p);
  for (int k = 0; k < 10; ++k) cusum.update(0.0);
  EXPECT_DOUBLE_EQ(cusum.sigma(), 0.05);
}

/** Requests are rejected during cooldown and when the budget is exhausted, then accepted after refill. */
TEST(RecordingBudget, CooldownAndBudget) {
  RecordingBudget budget(10.0, 5.0);  // 10 s per hour
  EXPECT_EQ(budget.request(100.0, 4.0), RecordingBudget::ACCEPTED);
  EXPECT_EQ(budget.request(102.0, 4.0), RecordingBudget::COOLDOWN);
  EXPECT_EQ(budget.request(106.0, 4.0), RecordingBudget::ACCEPTED);
  EXPECT_EQ(budget.request(112.0, 4.0), RecordingBudget::BUDGET);  // ~2 s left
  // refill 10 s/h -> 2 s more needed -> 720 s
  EXPECT_EQ(budget.request(112.0 + 800.0, 4.0), RecordingBudget::ACCEPTED);
}

/** A disabled budget accepts all requests and reports infinite remaining budget. */
TEST(RecordingBudget, Disabled) {
  RecordingBudget budget(0.0, 0.0);
  for (int k = 0; k < 100; ++k) EXPECT_EQ(budget.request(k, 10.0), RecordingBudget::ACCEPTED);
  EXPECT_TRUE(std::isinf(budget.remaining(100.0)));
}
