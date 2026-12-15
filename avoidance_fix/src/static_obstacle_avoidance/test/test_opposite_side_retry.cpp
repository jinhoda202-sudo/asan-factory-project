// Opposite side retry tests on the real Asan V7 map and the effective V7 parameters.
// ASAN_TEST_DIR must contain map.osm and the parameter files. Only public functions of the module
// are used, so that the same binary also runs against the unmodified library.
#include "autoware/behavior_path_planner/behavior_path_planner_node.hpp"
#include "autoware/behavior_path_planner/test_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/data_structs.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/parameter_helper.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"
#include "autoware_test_utils/autoware_test_utils.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace soa = utils::static_obstacle_avoidance;
using autoware_planning_msgs::msg::LaneletRoute;
using Label = autoware_perception_msgs::msg::ObjectClassification;

constexpr double kTruckWidth = 2.3263304233550995;
constexpr double kDrivableBoundMargin = 0.3;

std::string dir()
{
  const char * d = std::getenv("ASAN_TEST_DIR");
  return d ? std::string(d) + "/" : std::string();
}

rclcpp::NodeOptions options(const std::vector<std::string> & modules = {})
{
  rclcpp::NodeOptions o;
  if (!modules.empty()) {
    o.parameter_overrides({rclcpp::Parameter("launch_modules", modules)});
  }
  std::vector<std::string> files;
  for (const auto * f :
       {"test_common", "test_nearest_search", "vehicle_info", "behavior_path_planner",
        "drivable_area_expansion", "scene_module_manager", "static_obstacle_avoidance"}) {
    files.push_back(dir() + f + ".param.yaml");
  }
  autoware::test_utils::updateNodeOptions(o, files);
  return o;
}

PredictedObject make_object(
  const geometry_msgs::msg::Pose & on_path, const double lateral, const uint8_t label,
  const double length = 4.6, const double width = 1.85)
{
  PredictedObject o;
  o.object_id = autoware_utils::generate_uuid();
  o.existence_probability = 1.0;
  Label c;
  c.label = label;
  c.probability = 1.0;
  o.classification = {c};
  o.kinematics.initial_pose_with_covariance.pose =
    autoware_utils::calc_offset_pose(on_path, 0.0, lateral, 0.0);
  o.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  o.shape.dimensions.x = length;
  o.shape.dimensions.y = width;
  o.shape.dimensions.z = 1.5;
  autoware_perception_msgs::msg::PredictedPath p;
  p.confidence = 1.0;
  p.time_step.nanosec = 500000000;
  p.path.assign(21, o.kinematics.initial_pose_with_covariance.pose);
  o.kinematics.predicted_paths = {p};
  return o;
}

class OppositeSideRetry : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (dir().empty()) GTEST_SKIP() << "ASAN_TEST_DIR is not set";
    rclcpp::init(0, nullptr);
    map_ = autoware::test_utils::make_map_bin_msg(dir() + "map.osm");
    ASSERT_FALSE(map_.data.empty());
  }
  void TearDown() override
  {
    if (rclcpp::ok()) rclcpp::shutdown();
  }

  // route which consists of one lane. (optionally with its right neighbor as a primitive.)
  LaneletRoute make_route(const int64_t id, const std::vector<int64_t> & others = {})
  {
    auto rh = std::make_shared<route_handler::RouteHandler>(map_);
    const auto lane = rh->getLaneletsFromId(id);
    const double len = lanelet::geometry::length2d(lane);
    const auto path = rh->getCenterLinePath({lane}, 0.0, len);
    LaneletRoute r;
    r.header.frame_id = "map";
    r.start_pose = path.points.at(path.points.size() / 10).point.pose;
    r.goal_pose = path.points.at(path.points.size() - 2).point.pose;
    autoware_planning_msgs::msg::LaneletSegment s;
    s.preferred_primitive.id = id;
    s.preferred_primitive.primitive_type = "lane";
    s.primitives = {s.preferred_primitive};
    for (const auto o : others) {
      auto p = s.preferred_primitive;
      p.id = o;
      s.primitives.push_back(p);
    }
    r.segments = {s};
    return r;
  }

  void setup(const int64_t id, const std::vector<int64_t> & others = {})
  {
    node_ = std::make_shared<rclcpp::Node>("param_node", options());
    parameters_ = std::make_shared<AvoidanceParameters>(getParameter(node_.get()));
    planner_data_ = std::make_shared<PlannerData>();
    planner_data_->init_parameters(*node_);
    planner_data_->route_handler = std::make_shared<route_handler::RouteHandler>(map_);
    planner_data_->route_handler->setRoute(make_route(id, others));
    const auto lane = planner_data_->route_handler->getLaneletsFromId(id);
    const double len = lanelet::geometry::length2d(lane);
    data_ = AvoidancePlanningData();
    data_.current_lanelets = {lane};
    data_.extend_lanelets = {lane};
    data_.reference_path_rough = utils::resamplePathWithSpline(
      planner_data_->route_handler->getCenterLinePath({lane}, 0.0, len), 1.0);
    data_.reference_path = utils::resamplePathWithSpline(data_.reference_path_rough, 0.3);
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->pose.pose = at(0.15);
    planner_data_->self_odometry = odom;
    // same as StaticObstacleAvoidanceModule::fillFundamentalData
    std::vector<DrivableLanes> lanes{
      soa::generateExpandedDrivableLanes(lane, planner_data_, parameters_->use_lane_type)};
    auto tmp = data_.reference_path_rough;
    const auto cut = utils::cutOverlappedLanes(tmp, lanes);
    for (const bool is_left : {true, false}) {
      (is_left ? data_.left_bound : data_.right_bound) = utils::calcBound(
        data_.reference_path_rough, planner_data_, cut, true, parameters_->use_intersection_areas,
        parameters_->use_freespace_areas, is_left);
    }
  }

  geometry_msgs::msg::Pose at(const double ratio) const
  {
    const auto & pts = data_.reference_path.points;
    return pts.at(static_cast<size_t>(ratio * (pts.size() - 1))).point.pose;
  }

  // overwrite the bounds with lines parallel to the path.
  void set_bounds(const double left, const double right)
  {
    data_.left_bound.clear();
    data_.right_bound.clear();
    for (const auto & p : data_.reference_path.points) {
      data_.left_bound.push_back(
        autoware_utils::calc_offset_pose(p.point.pose, 0.0, left, 0.0).position);
      data_.right_bound.push_back(
        autoware_utils::calc_offset_pose(p.point.pose, 0.0, -right, 0.0).position);
    }
  }

  // same as StaticObstacleAvoidanceModule::createObjectData
  ObjectData create(const PredictedObject & object) const
  {
    ObjectData o{};
    o.object = object;
    o.distance_factor = 1.0;
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const auto idx =
      autoware::motion_utils::findNearestIndex(data_.reference_path.points, pose.position);
    const auto closest = data_.reference_path.points.at(idx).point.pose;
    soa::fillObjectEnvelopePolygon(o, {}, closest, parameters_);
    o.direction = autoware_utils::calc_lateral_deviation(closest, pose.position) > 0.0
                    ? Direction::LEFT
                    : Direction::RIGHT;
    o.init_pose = pose;
    o.stop_time = 10.0;
    return o;
  }

  void filter(const std::vector<PredictedObject> & objects)
  {
    data_.target_objects.clear();
    data_.other_objects.clear();
    ObjectDataArray array;
    for (const auto & o : objects) array.push_back(create(o));
    soa::filterTargetObjects(array, data_, 150.0, planner_data_, parameters_);
    soa::updateRoadShoulderDistance(data_, planner_data_, parameters_);
  }

  double shift(const ObjectData & o) const
  {
    helper::static_obstacle_avoidance::AvoidanceHelper helper(parameters_);
    helper.setData(planner_data_);
    return helper.getShiftLength(o, soa::isOnRight(o), o.avoid_margin.value());
  }

  // clearance between the ego body and the object body / the drivable bound after the shift.
  void expect_clear(
    const ObjectData & o, const double lateral, const double width, const double left,
    const double right, const double hard_margin)
  {
    const auto s = shift(o);
    const auto to_object = std::abs(s - lateral) - 0.5 * width - 0.5 * kTruckWidth;
    EXPECT_GE(to_object, hard_margin - 1e-3) << "shift " << s;
    EXPECT_GE(left - (s + 0.5 * kTruckWidth), kDrivableBoundMargin - 1e-3) << "shift " << s;
    EXPECT_GE((s - 0.5 * kTruckWidth) + right, kDrivableBoundMargin - 1e-3) << "shift " << s;
  }

  autoware_map_msgs::msg::LaneletMapBin map_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<AvoidanceParameters> parameters_;
  std::shared_ptr<PlannerData> planner_data_;
  AvoidancePlanningData data_;
};

// ---- filtering with explicit space. lane 109 doesn't have any neighbor lane. ----
TEST_F(OppositeSideRetry, ObjectRightSpaceOnlyRight)
{
  setup(109);
  for (const auto label : {Label::CAR, Label::TRUCK, Label::UNKNOWN}) {
    for (const double lateral : {-0.05, -0.4, -0.8}) {
      SCOPED_TRACE("label " + std::to_string(label) + " lateral " + std::to_string(lateral));
      set_bounds(1.83, 6.43);
      filter({make_object(at(0.5), lateral, label)});
      ASSERT_EQ(data_.target_objects.size(), 1U);
      const auto & o = data_.target_objects.front();
      ASSERT_TRUE(o.avoid_margin.has_value());
      EXPECT_EQ(o.direction, Direction::LEFT);  // = pass on the right
      EXPECT_LT(shift(o), 0.0);
      expect_clear(
        o, lateral, 1.85, 1.83, 6.43, parameters_->object_parameters.at(label).lateral_hard_margin);
    }
  }
}

TEST_F(OppositeSideRetry, ObjectLeftSpaceOnlyRight)
{
  setup(109);
  set_bounds(1.83, 6.43);
  filter({make_object(at(0.5), 0.4, Label::CAR)});
  ASSERT_EQ(data_.target_objects.size(), 1U);
  const auto & o = data_.target_objects.front();
  ASSERT_TRUE(o.avoid_margin.has_value());
  EXPECT_EQ(o.direction, Direction::LEFT);
  EXPECT_LT(shift(o), 0.0);
  expect_clear(o, 0.4, 1.85, 1.83, 6.43, 0.2);
}

TEST_F(OppositeSideRetry, ObjectLeftSpaceOnlyLeft)
{
  setup(109);
  set_bounds(6.43, 1.83);
  filter({make_object(at(0.5), 0.4, Label::CAR)});
  ASSERT_EQ(data_.target_objects.size(), 1U);
  const auto & o = data_.target_objects.front();
  ASSERT_TRUE(o.avoid_margin.has_value());
  EXPECT_EQ(o.direction, Direction::RIGHT);
  EXPECT_GT(shift(o), 0.0);
  expect_clear(o, 0.4, 1.85, 6.43, 1.83, 0.2);
}

TEST_F(OppositeSideRetry, NoSpaceMustRefuse)
{
  setup(109);
  for (const double lateral : {-0.4, 0.4}) {
    set_bounds(1.83, 1.83);
    filter({make_object(at(0.5), lateral, Label::CAR)});
    for (const auto & o : data_.target_objects) {
      EXPECT_FALSE(o.avoid_margin.has_value());
      EXPECT_EQ(o.direction, lateral > 0.0 ? Direction::LEFT : Direction::RIGHT);
      EXPECT_EQ(o.overhang_points.front().first > 0.0, lateral < 0.0);  // original side is kept
    }
  }
}

TEST_F(OppositeSideRetry, NoSpaceBoundary)
{
  setup(109);
  // object edge -> bound has to be 0.3 + 2.3263 + 0.2 + envelope 0.1 (car at -0.4: right edge -1.325)
  set_bounds(1.83, 1.325 + 2.9263 - 0.02);
  filter({make_object(at(0.5), -0.4, Label::CAR)});
  ASSERT_EQ(data_.target_objects.size(), 1U);
  EXPECT_FALSE(data_.target_objects.front().avoid_margin.has_value());
  set_bounds(1.83, 1.325 + 2.9263 + 0.02);
  filter({make_object(at(0.5), -0.4, Label::CAR)});
  ASSERT_EQ(data_.target_objects.size(), 1U);
  EXPECT_TRUE(data_.target_objects.front().avoid_margin.has_value());
}

TEST_F(OppositeSideRetry, BothSidesUnchanged)
{
  setup(109);
  for (const double lateral : {-0.4, 0.4}) {
    set_bounds(6.43, 6.43);
    filter({make_object(at(0.5), lateral, Label::CAR)});
    ASSERT_EQ(data_.target_objects.size(), 1U);
    const auto & o = data_.target_objects.front();
    ASSERT_TRUE(o.avoid_margin.has_value());
    EXPECT_EQ(o.direction, lateral > 0.0 ? Direction::LEFT : Direction::RIGHT);
    EXPECT_NEAR(shift(o), lateral > 0.0 ? 0.4 - 1.025 - 1.8632 : -0.4 + 1.025 + 1.8632, 0.02);
  }
}

TEST_F(OppositeSideRetry, RequiredShiftOverLimitMustRefuse)
{
  setup(109);
  parameters_->max_right_shift_length = 2.0;  // needed: 1.425 + 1.363
  set_bounds(1.83, 6.43);
  filter({make_object(at(0.5), -0.4, Label::CAR)});
  ASSERT_EQ(data_.target_objects.size(), 1U);
  EXPECT_FALSE(data_.target_objects.front().avoid_margin.has_value());
}

TEST_F(OppositeSideRetry, OccupiedPassingSideMustRefuse)
{
  setup(109);
  set_bounds(1.83, 6.43);
  filter({make_object(at(0.5), -0.4, Label::CAR), make_object(at(0.5), -3.2, Label::CAR)});
  const auto & id0 = data_.target_objects.front();
  EXPECT_FALSE(id0.avoid_margin.has_value() && id0.direction == Direction::LEFT);
}

TEST_F(OppositeSideRetry, PedestrianUnchanged)
{
  setup(109);
  set_bounds(1.83, 6.43);
  filter({make_object(at(0.5), -0.6, Label::PEDESTRIAN, 0.6, 0.6)});
  for (const auto & o : data_.target_objects) EXPECT_EQ(o.direction, Direction::RIGHT);
}

// ---- bounds generated from the V7 map ----
TEST_F(OppositeSideRetry, RealMapHatchedOnlyLane109)
{
  setup(109);
  for (const double lateral : {0.4, -0.4}) {
    filter({make_object(at(0.5), lateral, Label::CAR)});
    ASSERT_EQ(data_.target_objects.size(), 1U) << lateral;
    const auto & o = data_.target_objects.front();
    RecordProperty("space", std::to_string(o.to_road_shoulder_distance));
    std::cout << "lane 109 lateral " << lateral << " space " << o.to_road_shoulder_distance
              << " margin " << o.avoid_margin.value_or(-1.0) << std::endl;
    ASSERT_TRUE(o.avoid_margin.has_value()) << lateral;
    EXPECT_LT(shift(o), 0.0);
  }
}

TEST_F(OppositeSideRetry, RealMapRightLane44)
{
  setup(44);
  for (const double lateral : {0.4, -0.4}) {
    filter({make_object(at(0.5), lateral, Label::CAR)});
    for (const auto & o : data_.other_objects) {
      std::cout << "lane 44 lateral " << lateral << " filtered out, info "
                << static_cast<int>(o.info) << " (IS_NOT_PARKING_OBJECT = "
                << static_cast<int>(ObjectInfo::IS_NOT_PARKING_OBJECT) << ")" << std::endl;
    }
    ASSERT_EQ(data_.target_objects.size(), 1U) << lateral;
    const auto & o = data_.target_objects.front();
    std::cout << "lane 44 lateral " << lateral << " space " << o.to_road_shoulder_distance
              << " margin " << o.avoid_margin.value_or(-1.0) << std::endl;
    ASSERT_TRUE(o.avoid_margin.has_value()) << lateral;
    EXPECT_LT(shift(o), 0.0);
  }
}

// ---- whole behavior_path_planner node with the V7 map, vehicle and parameters ----
class OppositeSideRetryNode : public OppositeSideRetry
{
protected:
  // returns lateral offset of the output path beside the object.
  std::optional<double> run(const int64_t id, const double lateral, const uint8_t label)
  {
    setup(id);
    auto manager = generateTestManager();
    auto target = std::make_shared<BehaviorPathPlannerNode>(
      options({"autoware::behavior_path_planner::StaticObstacleAvoidanceModuleManager"}));
    publishMandatoryTopics(manager, target);
    manager->publishInput(target, "behavior_path_planner/input/vector_map", map_);
    autoware_internal_planning_msgs::msg::PathWithLaneId::ConstSharedPtr path;
    const auto sub =
      manager->getTestNode()->create_subscription<autoware_internal_planning_msgs::msg::PathWithLaneId>(
        "behavior_path_planner/output/path", rclcpp::QoS{10},
        [&](const autoware_internal_planning_msgs::msg::PathWithLaneId::ConstSharedPtr m) {
          path = m;
        });
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "map";
    odom.pose.pose = at(0.15);
    odom.twist.twist.linear.x = 3.0;
    manager->publishInput(target, "behavior_path_planner/input/odometry", odom, 1);
    manager->publishInput(target, "behavior_path_planner/input/route", make_route(id), 1);
    PredictedObjects objects;
    objects.header.frame_id = "map";
    objects.objects = {make_object(at(0.6), lateral, label)};
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(9);
    while (std::chrono::steady_clock::now() < end) {
      objects.header.stamp = target->now();
      odom.header.stamp = target->now();
      manager->publishInput(target, "behavior_path_planner/input/odometry", odom, 1);
      manager->publishInput(target, "behavior_path_planner/input/perception", objects, 1);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (!path || path->points.size() < 5) return std::nullopt;
    const auto & p = at(0.6);
    const auto idx = autoware::motion_utils::findNearestSegmentIndex(path->points, p.position);
    const auto d = autoware::motion_utils::calcLateralOffset(path->points, p.position, idx);
    std::cout << "[e2e] lane " << id << " object " << lateral << " label " << int(label)
              << " path offset beside object " << -d << std::endl;
    return -d;
  }
};

TEST_F(OppositeSideRetryNode, Lane109ObjectRight)
{
  const auto r = run(109, -0.4, Label::CAR);
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(*r, -2.7);
}
TEST_F(OppositeSideRetryNode, Lane109ObjectRightUnknown)
{
  const auto r = run(109, -0.4, Label::UNKNOWN);
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(*r, -2.2);
}
TEST_F(OppositeSideRetryNode, Lane109ObjectLeft)
{
  const auto r = run(109, 0.4, Label::CAR);
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(*r, -1.8);
}
TEST_F(OppositeSideRetryNode, Lane44ObjectRight)
{
  const auto r = run(44, -0.4, Label::CAR);
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(*r, -2.7);
}
}  // namespace autoware::behavior_path_planner
