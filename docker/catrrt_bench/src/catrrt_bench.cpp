// Headless benchmark for CAT-RRT (replication helper, not part of upstream).
// Follows src/tacbot/src/generate_contact_plan.cpp (same ContactPlanner,
// MyMoveitContext and OMPL planners) but runs N trials per planner on one
// obstacle scene and measures the paper's metrics (success, planning time,
// end-effector path length, per-link penetration depth with Bullet).
//
// Params (private, ~): planners (comma list of NAME:OBJECTIVE), scene (int),
// trials (int), time (double s), csv (output file).
#include <moveit/collision_detection_bullet/collision_detector_allocator_bullet.h>
#include <moveit/planning_scene/planning_scene.h>

#include <fstream>
#include <sstream>

#include "contact_planner.h"
#include "my_moveit_context.h"
#include "utilities.h"

using namespace tacbot;

static std::vector<std::pair<Eigen::Vector3d, double>> sceneSpheres(int opt) {
  // copied from ContactPlanner::setObstacleScene (contact_planner.cpp)
  std::vector<std::pair<Eigen::Vector3d, double>> s;
  switch (opt) {
    case 1:
      s.push_back({Eigen::Vector3d{0.5, 0.0, 0.6}, 0.1});
      break;
    case 2:
      s.push_back({Eigen::Vector3d{0.45, -0.4, 0.6}, 0.1});
      break;
    case 3:
      s.push_back({Eigen::Vector3d{0.4, 0.0, 0.6}, 0.1});
      s.push_back({Eigen::Vector3d{0.5, -0.5, 0.5}, 0.1});
      s.push_back({Eigen::Vector3d{-0.1, -0.15, 0.6}, 0.1});
      break;
    case 4:
      s.push_back({Eigen::Vector3d{0.40, 0.0, 0.6}, 0.1});
      s.push_back({Eigen::Vector3d{-0.2, 0.0, 0.5}, 0.1});
      s.push_back({Eigen::Vector3d{0.15, 0.2, 0.7}, 0.1});
      break;
  }
  return s;
}

static int linkIdx(const std::string& n) {
  // panda_link1..7 -> 1..7, hand/fingers/link8 -> 8 (paper's L1..L8)
  if (n.rfind("panda_link", 0) == 0) {
    int i = std::atoi(n.substr(10).c_str());
    return std::min(i, 8);
  }
  if (n.find("hand") != std::string::npos ||
      n.find("finger") != std::string::npos)
    return 8;
  return -1;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "catrrt_bench");
  ros::AsyncSpinner spinner(1);
  spinner.start();
  ros::NodeHandle pnh("~");

  std::string planners_s, csv;
  int scene = 3, trials = 3;
  double tmax = 60.0;
  pnh.param<std::string>("planners", planners_s,
                         "ContactTRRTDuo:FieldAlign,RRTstar:FieldMagnitude,"
                         "BITstar:FieldMagnitude");
  pnh.param("scene", scene, 3);
  pnh.param("trials", trials, 3);
  pnh.param("time", tmax, 60.0);
  pnh.param<std::string>("csv", csv, "/tmp/catrrt_bench.csv");

  std::shared_ptr<ContactPlanner> planner = std::make_shared<ContactPlanner>();
  planner->init();
  planner->setObstacleScene(scene);
  planner->setGoalState(1);
  planner->contact_perception_->init();

  // Scene used only for measuring penetration: current scene + spheres.
  planning_scene::PlanningScenePtr meas_scene =
      planning_scene::PlanningScene::clone(
          planning_scene_monitor::LockedPlanningSceneRO(
              planner->getPlanningSceneMonitor()));
  meas_scene->getWorldNonConst()->clearObjects();
  int k = 0;
  for (auto& sp : sceneSpheres(scene)) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = sp.first;
    meas_scene->getWorldNonConst()->addToObject(
        "sphere_" + std::to_string(k++),
        std::make_shared<shapes::Sphere>(sp.second), pose);
  }
  meas_scene->addCollisionDetector(
      collision_detection::CollisionDetectorAllocatorBullet::create());
  meas_scene->setActiveCollisionDetector("Bullet");

  std::ofstream out(csv, std::ios::app);
  std::stringstream ss(planners_s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    std::string pname = item.substr(0, item.find(':'));
    std::string oname = item.substr(item.find(':') + 1);
    for (int t = 0; t < trials; ++t) {
      planner->setPlannerName(pname);
      planner->setObjectiveName(oname);
      auto context = std::make_shared<MyMoveitContext>(
          planner->getPlanningSceneMonitor(), planner->getRobotModel());
      context->setSimplifySolution(false);
      planning_interface::MotionPlanRequest req;
      planning_interface::MotionPlanResponse res;
      planner->setCurToStartState(req);
      req.goal_constraints.push_back(planner->createJointGoal());
      req.group_name = planner->getGroupName();
      req.allowed_planning_time = tmax;
      req.planner_id = context->getPlannerId();
      req.max_acceleration_scaling_factor = 0.5;
      req.max_velocity_scaling_factor = 0.5;
      context->createPlanningContext(req);
      planner->setPlanningContext(context->getPlanningContext());
      planner->changePlanner();
      ros::WallTime t0 = ros::WallTime::now();
      bool ok = planner->generatePlan(res) &&
                res.error_code_.val == res.error_code_.SUCCESS;
      double wall = (ros::WallTime::now() - t0).toSec();
      double pl = 0;
      std::vector<double> depth(9, 0.0);  // max depth per link [m]
      std::size_t n = 0;
      if (ok) {
        const auto& traj = *res.trajectory_;
        n = traj.getWayPointCount();
        Eigen::Vector3d prev;
        for (std::size_t i = 0; i < n; ++i) {
          const moveit::core::RobotState& st = traj.getWayPoint(i);
          Eigen::Vector3d p = st.getGlobalLinkTransform("panda_link8").translation();
          if (i > 0) pl += (p - prev).norm();
          prev = p;
          collision_detection::CollisionRequest creq;
          creq.contacts = true;
          creq.max_contacts = 50;
          creq.max_contacts_per_pair = 1;
          collision_detection::CollisionResult cres;
          meas_scene->getCollisionEnvUnpadded()->checkRobotCollision(
              creq, cres, st);
          for (auto& c : cres.contacts)
            for (auto& sc : c.second) {
              if (std::abs(sc.depth) > 1000) continue;
              std::string rob = sc.body_type_1 ==
                                        collision_detection::BodyTypes::ROBOT_LINK
                                    ? sc.body_name_1
                                    : sc.body_name_2;
              int li = linkIdx(rob);
              if (li >= 0) depth[li] = std::max(depth[li], std::abs(sc.depth));
            }
        }
      }
      std::stringstream line;
      line << pname << "," << oname << "," << scene << "," << t << "," << ok
           << "," << (ok ? res.planning_time_ : wall) << "," << pl << "," << n;
      for (int l = 1; l <= 8; ++l) line << "," << depth[l] * 1000.0;
      out << line.str() << std::endl;
      std::cout << "[bench] " << line.str() << std::endl;
    }
  }
  std::cout << "[bench] done" << std::endl;
  ros::shutdown();
  return 0;
}
