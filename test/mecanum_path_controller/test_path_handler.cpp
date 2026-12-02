#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <cstddef>
#include <memory>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include "edu_fleet/mecanum_path_controller/costmap_handler.hpp"
#include "edu_fleet/mecanum_path_controller/path_handler.hpp"

using namespace edu_fleet;
using namespace Catch;

class test_PathHandler : public mecanum_path_controller::PathHandler {
public:
    test_PathHandler(
        std::shared_ptr<mecanum_path_controller::CostmapHandler> costmap_handler)
        : PathHandler(costmap_handler) {}

    void findNearestIndex(const geometry_msgs::msg::PoseStamped& robot_pose) {
        PathHandler::findNearestIndex(robot_pose);
    }

    void updateNearestIndex(const geometry_msgs::msg::PoseStamped& robot_pose) {
        PathHandler::updateNearestIndex(robot_pose);
    }

    geometry_msgs::msg::Point projectPoint(const geometry_msgs::msg::Point& point, size_t end_index) {
        return PathHandler::projectPoint(point, end_index);
    }

    double getProjectionFactor(const geometry_msgs::msg::Point& point, size_t end_index) {
        return PathHandler::getProjectionFactor(point, end_index);
    }

    double getAngleError(const geometry_msgs::msg::PoseStamped& robot_pose) {
        return PathHandler::getAngleError(robot_pose);
    }

    size_t getMaxIndex()
    {
        return max_index_;
    }
    size_t getNearestIndex()
    {
        return nearest_index_;
    }

    bool getIndexInit()
    {
        return nearest_index_initialized_;
    }

    nav_msgs::msg::Path getPlan()
    {
        return global_plan_;
    }
};

geometry_msgs::msg::PoseStamped createPose(double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    return pose;
}

nav_msgs::msg::Path createPath(const std::vector<geometry_msgs::msg::PoseStamped>& poses) {
    nav_msgs::msg::Path path;
    path.poses = poses;
    return path;
}

geometry_msgs::msg::Point createPoint(double x, double y) {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = 0.0;
    return point;
}

TEST_CASE("distanceBetweenPoses", "[path_handler]") {
    auto pose1 = createPose(0.0, 0.0, 0.0);
    auto pose2 = createPose(1.0, 1.0, 0.0);
    auto pose3 = createPose(1.0, 1.0, 1.57);

    // regular calculation
    CHECK(mecanum_path_controller::distanceBetweenPoses(pose1, pose2) == Approx(std::sqrt(2.0)));

    // measurement with the same pose
    CHECK(mecanum_path_controller::distanceBetweenPoses(pose2, pose2) == Approx(0.0));

    // direction does not matter
    CHECK(mecanum_path_controller::distanceBetweenPoses(pose2, pose1) == Approx(mecanum_path_controller::distanceBetweenPoses(pose1, pose2)));

    // rotation does not affect distance
    CHECK(mecanum_path_controller::distanceBetweenPoses(pose2, pose3) == Approx(0.0));
}

TEST_CASE("PathHandler", "[path_handler]") {
    nav2_costmap_2d::Costmap2D costmap(10, 10, 1.0, 0.0, 0.0, 0);
    costmap.setCost(3, 1, 100);
    auto costmap_handler = std::make_shared<mecanum_path_controller::CostmapHandler>(costmap);
    test_PathHandler path_handler(costmap_handler);

    auto path0 = createPath({createPose(0.0, 0.0, 0.0)});
    auto path1 = createPath({createPose(0.0, 0.0, 0.0), createPose(1.0, 0.0, 0.0)});
    auto path2 = createPath({createPose(0.0, 0.0, 0.0), createPose(1.0, 0.0, 0.0),createPose(1.0, 1.0, 3.14), createPose(3.0, 1.0, 1.2)});
    auto path3 = createPath({createPose(0.0, 0.0, 0.0), createPose(0.0, 2.0, 0.0), createPose(1.0, 2.0, 0.0),  createPose(1.0, 0.0, 0.0)});

    SECTION("Set plan") {
        // check if empty path or single pose path throws invalid_argument exception
        CHECK_THROWS_AS(path_handler.setPlan(createPath({})), std::invalid_argument);
        CHECK_THROWS_AS(path_handler.setPlan(path0), std::invalid_argument);

        // path with 2 poses does not throw exception
        CHECK_NOTHROW(path_handler.setPlan(path1));

        CHECK_NOTHROW(path_handler.setPlan(path1));
        // check if the plan was set correctly
        CHECK(path_handler.getPlan().poses == path1.poses);
        CHECK(path_handler.getMaxIndex() == path1.poses.size()-1);
        CHECK(path_handler.getIndexInit() == false);
    }

    SECTION("find nearest index")
    {
        path_handler.setPlan(path2);
        auto robot_pose = createPose(0.0, 0.0, 0.0);
        
        // robot pose is closest to start pose
        CHECK_NOTHROW(path_handler.findNearestIndex(robot_pose));
        CHECK(path_handler.getIndexInit() == true);
        CHECK(path_handler.getNearestIndex() == 1);

        // robot pose is closest to end pose
        robot_pose = createPose(3.2, 1.0, 0.0);
        CHECK_NOTHROW(path_handler.findNearestIndex(robot_pose));
        CHECK(path_handler.getIndexInit() == true);
        CHECK(path_handler.getNearestIndex() == 3);

        //closest to start pose but next closest is in the middle of the path
        path_handler.setPlan(path3);
        robot_pose = createPose(0.2, 0.0, 0.0);
        CHECK_NOTHROW(path_handler.findNearestIndex(robot_pose));
        CHECK(path_handler.getIndexInit() == true);
        CHECK(path_handler.getNearestIndex() == 1);
    } 
    
    SECTION("get Projection Factor") {
        path_handler.setPlan(path1);
        
        // poses on the segment get projected onto themselves
        CHECK(path_handler.getProjectionFactor(createPose(0.0, 0.0, 0.0).pose.position, 1) == 0.0);
        CHECK(path_handler.getProjectionFactor(createPose(0.5, 0.0, 0.0).pose.position, 1) == 0.5);
        CHECK(path_handler.getProjectionFactor(createPose(1.0, 0.0, 0.0).pose.position, 1) == 1.0);  

        // poses off but still in bounds the segment get projected onto the closest point on the segment
        CHECK(path_handler.getProjectionFactor(createPose(0.0, 0.1, 0.0).pose.position, 1) == 0.0);
        CHECK(path_handler.getProjectionFactor(createPose(0.5, 0.1, 0.0).pose.position, 1) == 0.5);
        CHECK(path_handler.getProjectionFactor(createPose(1.0, 0.1, 0.0).pose.position, 1) == 1.0); 

        // poses outside the segment get projected outside the segment
        CHECK(path_handler.getProjectionFactor(createPose(-1.0, 0.0, 0.0).pose.position, 1) == -1.0);
        CHECK(path_handler.getProjectionFactor(createPose(6.0, 0.0, 0.0).pose.position, 1) == 6.0);
    }

    SECTION("ProjectPoint"){
        path_handler.setPlan(path1);

        // project points that are on the segment onto themselves
        CHECK(path_handler.projectPoint(createPoint(0.0, 0.0), 1) == createPoint(0.0, 0.0));
        CHECK(path_handler.projectPoint(createPoint(0.5, 0.0), 1) == createPoint(0.5, 0.0));
        CHECK(path_handler.projectPoint(createPoint(1.0, 0.0), 1) == createPoint(1.0, 0.0));

        // project points off the segment but still in bounds
        CHECK(path_handler.projectPoint(createPoint(0.0, 0.1), 1) == createPoint(0.0, 0.0));
        CHECK(path_handler.projectPoint(createPoint(0.5, 0.1), 1) == createPoint(0.5, 0.0));
        CHECK(path_handler.projectPoint(createPoint(1.0, 0.1), 1) == createPoint(1.0, 0.0));

        // project points outside the segment to outside of the segment
        CHECK(path_handler.projectPoint(createPoint(-1.0, 0.4), 1) == createPoint(-1.0, 0.0));
        CHECK(path_handler.projectPoint(createPoint(6.0, -0.2), 1) == createPoint(6.0, 0.0));
    }

    SECTION("update Nearest Index") {
        path_handler.setPlan(path2);
        path_handler.findNearestIndex(createPose(0.5, 0.0, 0.0));

        CHECK(path_handler.getNearestIndex() == 1); // initial nearest index
        path_handler.updateNearestIndex(createPose(1.0, 0, 0));
        CHECK(path_handler.getNearestIndex() == 2); // update when the end point of the segment is reached
        path_handler.updateNearestIndex(createPose(1.1, 0, 0));
        CHECK(path_handler.getNearestIndex() == 2); // should have moved to the next segment
        path_handler.updateNearestIndex(createPose(1.1, 1.1, 0));
        CHECK(path_handler.getNearestIndex() == 3); // should have moved to the next segment
        path_handler.updateNearestIndex(createPose(3.5, 1.1, 0));
        CHECK(path_handler.getNearestIndex() == 3); // cannot move any further as it is at the last segment

        // go back one segment
        path_handler.updateNearestIndex(createPose(0.9, 1.1, 0));
        CHECK(path_handler.getNearestIndex() == 2); // should have moved back to the previous segment
    }

    SECTION("getAngleError") {
        path_handler.setPlan(path2);
        path_handler.findNearestIndex(createPose(1.1, 0.5, 0.0));


        CHECK(path_handler.getNearestIndex() == 2);

        // angle error should be within [-pi, pi]
        for(double angle = -6.28; angle <= 6.28; angle += 0.1) {
            double angle_error = path_handler.getAngleError(createPose(1.0, 0.5, angle));
            CHECK(angle_error >= -3.14);
            CHECK(angle_error <= 3.14);
        }
    }

    SECTION("getLinearGoalDistance") {
        // simple path with 2 Waypoints
        path_handler.setPlan(path1);
        path_handler.findNearestIndex(createPose(0.0, 0.0, 0.0));

        CHECK(path_handler.getLinearGoalDistance(createPose(0.0, 0.0, 0.0)) == Approx(1.0));
        CHECK(path_handler.getLinearGoalDistance(createPose(0.0, 1.0, 0.0)) == Approx(1.0)); // check if robot projection is used as starting point
        CHECK(path_handler.getLinearGoalDistance(createPose(1.0, 0.0, 0.0)) == Approx(0.0));
        CHECK(path_handler.getLinearGoalDistance(createPose(2.0, 0.0, 0.0)) == Approx(1.0));


        // use path with more waypoints
        path_handler.setPlan(path2);
        path_handler.findNearestIndex(createPose(1.1, 0.5, 0.0));

        CHECK(path_handler.getLinearGoalDistance(createPose(1.1, 0.5, 0.0)) == Approx(2.5)); // distance to the last waypoint
    }

    SECTION("getGlobalError") {
        // simple path with 2 Waypoints
        path_handler.setPlan(path1);
        path_handler.findNearestIndex(createPose(0.0, 0.0, 0.0));
        CHECK(path_handler.getNearestIndex() == 1); // initial nearest index

        auto global_error = path_handler.getGlobalError(createPose(0.0, 0.0, 0.0));
        CHECK(global_error.projection.x() == Approx(0.0)); // projection component must be 0
        CHECK(global_error.projection.y() == Approx(0.0));
        CHECK(global_error.along.x() == Approx(1.0));
        CHECK(global_error.along.y() == Approx(0.0));
        CHECK(global_error.yaw == Approx(0.0));

        global_error = path_handler.getGlobalError(createPose(1.0, 1.0, 1.57));
        CHECK(global_error.projection.x() == Approx(0.0)); 
        CHECK(global_error.projection.y() == Approx(-1.0));
        CHECK(global_error.along.x() == Approx(0.0)); // along component should be 0
        CHECK(global_error.along.y() == Approx(0.0));
        CHECK(global_error.yaw == Approx(-1.57));

        global_error = path_handler.getGlobalError(createPose(2.0, 1.0, 1.57));
        CHECK(global_error.projection.x() == Approx(0.0)); 
        CHECK(global_error.projection.y() == Approx(-1.0));
        CHECK(global_error.along.x() == Approx(-1.0)); // make sure overshoot can be corrected
        CHECK(global_error.along.y() == Approx(0.0));
        CHECK(global_error.yaw == Approx(-1.57));

        // error is 0 when the goal is reached
        global_error = path_handler.getGlobalError(createPose(1.0, 0.0, 0.0));
        CHECK(global_error.projection.x() == Approx(0.0)); 
        CHECK(global_error.projection.y() == Approx(0.0));
        CHECK(global_error.along.x() == Approx(0.0));
        CHECK(global_error.along.y() == Approx(0.0));
        CHECK(global_error.yaw == Approx(0.0));

        // check if nearest index is initialized
        path_handler.setPlan(path1);
        path_handler.getGlobalError(createPose(0, 0, 0));
        CHECK(path_handler.getNearestIndex() == 1); // nearest index should be initialized after calling getGlobalError
        CHECK(path_handler.getIndexInit() == true);
    }

    SECTION("collisionLookahead") {
        path_handler.setPlan(path2);
        path_handler.findNearestIndex(createPose(1.1, 1.1, 0.0));

        double factor = path_handler.collisionLookahead(
            createPose(1.0, 1.0, 0.0),
            1.0, 
            50
        );
        CHECK(factor == Approx(1.0));

        factor = path_handler.collisionLookahead(
            createPose(1.0, 1.0, 0.0),
            5.0, 
            50
        );
        CHECK(factor == Approx(0.0));

        // no collision as cost_max is higher than the actual cost
        factor = path_handler.collisionLookahead(
            createPose(1.0, 1.0, 0.0),
            1.0, 
            101
        );
        CHECK(factor == Approx(1.0));

        factor = path_handler.collisionLookahead(
            createPose(1.0, 1.0, 0.0),
            5.0, 
            101
        );
        CHECK(factor == Approx(1.0));
    }
}

