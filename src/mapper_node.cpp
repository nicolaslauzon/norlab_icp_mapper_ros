#include "NodeParameters.h"
#include "BenchCloud.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/empty.hpp>
#include <norlab_icp_mapper/ImuMeasurement.h>
#include <norlab_icp_mapper/StampedState.h>
#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <fstream>
#include <thread>

class MapperNode : public rclcpp::Node
{
public:
    MapperNode():
            Node("mapper_node")
    {
        params = std::unique_ptr<NodeParameters>(new NodeParameters(*this));

        mapper = std::unique_ptr<norlab_icp_mapper::Mapper>(new norlab_icp_mapper::Mapper(params->inputFiltersConfig, params->icpConfig,
                                                                                          params->mapPostFiltersConfig, params->mapUpdateCondition,
                                                                                          params->mapUpdateOverlap, params->mapUpdateDelay,
                                                                                          params->mapUpdateDistance, params->minDistNewPoint,
                                                                                          params->sensorMaxRange, params->priorDynamic, params->thresholdDynamic,
                                                                                          params->beamHalfAngle, params->epsilonA, params->epsilonD, params->alpha,
                                                                                          params->beta, params->is3D, params->computeProbDynamic,
                                                                                          params->isMapping, params->saveMapCellsOnHardDrive, params->imuToLidar,
                                                                                          params->reconstructContinuousTrajectory, params->linearVelocityNoise));

        transformation = PM::get().TransformationRegistrar.create("RigidTransformation");
        robotToMap = PM::Matrix::Identity(4, 4);
        sensorVelocity = Eigen::Matrix<float, 3, 1>::Zero();
        initialRobotPoseIsSet.store(false);

        odomPublisher = this->create_publisher<nav_msgs::msg::Odometry>("icp_odom", rclcpp::QoS(1000).reliable());
        registeredScanPublisher = this->create_publisher<sensor_msgs::msg::PointCloud2>("registered_scan", rclcpp::QoS(1000).reliable());

        imuCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions imuSubscriptionOptions;
        imuSubscriptionOptions.callback_group = imuCallbackGroup;
        imuSubscription = this->create_subscription<sensor_msgs::msg::Imu>("imu_in", rclcpp::QoS(10000).reliable(),
                                                                           std::bind(&MapperNode::imuCallback, this, std::placeholders::_1), imuSubscriptionOptions);

        pointCloudCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions pointCloudSubscriptionOptions;
        pointCloudSubscriptionOptions.callback_group = pointCloudCallbackGroup;
        pointCloud2Subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>("points_in", rclcpp::QoS(10).reliable(),
                                                                                           std::bind(&MapperNode::pointCloud2Callback, this, std::placeholders::_1),
                                                                                           pointCloudSubscriptionOptions);

        endSubscription = this->create_subscription<std_msgs::msg::Empty>("end_in", rclcpp::QoS(10).reliable(),
                                                                          std::bind(&MapperNode::endCallback, this, std::placeholders::_1));
    }

private:
    typedef PointMatcher<float> PM;

    std::unique_ptr<NodeParameters> params;
    std::unique_ptr<norlab_icp_mapper::Mapper> mapper;
    std::shared_ptr<PM::Transformation> transformation;
    std::vector<StampedState> imuTrajectory;
    PM::TransformationParameters robotToMap;
    std::atomic_bool initialRobotPoseIsSet;
    Eigen::Matrix<float, 3, 1> sensorVelocity;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPublisher;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr registeredScanPublisher;
    rclcpp::CallbackGroup::SharedPtr imuCallbackGroup;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSubscription;
    rclcpp::CallbackGroup::SharedPtr pointCloudCallbackGroup;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointCloud2Subscription;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr endSubscription;
    std::mutex imuMeasurementsLock;
    std::list<sensor_msgs::msg::Imu> imuMeasurements;

    void saveMap(const std::string& mapFileName)
    {
        RCLCPP_INFO(this->get_logger(), "Saving map to %s", mapFileName.c_str());
        mapper->getMap().save(mapFileName);
    }

    void appendToImuTrajectory(const std::vector<StampedState>& intraScanLidarTrajectory, const PM::TransformationParameters& imuToLidar,
                               const std::vector<ImuMeasurement>& intraScanImuMeasurements)
    {
        for(unsigned int i = 0; i < intraScanLidarTrajectory.size(); ++i)
        {
            Eigen::Matrix<float, 4, 4> currentLidarPose = intraScanLidarTrajectory[i].pose;
            Eigen::Matrix<float, 3, 1> currentLidarLinearVelocity = intraScanLidarTrajectory[i].velocity;
            Eigen::Matrix<float, 4, 4> currentImuPose = currentLidarPose * imuToLidar;
            ImuMeasurement currentImuMeasurement;
            if(i < intraScanLidarTrajectory.size() - 1)
            {
                currentImuMeasurement = intraScanImuMeasurements[i];
            }
            else
            {
                currentImuMeasurement = intraScanImuMeasurements[intraScanImuMeasurements.size() - 1];
            }
            Eigen::Matrix<float, 3, 1> currentAngularVelocity = currentImuPose.topLeftCorner<3, 3>() * currentImuMeasurement.angularVelocity;
            Eigen::Matrix<float, 3, 1> currentImuLeverArm = currentImuPose.topRightCorner<3, 1>() - currentLidarPose.topRightCorner<3, 1>();
            Eigen::Matrix<float, 3, 1> currentImuLinearVelocity = currentLidarLinearVelocity + currentAngularVelocity.cross(currentImuLeverArm);

            imuTrajectory.push_back({intraScanLidarTrajectory[i].timeStamp, currentImuPose, currentImuLinearVelocity});
        }
    }

    void saveTrajectory(const std::string& trajectoryFileName)
    {
        RCLCPP_INFO(this->get_logger(), "Saving trajectory to %s", trajectoryFileName.c_str());
        std::ofstream trajectoryFile(trajectoryFileName);
        trajectoryFile << "timestamp,t00,t01,t02,t03,t10,t11,t12,t13,t20,t21,t22,t23,t30,t31,t32,t33,v0,v1,v2" << std::endl;
        for(const StampedState& state: imuTrajectory)
        {
            trajectoryFile << state.timeStamp.time_since_epoch().count() << "," << state.pose(0, 0) << "," << state.pose(0, 1) << "," << state.pose(0, 2) << "," << state.pose(0, 3)
                           << "," << state.pose(1, 0) << "," << state.pose(1, 1) << "," << state.pose(1, 2) << "," << state.pose(1, 3)
                           << "," << state.pose(2, 0) << "," << state.pose(2, 1) << "," << state.pose(2, 2) << "," << state.pose(2, 3)
                           << "," << state.pose(3, 0) << "," << state.pose(3, 1) << "," << state.pose(3, 2) << "," << state.pose(3, 3)
                           << "," << state.velocity(0) << "," << state.velocity(1) << "," << state.velocity(2) << std::endl;
        }
        trajectoryFile.close();
    }

    void endCallback(const std_msgs::msg::Empty&)
    {
        if(!params->finalMapFileName.empty())
        {
            saveMap(params->finalMapFileName);
        }
        if(!params->finalTrajectoryFileName.empty())
        {
            saveTrajectory(params->finalTrajectoryFileName);
        }
        rclcpp::shutdown();
    }

    Eigen::Vector3f findOrthogonalVector(const Eigen::Vector3f& vector)
    {
        return Eigen::Vector3f(vector(1) + vector(2), vector(2) - vector(0), -vector(0) - vector(1));
    }

    void imuCallback(const sensor_msgs::msg::Imu& msg)
    {
        imuMeasurementsLock.lock();
        imuMeasurements.emplace_back(msg);
        imuMeasurementsLock.unlock();

        if(!initialRobotPoseIsSet.load())
        {
            Eigen::Vector3f linearAcceleration(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
            Eigen::Matrix3f mapToImuOrientation;
            mapToImuOrientation.col(2) = linearAcceleration.normalized();
            mapToImuOrientation.col(1) = findOrthogonalVector(mapToImuOrientation.col(2)).normalized();
            mapToImuOrientation.col(0) = mapToImuOrientation.col(1).cross(mapToImuOrientation.col(2)).normalized();
            robotToMap = Eigen::Matrix4f::Identity();
            robotToMap.topLeftCorner<3, 3>() = mapToImuOrientation.inverse();
            initialRobotPoseIsSet.store(true);
        }
    }

    nav_msgs::msg::Odometry odometryMessage(const PM::TransformationParameters& imuToMap, int64_t stampNs) const
    {
        const Eigen::Quaternionf orientation(imuToMap.topLeftCorner<3, 3>());
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = rclcpp::Time(stampNs);
        msg.header.frame_id = "world";
        msg.child_frame_id = "imu";
        msg.pose.pose.position.x = imuToMap(0, 3);
        msg.pose.pose.position.y = imuToMap(1, 3);
        msg.pose.pose.position.z = imuToMap(2, 3);
        msg.pose.pose.orientation.x = orientation.x();
        msg.pose.pose.orientation.y = orientation.y();
        msg.pose.pose.orientation.z = orientation.z();
        msg.pose.pose.orientation.w = orientation.w();
        return msg;
    }

    void gotInput(const bench_cloud::Scan& scan)
    {
        while(!initialRobotPoseIsSet.load())
        {
            std::this_thread::sleep_for(std::chrono::duration<float>(0.1));
        }

        const rclcpp::Time timeStampAtStartOfScan(scan.startNs, RCL_ROS_TIME);
        const rclcpp::Time timeStampAtEndOfScan(scan.endNs, RCL_ROS_TIME);

        imuMeasurementsLock.lock();
        rclcpp::Time latestImuMeasurementTime = imuMeasurements.back().header.stamp;
        imuMeasurementsLock.unlock();
        while(rclcpp::ok() && latestImuMeasurementTime < timeStampAtEndOfScan)
        {
            this->get_clock()->sleep_for(rclcpp::Duration(std::chrono::milliseconds(10)));
            imuMeasurementsLock.lock();
            latestImuMeasurementTime = imuMeasurements.back().header.stamp;
            imuMeasurementsLock.unlock();
        }

        std::vector<ImuMeasurement> cloudImuMeasurements; // contains the IMU measurements ranging from just before this cloud to just before its last point
        imuMeasurementsLock.lock();
        while(imuMeasurements.size() >= 2 && rclcpp::Time((++imuMeasurements.begin())->header.stamp) <= timeStampAtStartOfScan)
        {
            imuMeasurements.pop_front();
        }
        for(auto it = imuMeasurements.begin(); it != imuMeasurements.end(); it++)
        {
            if(rclcpp::Time(it->header.stamp) < timeStampAtEndOfScan)
            {
                cloudImuMeasurements.push_back({std::chrono::time_point<std::chrono::steady_clock>(std::chrono::nanoseconds(rclcpp::Time(it->header.stamp).nanoseconds())),
                                                Eigen::Matrix<float, 3, 1>(it->angular_velocity.x, it->angular_velocity.y, it->angular_velocity.z),
                                                Eigen::Matrix<float, 3, 1>(it->linear_acceleration.x, it->linear_acceleration.y, it->linear_acceleration.z),
                                                (Eigen::Matrix<float, 3, 3>()
                                                        << it->angular_velocity_covariance[0], it->angular_velocity_covariance[1], it->angular_velocity_covariance[2],
                                                        it->angular_velocity_covariance[3], it->angular_velocity_covariance[4], it->angular_velocity_covariance[5],
                                                        it->angular_velocity_covariance[6], it->angular_velocity_covariance[7], it->angular_velocity_covariance[8]).finished()});
            }
        }
        imuMeasurementsLock.unlock();

        if(cloudImuMeasurements.size() == 0)
        {
            return;
        }

        const PM::TransformationParameters sensorToRobot = params->imuToLidar.inverse();
        PM::TransformationParameters sensorToMapAtStartOfScan = robotToMap * sensorToRobot;

        try
        {
            mapper->processInput(scan.points, sensorToMapAtStartOfScan, sensorVelocity, cloudImuMeasurements,
                                 std::chrono::time_point<std::chrono::steady_clock>(std::chrono::nanoseconds(scan.startNs)),
                                 std::chrono::time_point<std::chrono::steady_clock>(std::chrono::nanoseconds(scan.endNs)));
        }
        catch(const PM::ConvergenceError& convergenceError)
        {
            RCLCPP_ERROR(this->get_logger(), "Unable to process input: %s", convergenceError.what());
            throw;
        }
        const PM::TransformationParameters& sensorToMapAtEndOfScan = mapper->getPose();
        sensorVelocity = mapper->getVelocity();

        robotToMap = transformation->correctParameters(sensorToMapAtEndOfScan * sensorToRobot.inverse());

        appendToImuTrajectory(mapper->getIntraScanTrajectory(), params->imuToLidar, cloudImuMeasurements);

        odomPublisher->publish(odometryMessage(robotToMap, scan.endNs));
        registeredScanPublisher->publish(bench_cloud::registeredScanMessage(mapper->getDeskewedInput(), scan.endNs, "world"));
    }

    void pointCloud2Callback(const sensor_msgs::msg::PointCloud2& cloudMsgIn)
    {
        gotInput(bench_cloud::scanFromMessage(cloudMsgIn));
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = std::make_shared<MapperNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
