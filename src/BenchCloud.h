#ifndef BENCH_CLOUD_H
#define BENCH_CLOUD_H

#include <pointmatcher/PointMatcher.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cmath>
#include <limits>
#include <vector>
#include <cstring>
#include <stdexcept>

namespace bench_cloud
{
typedef PointMatcher<float> PM;

struct Scan
{
    PM::DataPoints points;
    int64_t startNs;
    int64_t endNs;
};

inline const sensor_msgs::msg::PointField& findField(const sensor_msgs::msg::PointCloud2& msg, const std::string& name)
{
    for(const auto& field: msg.fields)
    {
        if(field.name == name)
        {
            return field;
        }
    }
    throw std::runtime_error("The point cloud has no field named " + name);
}

inline void requireDatatype(const sensor_msgs::msg::PointField& field, uint8_t datatype)
{
    if(field.datatype != datatype)
    {
        throw std::runtime_error("The point cloud field " + field.name + " has PointField datatype " + std::to_string(field.datatype) +
                                 ", expected " + std::to_string(datatype));
    }
}

template<typename T>
T readField(const sensor_msgs::msg::PointCloud2& msg, size_t pointIndex, const sensor_msgs::msg::PointField& field)
{
    T value;
    std::memcpy(&value, &msg.data[pointIndex * msg.point_step + field.offset], sizeof(T));
    return value;
}

inline float readIntensity(const sensor_msgs::msg::PointCloud2& msg, size_t pointIndex, const sensor_msgs::msg::PointField& field)
{
    typedef sensor_msgs::msg::PointField Field;
    switch(field.datatype)
    {
        case Field::INT8: return readField<int8_t>(msg, pointIndex, field);
        case Field::UINT8: return readField<uint8_t>(msg, pointIndex, field);
        case Field::INT16: return readField<int16_t>(msg, pointIndex, field);
        case Field::UINT16: return readField<uint16_t>(msg, pointIndex, field);
        case Field::INT32: return readField<int32_t>(msg, pointIndex, field);
        case Field::UINT32: return readField<uint32_t>(msg, pointIndex, field);
        case Field::FLOAT32: return readField<float>(msg, pointIndex, field);
        case Field::FLOAT64: return readField<double>(msg, pointIndex, field);
        default: throw std::runtime_error("The point cloud field intensity has the unknown PointField datatype " + std::to_string(field.datatype));
    }
}

inline Scan scanFromMessage(const sensor_msgs::msg::PointCloud2& msg)
{
    const auto& x = findField(msg, "x");
    const auto& y = findField(msg, "y");
    const auto& z = findField(msg, "z");
    const auto& intensity = findField(msg, "intensity");
    const auto& timestamp = findField(msg, "timestamp");
    for(const auto* coordinate: {&x, &y, &z})
    {
        requireDatatype(*coordinate, sensor_msgs::msg::PointField::FLOAT32);
    }
    requireDatatype(timestamp, sensor_msgs::msg::PointField::FLOAT64);

    const size_t pointCount = msg.width * msg.height;
    std::vector<size_t> finitePoints;
    double firstTime = std::numeric_limits<double>::infinity();
    double lastTime = -std::numeric_limits<double>::infinity();
    for(size_t i = 0; i < pointCount; ++i)
    {
        const double time = readField<double>(msg, i, timestamp);
        if(std::isfinite(readField<float>(msg, i, x)) && std::isfinite(readField<float>(msg, i, y)) && std::isfinite(readField<float>(msg, i, z)) &&
           std::isfinite(time))
        {
            firstTime = std::min(firstTime, time);
            lastTime = std::max(lastTime, time);
            finitePoints.push_back(i);
        }
    }

    PM::DataPoints::Labels featureLabels;
    featureLabels.push_back(PM::DataPoints::Label("x", 1));
    featureLabels.push_back(PM::DataPoints::Label("y", 1));
    featureLabels.push_back(PM::DataPoints::Label("z", 1));
    featureLabels.push_back(PM::DataPoints::Label("pad", 1));
    PM::DataPoints::Labels descriptorLabels;
    descriptorLabels.push_back(PM::DataPoints::Label("intensity", 1));
    descriptorLabels.push_back(PM::DataPoints::Label("t", 1));
    if(finitePoints.empty())
    {
        throw std::runtime_error("The point cloud has no finite point");
    }
    PM::DataPoints points(featureLabels, descriptorLabels, finitePoints.size());
    PM::DataPoints::View intensities = points.getDescriptorViewByName("intensity");
    PM::DataPoints::View times = points.getDescriptorViewByName("t");
    for(size_t column = 0; column < finitePoints.size(); ++column)
    {
        const size_t i = finitePoints[column];
        points.features(0, column) = readField<float>(msg, i, x);
        points.features(1, column) = readField<float>(msg, i, y);
        points.features(2, column) = readField<float>(msg, i, z);
        points.features(3, column) = 1;
        intensities(0, column) = readIntensity(msg, i, intensity);
        times(0, column) = static_cast<float>((readField<double>(msg, i, timestamp) - firstTime) * 1e9);
    }
    return {points, std::llround(firstTime * 1e9), std::llround(lastTime * 1e9)};
}

inline sensor_msgs::msg::PointCloud2 registeredScanMessage(const PM::DataPoints& points, int64_t stampNs, const std::string& frameId)
{
    const size_t pointStep = 4 * sizeof(float);
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = rclcpp::Time(stampNs);
    msg.header.frame_id = frameId;
    msg.height = 1;
    msg.width = points.getNbPoints();
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.point_step = pointStep;
    msg.row_step = pointStep * msg.width;
    const char* names[] = {"x", "y", "z", "intensity"};
    for(unsigned int i = 0; i < 4; ++i)
    {
        sensor_msgs::msg::PointField field;
        field.name = names[i];
        field.offset = i * sizeof(float);
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
    }
    msg.data.resize(msg.row_step);
    const PM::DataPoints::ConstView intensities = points.getDescriptorViewByName("intensity");
    for(unsigned int column = 0; column < points.getNbPoints(); ++column)
    {
        const float values[4] = {points.features(0, column), points.features(1, column), points.features(2, column), intensities(0, column)};
        std::memcpy(&msg.data[column * pointStep], values, pointStep);
    }
    return msg;
}
}

#endif
