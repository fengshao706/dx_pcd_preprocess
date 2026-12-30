//
// Created by root on 2026/11/24.
//

#ifndef DX_PCD_PREPROCESS_SIMULATE_SCAN_HPP
#define DX_PCD_PREPROCESS_SIMULATE_SCAN_HPP

#include <Eigen/Geometry>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include <ros/ros.h>
#include <rosconsole/macros_generated.h>
#include "Scancontext.h"

#include "config_server.h"

class SimulateScan
{
public:
  SimulateScan(pcl::PCLPointCloud2::ConstPtr globalmap_origin, ConfigServer& config_server) :
    globalmap_origin_(globalmap_origin), config_server_(config_server)
  {
  }

  struct SimulatedFrame {
    Eigen::Matrix4d pose;
    pcl::PointCloud<pcl::PointXYZI> cloud;
    Eigen::MatrixXd scan_context;
  };

  bool stepSimulateScans()
  {
    downSample();
    applySimulateScan();
    if (!writeSamples())
    {
      ROS_ERROR("Write failed !!!!");
      return false;
    }
    if (!writeScanContextDatabase())
    {
      ROS_ERROR("Scan context database write failed !!!!");
      return false;
    }
    ROS_INFO("Write success !!!");
    return true;
  }

private:
  void downSample()
  {
    pcl::VoxelGrid<pcl::PCLPointCloud2> voxel_grid;
    float voxel_leaf = config_server_.get<float>("preprocess/voxel_leaf", 0.1);
    voxel_grid.setLeafSize(voxel_leaf, voxel_leaf, voxel_leaf);
    voxel_grid.setInputCloud(globalmap_origin_);
    voxel_grid.filter(globalmap_filtered_);

    std::string pcd_output_path = config_server_.get<std::string>("preprocess/globalmap_filtered_output_path", "~");
    std::string pcd_output_name = config_server_.get<std::string>("preprocess/globalmap_filtered_output_name",
                                                                  "globalmap_filtered");
    pcl::io::savePCDFile(pcd_output_name, globalmap_filtered_);
  }

  void applySimulateScan()
  {
    struct Bin
    {
      float range = std::numeric_limits<float>::infinity();
      pcl::PointXYZI point;
    };

    double min_distance = config_server_.get<double>("preprocess/lidar/min_distance",0.3);
    double max_distance = config_server_.get<double>("preprocess/lidar/max_distance",60.0);
    double fov_down = config_server_.get<double>("preprocess/lidar/fov_down",0.0);
    double fov_up = config_server_.get<double>("preprocess/lidar/fov_up",1.57);
    double base_z = config_server_.get<double>("preprocess/lidar/base_z",0.0);
    double xy_step = config_server_.get<double>("preprocess/xy_step",1.0);
    double yaw_step = config_server_.get<double>("preprocess/yaw_step",6.2832);
    double x_min = config_server_.get<double>("preprocess/x_min",-0.1);
    double y_min = config_server_.get<double>("preprocess/y_min",-0.1);
    double x_max = config_server_.get<double>("preprocess/x_max",10.0);
    double y_max = config_server_.get<double>("preprocess/y_max",10.0);
    double azimuth_bins = config_server_.get<double>("azimuth_bins",360);
    double elevation_bins = config_server_.get<double>("elevation_bins",30);

    const std::vector<double> extrinsic_default = {1.0, 0.0, 0.0, 0.0,
                                                   0.0, 1.0, 0.0, 0.0,
                                                   0.0, 0.0, 1.0, 0.0,
                                                   0.0, 0.0, 0.0, 1.0};
    const std::vector<double> extrinsic =
      config_server_.get<std::vector<double>>("preprocess/lidar/extrinsic_base_lidar", extrinsic_default);

    Eigen::Matrix4d T_bs = Eigen::Matrix4d::Identity(); //base2sensor的变换矩阵
    if (extrinsic.size() == 16)
    {
      for (int r = 0; r < 4; ++r)
      {
        for (int c = 0; c < 4; ++c)
        {
          T_bs(r, c) = extrinsic[static_cast<std::size_t>(r * 4 + c)];
        }
      }
    }
    else
    {
      ROS_ERROR("extrinsic_base_lidar must have 16 elements, fallback to identity");
    }
    const Eigen::Matrix3d R_bs = T_bs.block<3, 3>(0, 0);
    const Eigen::Vector3d t_bs = T_bs.block<3, 1>(0, 3);

    const double min_r2 = min_distance * min_distance;
    const double max_r2 = max_distance * max_distance;

    pcl::PointCloud<pcl::PointXYZI> global_map;
    pcl::fromPCLPointCloud2(globalmap_filtered_, global_map);

    std::vector<Eigen::Matrix4d> poses; //存储map2base的位姿集合
    if (xy_step <= 0.0 || yaw_step <= 0.0) {
      throw "xy_step and yaw_step error !!!";
    }
    const double x_count = std::max(0.0, (x_max - x_min) / xy_step + 1.0);
    const double y_count = std::max(0.0, (y_max - y_min) / xy_step + 1.0);
    const double yaw_count = std::max(0.0, 2.0 * M_PI / yaw_step + 1.0);
    poses.reserve(static_cast<std::size_t>(x_count * y_count * yaw_count));
    for (double y = y_min; y <= y_max + 1.0e-9; y += xy_step) {
      for (double x = x_min; x <= x_max + 1.0e-9; x += xy_step) {
        for (double yaw = 0.0; yaw < 2 * M_PI ; yaw += yaw_step) {
          Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
          pose(0, 0) = std::cos(yaw);
          pose(0, 1) = -std::sin(yaw);
          pose(1, 0) = std::sin(yaw);
          pose(1, 1) = std::cos(yaw);
          pose.block<3, 1>(0, 3) << x , y , base_z;

          poses.push_back(pose);
        }
      }
    }

    std::vector<Bin> bins(static_cast<std::size_t>(azimuth_bins * elevation_bins));
    simulate_scans_.reserve(poses.size());

    for (const auto& pose : poses)
    {
      const double fov_span = fov_up - fov_down;
      const Eigen::Matrix4d T_ms = pose * T_bs;
      const Eigen::Matrix3d r_ms = T_ms.block<3, 3>(0, 0);
      const Eigen::Matrix3d r_sm = r_ms.transpose();
      const Eigen::Vector3d t_ms = T_ms.block<3, 1>(0, 3);

      pcl::PointCloud<pcl::PointXYZI> frame;

      for (auto& bin : bins)
      {
        bin.range = std::numeric_limits<float>::infinity();
      }

      for (const auto& p : global_map)
      {

        const Eigen::Vector3d pm(p.x, p.y, p.z); //先验全局地图坐标系下的点坐标
        const Eigen::Vector3d ps = r_sm * (pm - t_ms); //传感器坐标系下的点坐标
        const double r2 = ps.squaredNorm(); //距离传感器的距离的平方
        if (r2 < min_r2 || r2 > max_r2)
        {
          //距离传感器的距离超过阈值
          continue;
        }
        const double xy = std::hypot(ps.x(), ps.y()); //xy平面上的距离
        const double elev = std::atan2(ps.z(), xy); //俯仰角
        if (elev < fov_down || elev > fov_up)
        {
          //滤除超过俯仰角上下限的点
          continue;
        }
        const double range = std::sqrt(r2); //距离传感器的距离

        pcl::PointXYZI point_xyzi;
        point_xyzi.x = static_cast<float>(ps.x());
        point_xyzi.y = static_cast<float>(ps.y());
        point_xyzi.z = static_cast<float>(ps.z());
        point_xyzi.intensity = static_cast<float>(range);

        double azimuth_angle = std::atan2(ps.y(), ps.x());
        if (azimuth_angle < -M_PI)
        {
          azimuth_angle += 2.0 * M_PI;
        }
        if (azimuth_angle >= M_PI)
        {
          azimuth_angle -= 2.0 * M_PI;
        }
        int azimuth_idx = static_cast<int>(std::floor((azimuth_angle + M_PI) / (2.0 * M_PI) * azimuth_bins));
        int elevation_idx =
          static_cast<int>(std::floor((elev - fov_down) / fov_span * elevation_bins));
        azimuth_idx = std::clamp(static_cast<double>(azimuth_idx), 0.0, azimuth_bins - 1.0);
        elevation_idx = std::clamp(static_cast<double>(elevation_idx), 0.0, elevation_bins - 1.0);
        const std::size_t bin_idx = static_cast<std::size_t>(elevation_idx * azimuth_bins + azimuth_idx);
        if (range < bins[bin_idx].range)
        {
          bins[bin_idx].range = static_cast<float>(range);
          bins[bin_idx].point = point_xyzi;
        }
      }

      frame.reserve(bins.size());
      for (const auto& bin : bins)
      {
        if (std::isfinite(bin.range))
        {
          frame.push_back(bin.point);
        }
      }
      pcl::PointCloud<pcl::PointXYZI> frame_base;
      frame_base.reserve(frame.size());
      for (const auto& point : frame)
      {
        const Eigen::Vector3d pb = R_bs * Eigen::Vector3d(point.x, point.y, point.z) + t_bs;
        pcl::PointXYZI base_point;
        base_point.x = static_cast<float>(pb.x());
        base_point.y = static_cast<float>(pb.y());
        base_point.z = static_cast<float>(pb.z());
        base_point.intensity = point.intensity;
        frame_base.push_back(base_point);
      }

      SimulatedFrame simulated_frame;
      simulated_frame.cloud = std::move(frame_base);
      simulated_frame.pose = pose;
      simulated_frame.scan_context = sc_manager_.makeScancontext(simulated_frame.cloud);
      simulate_scans_.push_back(std::move(simulated_frame));
    }
  }

  bool writeScanContextDatabase()
  {
    if (simulate_scans_.empty())
    {
      return false;
    }

    const std::string output_path =
      config_server_.get<std::string>("preprocess/sample_output_path", "samples");
    const std::string file_name =
      config_server_.get<std::string>("preprocess/scan_context_db_name", "scancontext_db.bin");
    std::error_code ec;
    std::filesystem::create_directories(output_path, ec);
    if (ec)
    {
      return false;
    }

    std::ofstream out(std::filesystem::path(output_path) / file_name, std::ios::binary);
    if (!out.is_open())
    {
      return false;
    }

    const char magic[8] = {'D', 'X', 'S', 'C', 'D', 'B', '\0', '\0'};
    const uint32_t version = 1;
    const uint32_t num_rings = static_cast<uint32_t>(sc_manager_.PC_NUM_RING);
    const uint32_t num_sectors = static_cast<uint32_t>(sc_manager_.PC_NUM_SECTOR);
    const uint32_t dtype = 1;
    const uint64_t num_frames = static_cast<uint64_t>(simulate_scans_.size());
    const double max_radius = sc_manager_.PC_MAX_RADIUS;
    const double lidar_height = sc_manager_.LIDAR_HEIGHT;
    const double reserved[4] = {0.0, 0.0, 0.0, 0.0};

    out.write(magic, sizeof(magic));
    out.write(reinterpret_cast<const char*>(&version), sizeof(version));
    out.write(reinterpret_cast<const char*>(&num_rings), sizeof(num_rings));
    out.write(reinterpret_cast<const char*>(&num_sectors), sizeof(num_sectors));
    out.write(reinterpret_cast<const char*>(&dtype), sizeof(dtype));
    out.write(reinterpret_cast<const char*>(&num_frames), sizeof(num_frames));
    out.write(reinterpret_cast<const char*>(&max_radius), sizeof(max_radius));
    out.write(reinterpret_cast<const char*>(&lidar_height), sizeof(lidar_height));
    out.write(reinterpret_cast<const char*>(reserved), sizeof(reserved));

    const int rows = static_cast<int>(num_rings);
    const int cols = static_cast<int>(num_sectors);
    std::vector<double> desc_buffer(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols));

    for (std::size_t i = 0; i < simulate_scans_.size(); ++i)
    {
      const uint32_t index = static_cast<uint32_t>(i);
      out.write(reinterpret_cast<const char*>(&index), sizeof(index));

      double pose[16];
      for (int r = 0; r < 4; ++r)
      {
        for (int c = 0; c < 4; ++c)
        {
          pose[r * 4 + c] = simulate_scans_[i].pose(r, c);
        }
      }
      out.write(reinterpret_cast<const char*>(pose), sizeof(pose));

      const Eigen::MatrixXd& scan_context = simulate_scans_[i].scan_context;
      if (scan_context.rows() != rows || scan_context.cols() != cols)
      {
        return false;
      }
      for (int r = 0; r < rows; ++r)
      {
        for (int c = 0; c < cols; ++c)
        {
          desc_buffer[static_cast<std::size_t>(r * cols + c)] = scan_context(r, c);
        }
      }
      out.write(reinterpret_cast<const char*>(desc_buffer.data()),
                static_cast<std::streamsize>(desc_buffer.size() * sizeof(double)));
    }

    return true;
  }

  bool writeSamples() {
    if (simulate_scans_.empty()) {
      return false;
    }

    const std::string output_path =
      config_server_.get<std::string>("preprocess/sample_output_path", "samples");
    std::error_code ec;
    std::filesystem::create_directories(output_path, ec);
    if (ec) {
      return false;
    }

    std::ofstream csv(std::filesystem::path(output_path) / "poses.csv");
    if (!csv.is_open()) {
      return false;
    }
    csv << "index,x,y,z,qx,qy,qz,qw,pcd_file\n";
    csv << std::fixed << std::setprecision(6);

    for (std::size_t i = 0; i < simulate_scans_.size(); ++i) {
      if (simulate_scans_[i].cloud.empty()) {
        ROS_WARN("Skip empty cloud at frame %lu", static_cast<unsigned long>(i));
        continue;
      }
      std::ostringstream file_name;
      file_name << std::setfill('0') << std::setw(5) << i << ".pcd";

      const std::filesystem::path file_path = std::filesystem::path(output_path) / file_name.str();
      if (pcl::io::savePCDFileBinary(file_path.string(), simulate_scans_[i].cloud) != 0) {
        return false;
      }

      const Eigen::Matrix4d& pose = simulate_scans_[i].pose;
      const Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0);
      const Eigen::Quaterniond quaternion(rotation);
      csv << i << ',' << pose(0, 3) << ',' << pose(1, 3) << ',' << pose(2, 3)
          << ',' << quaternion.x() << ',' << quaternion.y() << ',' << quaternion.z()
          << ',' << quaternion.w() << ',' << file_name.str() << '\n';
    }

    return true;
  }

  pcl::PCLPointCloud2::ConstPtr globalmap_origin_;
  pcl::PCLPointCloud2 globalmap_filtered_;
  std::vector<SimulatedFrame> simulate_scans_;
  SCManager sc_manager_;
  ConfigServer& config_server_;
};

#endif //DX_PCD_PREPROCESS_SIMULATE_SCAN_HPP
