//
// Created by root on 2026/11/24.
//
#include "config_server.h"
#include "simulate_scan.hpp"
#include <ros/ros.h>
#include <pcl/io/pcd_io.h>

int main(int argc , char *argv[])
{
  ros::init(argc,argv,"dx_pcd_preprocess");
  ros::NodeHandle private_nh("~");
  std::string config_file_path;
  private_nh.getParam("config_file_path",config_file_path);
  ConfigServer config_server(config_file_path);

  pcl::PCLPointCloud2::Ptr point_cloud2(new pcl::PCLPointCloud2);
  if (pcl::io::loadPCDFile(config_server.get<std::string>("pcd_file_path","/home/wjr/rm/jelly_ws/src/rm_sentry/localization/dx_pcd_preprocess/maps/globalmap_origin.pcd"),*point_cloud2) != 0) {
    return 1;
  }
  SimulateScan simulate_scan(point_cloud2,config_server);
  simulate_scan.stepSimulateScans();
}
