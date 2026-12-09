#!/usr/bin/env python3
"""Small, backed-up ROS integration patch. Does not change ICP/planner algorithms."""
from pathlib import Path
import shutil

root=Path.home()/'HongTu/G1Nav2D/src/fastlio2/src'
mapping=root/'map_builder_node.cpp'
localizer=root/'localizer_node.cpp'
icp=root/'localizer/icp_localizer.cpp'
for path in (mapping,localizer,icp):
    backup=path.with_name(path.name+'.hongtu-web-backup')
    if not backup.exists():shutil.copy2(path,backup)

s=mapping.read_text()
if 'HONGTU_WEB_MAPPING' not in s:
    for name,filename in [('g_map_path','map.pcd'),('g_ground_map_path','ground_map.pcd'),('g_keyposes_path','key_poses.txt')]:
        original=next(line for line in s.splitlines() if line.strip().startswith(name+' = "/home/unitree/'))
        param={'g_map_path':'save_map_path','g_ground_map_path':'save_ground_path','g_keyposes_path':'save_poses_path'}[name]
        default=original.strip().split(' = ',1)[1].rstrip(';')
        s=s.replace(original,'    nh.param<std::string>("/hongtu_web/'+param+'", '+name+', '+default+'); // HONGTU_WEB_MAPPING',1)
    old='    void operator()() {\n        ros::Rate r(rate_);\n        while (ros::ok()) {'
    new='''    void operator()() {
        ros::NodeHandle web_nh;
        auto full_pub = web_nh.advertise<sensor_msgs::PointCloud2>("/hongtu_web/mapping_cloud", 1, true);
        ros::Rate r(rate_);
        while (ros::ok() && !terminate_flag) {
            fastlio::PointCloudXYZI::Ptr full_map(new fastlio::PointCloudXYZI);'''
    assert old in s;s=s.replace(old,new,1)
    pos=s.index('auto full_pub =');before,part=s[:pos],s[pos:]
    old='''                int idx = p.index;
                if (idx < shared_data_->ground_cloud_history.size()'''
    new='''                int idx = p.index;
                if (full_pub.getNumSubscribers() > 0 && idx < shared_data_->cloud_history.size() && shared_data_->cloud_history[idx]) {
                    fastlio::PointCloudXYZI::Ptr full(new fastlio::PointCloudXYZI);
                    pcl::transformPointCloud(*shared_data_->cloud_history[idx], *full, p.global_pos.cast<float>(), Eigen::Quaternionf(p.global_rot.cast<float>()));
                    *full_map += *full;
                }
                if (idx < shared_data_->ground_cloud_history.size()'''
    assert old in part;part=part.replace(old,new,1)
    old='''            r.sleep();'''
    new='''            if (!full_map->empty()) {
                sensor_msgs::PointCloud2 full_msg;
                pcl::toROSMsg(*full_map, full_msg);
                full_msg.header.frame_id = "map";
                full_msg.header.stamp = ros::Time::now();
                full_pub.publish(full_msg);
            }
            r.sleep();'''
    assert old in part;part=part.replace(old,new,1);s=before+part
    s=s.replace('    map_builder.run();\n    ground_pub_worker.join();','    map_builder.run();\n    ros::shutdown();\n    ground_pub_worker.join();')
    mapping.write_text(s)

s=localizer.read_text()
if 'HONGTU_WEB_QUALITY' not in s:
    s=s.replace('#include <thread>','#include <thread>\n#include <std_msgs/Float64.h>\n#include <std_msgs/Bool.h> // HONGTU_WEB_QUALITY',1)
    old='''        current_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>);

        while (ros::ok())'''
    new='''        current_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>);
        ros::NodeHandle web_nh;
        auto fitness_pub = web_nh.advertise<std_msgs::Float64>("/hongtu_web/localization_fitness", 1);
        auto valid_pub = web_nh.advertise<std_msgs::Bool>("/hongtu_web/localization_valid", 1);

        while (ros::ok())'''
    assert old in s;s=s.replace(old,new,1)
    old='''            if (rectify)
            {'''
    new='''            std_msgs::Float64 fitness_msg;
            fitness_msg.data = icp_localizer_->getScore();
            fitness_pub.publish(fitness_msg);
            std_msgs::Bool valid_msg;
            valid_msg.data = rectify;
            valid_pub.publish(valid_msg);
            {
                std::lock_guard<std::mutex> lock(shared_data_->service_mutex);
                shared_data_->service_success = rectify;
            }
            if (rectify)
            {'''
    assert old in s;s=s.replace(old,new,1);localizer.write_text(s)
s=localizer.read_text()
if 'HONGTU_WEB_MAP_POSE' not in s:
    old='''            final_rot = gravity_align_rot.transpose() * aligned_rot_matrix;'''
    new='''            final_rot = gravity_align_rot.transpose() * aligned_rot_matrix;
            bool web_map_pose = false; // HONGTU_WEB_MAP_POSE
            nh_.param<bool>("/hongtu_web/map_pose_convention", web_map_pose, false);
            if (web_map_pose) {
                // Request yaw is the actual heading of body X in the map XY plane.
                const double gravity_yaw = std::atan2(gravity_align_rot(1, 0), gravity_align_rot(0, 0));
                Eigen::Matrix3d level_rot = Eigen::AngleAxisd(-gravity_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * gravity_align_rot;
                final_rot = aligned_rot_matrix * level_rot;
            }'''
    assert old in s;s=s.replace(old,new,1);localizer.write_text(s)
s=icp.read_text()
if 'HONGTU_WEB_SEED_ROTATION' not in s:
    s='#include <ros/ros.h> // HONGTU_WEB_SEED_ROTATION\n'+s
    old='''        std::vector<Eigen::Matrix4f> candidates;'''
    new='''        bool web_map_pose = false;
        ros::param::param<bool>("/hongtu_web/map_pose_convention", web_map_pose, false);
        std::vector<Eigen::Matrix4f> candidates;'''
    assert old in s;s=s.replace(old,new,1)
    old='''                    temp_pose.block<3, 3>(0, 0) = (rollAngle * pitchAngle * yawAngle).toRotationMatrix();'''
    new='''                    if (web_map_pose) {
                        // Preserve the supplied gravity-aligned rotation; perturb map yaw only.
                        temp_pose.block<3, 3>(0, 0) = Eigen::AngleAxisf(k * yaw_resolution_, Eigen::Vector3f::UnitZ()).toRotationMatrix() * rotation.cast<float>();
                    } else {
                        temp_pose.block<3, 3>(0, 0) = (rollAngle * pitchAngle * yawAngle).toRotationMatrix();
                    }'''
    assert old in s;s=s.replace(old,new,1);icp.write_text(s)
print('Applied backed-up mapping, telemetry and opt-in gravity-aligned pose/seed handling.')
