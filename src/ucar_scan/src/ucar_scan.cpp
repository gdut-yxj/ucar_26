//
// Created by hanzimo on 23-4-21.
//

//

#include "ucar_scan.h"
using namespace std;
using namespace Eigen;

// 标准

namespace ucar_scan
{

    Scan::Scan(ros::NodeHandle &nh)
        : tfListener(tfBuffer), // 初始化监听器
          static_broadcaster()

    {
        scan_sub_ = nh.subscribe("/scan", 1000, &Scan::scanCallback, this);
        scan_process_pub = nh.advertise<sensor_msgs::LaserScan>("/scan_process", 1000);
        point_cloud_pub = nh.advertise<sensor_msgs::PointCloud>("/point_cloud_scan", 10);
        point_cloud2_pub = nh.advertise<sensor_msgs::PointCloud2>("/point_cloud2_scan", 10);
        rslidar_points_pub = nh.advertise<sensor_msgs::PointCloud2>("/rslidar_points", 1);
        scan_range_pub = nh.advertise<std_msgs::Int32>("/scan_range", 10);
        nv_msg_pub = nh.advertise<std_msgs::Bool>("/nv_goal_msg", 10);
        send_goal_pub = nh.advertise<std_msgs::Bool>("/send_goal", 10);
        tf_pub = nh.advertise<geometry_msgs::TransformStamped>("/tf_msg", 10);
        scan_mode_sub_ = nh.subscribe("/scan_mode", 10, &Scan::scanModeCallback, this);
        scan_start_sub_ = nh.subscribe("/scan_start", 10, &Scan::scanStartCallback, this);
        scan_angle_sub_ = nh.subscribe("/scan_angle", 10, &Scan::scanAngleCallback, this); // 雷达范围角度
        cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/point_cloud", 10);
        object_pose_pub = nh.advertise<geometry_msgs::PoseStamped>("/object_pose", 100);
        tfBuffer_ = std::make_shared<tf2_ros::Buffer>(ros::Duration(30.0)); // 设置缓冲区时长为30秒
        tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);
        track_tf_sub = nh.subscribe("/track_tf", 10, &Scan::tracktfCallback, this);
    }

    void Scan::tracktfCallback(const std_msgs::Bool &track_tf)
    {
        if (track_tf.data)
        {
            explore_goal = true;
        }
    }
    void Scan::scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_ptr)
    {
        scan_msg = *scan_ptr;
        // removeClosedPointCloud(scan_msg,scan_msg,FILTER_DISTENCE);
        // scan_process_pub_.publish(scan_msg);
        // std::vector<std::vector<float>> obstacleCoord;
        // TransformCoord(scan_msg,obstacleCoord);//转换为坐标
    }
    void Scan::scanAngleCallback(const std_msgs::Float64::ConstPtr &angle_ptr)
    {
        scan_angle = angle_ptr->data;
    }

    // 测试点云
    void Scan::publishPointCloud(const sensor_msgs::LaserScan &scan_ptr)
    {
        sensor_msgs::PointCloud2 cloud_msg;
        projector_.projectLaser(scan_ptr, cloud_msg);
        cloud_msg.header.frame_id = scan_msg.header.frame_id;
        cloud_msg.header.stamp = scan_msg.header.stamp;

        // 发布点云
        cloud_pub_.publish(cloud_msg);
    }
    void Scan::scanModeCallback(const std_msgs::Int32 &mode)
    {

        scan_mode_ = mode.data;
    }
    void Scan::scanStartCallback(const std_msgs::Bool &start)
    {

        scan_start_ = start.data;
    }
    void Scan::removeClosedPointCloud(const sensor_msgs::LaserScan &scan_in, sensor_msgs::LaserScan &scan_out, float thres) // 雷达滤波  这一部分可能需要进一步滤波
    {
        // 判断入参与出参是不是同一个东西,即地址是否相同
        // 如果是就跳过,不是就重新设置大小
        if (&scan_in != &scan_out)
        {
            scan_out.header = scan_in.header;
            scan_out.ranges.resize(scan_in.ranges.size());
        }
        size_t j = -1;
        // 重点部分
        for (size_t i = 0; i < scan_in.ranges.size(); ++i)
        {
            // 三维坐标系下判断距离,如果小于就跳过,大于就保存下来
            j++;
            if (scan_in.ranges[i] < thres)
            {
                continue;
            }

            scan_out.ranges[j] = scan_in.ranges[i];
            scan_out.intensities[j] = scan_in.intensities[i];
        }

        scan_out.header.stamp = ros::Time::now();
    }
    void Scan::TransformCoord(const sensor_msgs::LaserScan &laserCloudIn, sensor_msgs::PointCloud &obstacleCoord) // 转换为坐标
    {
        obstacleCoord.header.frame_id = laserCloudIn.header.frame_id;
        for (size_t i = 0; i < laserCloudIn.ranges.size(); ++i)
        {
            // 起始角度
            float startOri = laserCloudIn.angle_min;
            // 最后一个点角度
            float endOri = laserCloudIn.angle_max;
            // 角度分辨率
            float angleIncrement = laserCloudIn.angle_increment;

            float obstacleMayangle = i * angleIncrement + startOri;

            std_msgs::Int32 Is_start;
            float x = cos(obstacleMayangle) * laserCloudIn.ranges[i];
            float y = sin(obstacleMayangle) * laserCloudIn.ranges[i];
            geometry_msgs::Point32 coord;
            coord.x = x;
            coord.y = y;
            coord.z = 0;
            obstacleCoord.points.push_back(coord);
        }
        obstacleCoord.header.stamp = ros::Time::now();
    }
    void Scan::bandFilter(const sensor_msgs::LaserScan &scan_in, sensor_msgs::LaserScan &scan_out, float angle_begin, float angle_end)
    {
        // 输入雷达信息     输出                                                                            带通起始角度        带通结束角度
        // 判断入参与出参是不是同一个东西,即地址是否相同
        // 如果是就跳过,不是就重新设置大小
        if (&scan_in != &scan_out)
        {
            scan_out.header = scan_in.header;
            scan_out.ranges.resize(scan_in.ranges.size());
        }
        size_t j = -1;
        // 重点部分
        for (size_t i = 0; i < scan_in.ranges.size(); ++i)
        {
            // 起始角度
            float startOri = scan_in.angle_min;
            // 最后一个点角度
            float endOri = scan_in.angle_max;
            // 角度分辨率
            float angleIncrement = scan_in.angle_increment;
            float obstacleMayangle = i * angleIncrement + startOri;
            // 三维坐标系下判断距离,如果小于就跳过,大于就保存下来
            j++;
            if (obstacleMayangle > angle_begin && obstacleMayangle < angle_end)
            {
                scan_out.ranges[j] = scan_in.ranges[i];
                scan_out.intensities[j] = scan_in.intensities[i];
            }
            else
            {
                scan_out.ranges[j] = 0;
                // scan_out.intensities[j]=0;
            }
        }

        //        //对跳变点进行筛除
        //        for(size_t i = 0;i<scan_out.ranges.size();i++){
        //            if(i>1&&i<scan_out.ranges.size()-1){
        //                if(abs(scan_out.ranges[i]-scan_out.ranges[i-1])>FILTER_DISTENCE&&abs(scan_out.ranges[i+1]-scan_out.ranges[i])>FILTER_DISTENCE){
        //                scan_out.ranges[i] = (scan_out.ranges[i+1]+scan_out.ranges[i-1])/2;
        //
        //                }
        //
        //            }
        //
        //        }

        scan_out.header.stamp = ros::Time::now();
    }
    void Scan::coordinateClassification(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in, std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> &cloud_out)
    { // 坐标分类

        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(coordinate_in);
        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.01); // 设置聚类容忍度
        ec.setMinClusterSize(20);     // 设置最小聚类大小
        ec.setMaxClusterSize(25000);  // 设置最大聚类大小
        ec.setSearchMethod(tree);
        ec.setInputCloud(coordinate_in);
        ec.extract(cluster_indices);

        // ROS_INFO("cccA%d",cluster_indices.size());

        for (const auto &indices : cluster_indices)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZ>);
            for (const auto &index : indices.indices)
                cloud_cluster->push_back((*coordinate_in)[index]);

            cloud_cluster->width = cloud_cluster->size();
            cloud_cluster->height = 1;
            cloud_cluster->is_dense = true;

            cloud_out.push_back(cloud_cluster); // 将簇添加到vector中
        }
        // ROS_INFO("AA%d",cloud_out.size());
    }
    void Scan::coordinateClassTarget(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in, pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out)
    { // 筛选出x轴正对的障碍物块  也就是Y=0附近的障碍物

        pcl::PassThrough<pcl::PointXYZ> pass; // 创建对象
        pass.setInputCloud(coordinate_in);    // 设置输入点云
        pass.setFilterFieldName("y");         // 设置过滤字段，这里对y轴上的点云进行过滤
        pass.setFilterLimits(-0.03, 0.03);    // 设置过滤范围，这里选择过滤掉0~1范围内的点云
        // pass.setFilterLimitsNegative (true);	//设置选择保留范围内的还是过滤掉范围内的点云
        pass.filter(*coordinate_out); // 执行滤波，结果保存在cloud_filter中
        //        std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> after_class_cloud;
        //        coordinateClassification(coordinate_in,after_class_cloud);//聚类
        //        ROS_INFO("AA%d", after_class_cloud.size());
        //        for(int i = 0;i<after_class_cloud.size();i++) {   //遍历聚类后的结果
        //
        //
        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(*coordinate_out, output);
        output.header.frame_id = scan_msg.header.frame_id;
        output.header.stamp = ros::Time::now();
        point_cloud2_pub.publish(output);

        //
        //            for (const auto &point: after_class_cloud[i]->points)//遍历每个类中的每个点
        //            {
        //                if (point.y < 0.05 && point.y > -0.05) {
        //                    coordinate_out = after_class_cloud[i];
        //                    break;
        //                }
        //            }
        //        }
    }
    void Scan::coordinateClassClose(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in, pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out)
    {

        std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> after_class_cloud;
        coordinateClassification(coordinate_in, after_class_cloud); // 聚类
        for (int i = 0; i < after_class_cloud.size(); i++)
        { // 遍历聚类后的结果

            sensor_msgs::PointCloud2 output;
            pcl::toROSMsg(*after_class_cloud[i], output);
            output.header.frame_id = scan_msg.header.frame_id;
            output.header.stamp = ros::Time::now();
            point_cloud2_pub.publish(output);

            for (const auto &point : after_class_cloud[i]->points) // 遍历每个类中的每个点
            {
                if (point.y < 0.03 && point.y > -0.03)
                {
                    coordinate_out = after_class_cloud[i];
                    break;
                }
            }
        }
    }
    void Scan::removeInvalidPoints(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud)
    {
        // 创建一个新的点云来存储有效点
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);

        // 移除无效点
        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*cloud, *cloud_filtered, indices);

        // 更新原始点云
        cloud->swap(*cloud_filtered);
    }
    void Scan::pclFilter(sensor_msgs::PointCloud &coordinate_in, pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out)
    { // 使用PCL库进行滤波
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        sensor_msgs::PointCloud2::Ptr temp(new sensor_msgs::PointCloud2);
        convertPointCloudToPointCloud2(coordinate_in, *temp);
        pcl::fromROSMsg(*temp, *cloud);

        if (cloud->width > 1)
        {
            removeInvalidPoints(cloud);
            // 半径滤波器去除噪点
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
            ror.setInputCloud(cloud);
            ror.setRadiusSearch(FILTER_DISTENCE); // 设置搜索半径
            ror.setMinNeighborsInRadius(3);       // 设置半径内最小邻居点数
            ror.filter(*cloud_filtered);
            coordinate_out = cloud_filtered;
            // sensor_msgs::PointCloud2 output;
            //            pcl::toROSMsg(*cloud_filtered, coordinate_out);
            //            coordinate_out.header.frame_id = coordinate_in.header.frame_id;
            //            coordinate_out.header.stamp = ros::Time::now();
            //            point_cloud2_pub.publish(coordinate_out);
        }
    }
    void Scan::computeRotation(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_input, geometry_msgs::Quaternion &output_q, pcl::PointXYZ &output_pan)
    {
        // 创建一个新的点云对象，用于存储过滤数值为0后的点
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        // 过滤值为 0 的点
        for (const auto &p : coordinate_input->points)
        {
            if (p.x != 0.0f)
            {
                filtered_cloud->points.push_back(p);
            }
        }
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*filtered_cloud, centroid); // 计算质心
        if (filtered_cloud->points.size() >= 2)
        {
            pcl::PointXYZ first_point = filtered_cloud->points.front();
            pcl::PointXYZ last_point = filtered_cloud->points.back();
            float theta = -atan((last_point.x - first_point.x) / (last_point.y - first_point.y));
            // cout<<theta<<endl;
            //  if(scan_mode_ == 0){//远距离模式************************************
            //      Eigen::Quaterniond q_r =
            //              Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitZ()) *
            //              Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitY()) *
            //              Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitX());
            //      output_q.y = q_r.y();
            //      output_q.x = q_r.x();
            //      output_q.z = q_r.z();//直接法该直线上的点
            //      output_q.w = q_r.w();
            //      //if(centroid[0]>1.2)  centroid[0] = 1;

            // } else{***********************************************************
            Eigen::Quaterniond q_r =
                Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(0.00000, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(0.00000, Eigen::Vector3d::UnitX());
            output_q.y = q_r.y();
            output_q.x = q_r.x();
            output_q.z = q_r.z();
            output_q.w = q_r.w();
            // }**********************************************

            Eigen::Quaterniond q_goal =
                Eigen::AngleAxisd(0.00000, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(0.00000, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(0.00000, Eigen::Vector3d::UnitX());
            // 发布目标点tf

            ts.header.frame_id = scan_msg.header.frame_id;
            ts.header.stamp = ros::Time::now();
            ts.child_frame_id = "object";
            ts.transform.translation.x = centroid[0];
            ts.transform.translation.y = centroid[1];
            ts.transform.translation.z = centroid[2];
            ts.transform.rotation = output_q;
            broadcaster.sendTransform(ts);

            // 发布导航点tf

            ts.header.frame_id = "object";
            ts.header.stamp = ros::Time::now();
            ts.child_frame_id = "object_nv";
            // if(scan_mode_ == 0){   ***************************************************************
            //     ts.transform.translation.x = -0.7;
            // }else{
            //     ts.transform.translation.x = - 0.7;
            // }****************************************************************************************
            ts.transform.translation.x = -0.9;

            ts.transform.translation.y = 0;
            ts.transform.translation.z = 0;
            ts.transform.rotation.z = q_goal.z();
            ts.transform.rotation.x = q_goal.x();
            ts.transform.rotation.y = q_goal.y();
            ts.transform.rotation.w = q_goal.w();
            broadcaster.sendTransform(ts);
            tf_pub.publish(ts);
            nv_goal_flag.data = true;
            nv_msg_pub.publish(nv_goal_flag);

            // 到达导航点后
            if (explore_goal)
            {
                geometry_msgs::TransformStamped object_to_laser;
                object_to_laser.header.frame_id = scan_msg.header.frame_id;
                object_to_laser.child_frame_id = "object";
                object_to_laser.transform.translation.x = centroid[0];
                object_to_laser.transform.translation.y = centroid[1];
                object_to_laser.transform.translation.z = centroid[2];
                object_to_laser.transform.rotation = output_q;
                geometry_msgs::TransformStamped map_to_laser;
                try
                {
                    map_to_laser = tfBuffer.lookupTransform("map", scan_msg.header.frame_id, ros::Time(0), ros::Duration(0.1));
                }
                catch (tf2::TransformException &ex)
                {
                    ROS_WARN("Could NOT transform map to laser: %s", ex.what());
                    return;
                }
             
                // 将目标点转换到map坐标系
                geometry_msgs::TransformStamped map_to_object;
                tf2::doTransform(object_to_laser, map_to_object, map_to_laser);
                // 设置静态TF（基于map坐标系）
                map_to_object.header.stamp = ros::Time(0);
                map_to_object.header.frame_id = "map";
                map_to_object.child_frame_id = "object_static";

                static_broadcaster.sendTransform(map_to_object);
                ROS_INFO(" pub tf success");
                ROS_INFO("angle_=%f", scan_angle);
                scan_start_ = false;
                send_goal.data=true;
                send_goal_pub.publish(send_goal);
            }

            // cout<<centroid<<endl;
            output_pan.x = centroid[0];
            output_pan.y = centroid[1];
            output_pan.z = centroid[2];
        }
    }

    void Scan::scan_range(double angle)
    {
        double angle_ = -angle / 180 * M_PI;
        target_index = static_cast<int>((angle_ - scan_msg.angle_min) / scan_msg.angle_increment);
        min_index = target_index - index_range;
        max_index = target_index + index_range;
        if (min_index < 0)
        {
            min_index = 0;
        }
        if (max_index > (static_cast<int>((scan_msg.angle_max - scan_msg.angle_min) / scan_msg.angle_increment)))
        {
            max_index = static_cast<int>((scan_msg.angle_max - scan_msg.angle_min) / scan_msg.angle_increment - 1);
        }
        scan_process_points.header.frame_id = scan_msg.header.frame_id;
        scan_process_points.header.stamp = scan_msg.header.stamp;
        scan_process_points.angle_min = scan_msg.angle_min;
        scan_process_points.angle_max = scan_msg.angle_max;
        scan_process_points.angle_increment = scan_msg.angle_increment;
        scan_process_points.range_min = scan_msg.range_min;
        scan_process_points.range_max = scan_msg.range_max;
        scan_process_points.ranges.resize(scan_msg.ranges.size());
        for (int i = min_index; i <= max_index; i++)
        {
            scan_process_points.ranges[i] = scan_msg.ranges[i];
        }
        scan_process_pub.publish(scan_process_points);
        publishPointCloud(scan_process_points);

        // std_msgs::Int32 msg;
        // msg.data=target_index;
        // scan_range_pub.publish(msg);
    }
    void Scan::Reset_scan_msg(sensor_msgs::LaserScan &scan_points)
    {
        scan_points.ranges.clear();
        for (int i = 0; i < scan_points.ranges.size(); i++)
        {
            scan_points.ranges[i] = std::numeric_limits<float>::quiet_NaN();
        }
    }
    void Scan::runScanProcess()
    {

        if (scan_start_)
        {
            if (explore_goal)
            {
                Reset_scan_msg(scan_process_points);
            }
            scan_range(scan_angle);
            // double angle_text;
            // angle_text=0.0;
            // scan_range(angle_text);
            sensor_msgs::LaserScan scan_process;
            scan_process = scan_msg;
            if (!scan_process.ranges.empty())
            {
                // 筛选视觉某个角度内的雷达扫描的物体
                // bandFilter(scan_process, scan_process, -1.50, 1.50);
                // scan_process_pub_.publish(scan_process);
                // 将激光雷达数据转换成坐标数据
                sensor_msgs::PointCloud scan_coordinate;
                TransformCoord(scan_process_points, scan_coordinate);
                pcl::PointCloud<pcl::PointXYZ>::Ptr scan_coordinate_filter(new pcl::PointCloud<pcl::PointXYZ>);
                // 使用PCL进行滤波
                pclFilter(scan_coordinate, scan_coordinate_filter);
                // if(scan_mode_ ==0){   //远距离
                //                     //获取目标部分点云
                // pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud(new pcl::PointCloud<pcl::PointXYZ>);//这一布可能后面要用聚类替换调
                // coordinateClassTarget(scan_coordinate_filter, target_cloud);

                geometry_msgs::Quaternion target_q;
                pcl::PointXYZ target_place;
                computeRotation(scan_coordinate_filter, target_q, target_place);

                // //                    ROS_WARN("MODE0");
                // cout<<target_place<<endl;

                // 测试部分
                //  sensor_msgs::PointCloud2 output;
                //  pcl::toROSMsg(*target_cloud, output);
                //  output.header.frame_id = scan_process.header.frame_id;
                //  output.header.stamp = ros::Time::now();
                //  point_cloud2_pub.publish(output);

                // }else{
                // pcl::PointCloud<pcl::PointXYZ>::Ptr after_class_cloud(new pcl::PointCloud<pcl::PointXYZ>);
                // coordinateClassClose(scan_coordinate_filter,after_class_cloud);//聚类
                // geometry_msgs::Quaternion target_q;
                // pcl::PointXYZ target_place;
                // computeRotation(after_class_cloud, target_q, target_place);
                //                    ROS_WARN("MODE1");  Eigen::AngleAxisd( theta, Eigen::Vector3d::UnitZ()) *
                // Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitY()) *
                // Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitX())d_cloud, output);
                //                    output.header.frame_id = scan_process.header.frame_id;
                //                    output.header.stamp = ros::Time::now();
                //                    point_cloud2_pub.publish(output);

                //                pcl::PointCloud<pcl::PointXYZ>::Ptr filter_close_dis;
                //                for(int i = 0;i<scan_coordinate_filter->points.size();i++){
                //
                //                }

                //                for (const auto& point : scan_coordinate_filter->points){
                //
                //                    if(point.x>0&&point.x<0.45&&point.y>-0.5&&point.y<0.5){
                //
                //                    }
                //
                //                }

                //   Eigen::AngleAxisd( theta, Eigen::Vector3d::UnitZ()) *
                //                         Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitY()) *
                //                         Eigen::AngleAxisd( 0.00000, Eigen::Vector3d::UnitX())
                //             }
            }
            else
            {
                //            ROS_INFO("scan close");
            }
        }
    }

    void Scan::publishPointCloud2()
    {
        pcl::PointCloud<pcl::PointXYZ> testcloud; // point cloud msg
        sensor_msgs::PointCloud2 output;          // PointCloud2 msg

        testcloud.width = 50000;
        testcloud.height = 2;
        testcloud.points.resize(testcloud.width * testcloud.height);

        for (size_t i = 0; i < testcloud.points.size(); ++i)
        {
            testcloud.points[i].x = 1024 * rand() / (RAND_MAX + 1.0f);
            testcloud.points[i].y = 1024 * rand() / (RAND_MAX + 1.0f);
            testcloud.points[i].z = 1024 * rand() / (RAND_MAX + 1.0f);
        }
        pcl::toROSMsg(testcloud, output); // point cloud msg -> ROS msg
        output.header.frame_id = "laser_frame";
        rslidar_points_pub.publish(output); // publish
    }
}

/*

ros::Time before_time_ = ros::Time::now();
process();
ros::Time now = ros::Time::now();    //单位: s
std::cout << "time:" << (now - before_time_).toSec()*1000 << std::endl;
before_time_ = now;

 */
