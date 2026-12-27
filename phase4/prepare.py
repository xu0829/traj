from pathlib import Path
import shutil,subprocess,sys
repo=Path(sys.argv[1]).resolve()
base=Path(__file__).resolve().parent
src=base/'src'
rev=subprocess.check_output(['git','-C',repo,'rev-parse','HEAD'],text=True).strip()
assert rev=='3804800b686510775d64641da82ba578c2d6399c'
for name in ['quadrotor_msgs','mapping','planning/traj_opt','planning/planning','planning/DecompROS/decomp_ros_msgs','planning/DecompROS/decomp_ros_utils','planning/DecompROS/catkin_simple','uav_simulator/so3_controller']:
 shutil.copytree(repo/'elastic-tracker/src'/name,src/Path(name).name)
shutil.copy(repo/'elastic-tracker/src/uav_simulator/uav_simulator/config/so3_controller.yaml',base)
shutil.copy(repo/'experiment/planner.launch',base)
def edit(name,fn):
 p=src/name;p.write_text(fn(p.read_text()))
edit('mapping/CMakeLists.txt',lambda s:s.split('# mapping node')[0].replace('  cv_bridge\n  tf\n  pcl_ros\n  pcl_conversions\n  pose_utils','').replace(' tf pcl_ros pcl_conversions',''))
edit('mapping/src/mapping.cc',lambda s:(s[:s.index('void OccGridMap::occ2pc')]+s[s.index('void OccGridMap::inflate_once'):]).replace('#include <pcl_conversions/pcl_conversions.h>',''))
edit('planning/include/visualization/visualization.hpp',lambda s:(s[:s.index('    pcl::PointCloud')]+'''    sensor_msgs::PointCloud2 point_cloud_msg;
    sensor_msgs::PointCloud2Modifier mod(point_cloud_msg);
    mod.setPointCloud2FieldsByString(1,"xyz");
    mod.resize(pc.size());
    if (!pc.empty()) {
      sensor_msgs::PointCloud2Iterator<float> it(point_cloud_msg,"x");
      for (const auto& pt:pc) { for(int i=0;i<3;++i) it[i]=pt[i]; ++it; }
    }
'''+s[s.index('    point_cloud_msg.header.frame_id'):]).replace('pcl_conversions/pcl_conversions.h','sensor_msgs/point_cloud2_iterator.h'))
edit('decomp_ros_utils/CMakeLists.txt',lambda s:'''cmake_minimum_required(VERSION 3.0.2)
project(decomp_ros_utils)
find_package(catkin REQUIRED COMPONENTS decomp_ros_msgs roscpp)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS decomp_ros_msgs roscpp)
''')
edit('planning/CMakeLists.txt',lambda s:s.split('add_executable(play_bag_node')[0].replace('LIBRARIES ${PROJECT_NAME}','LIBRARIES planning_nodelet'))
for f in src.glob('*/CMakeLists.txt'):edit(f.relative_to(src),lambda s:s.replace('-O3','-O1'))
