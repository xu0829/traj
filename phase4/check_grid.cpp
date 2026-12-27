#include <ros/ros.h>
#include <quadrotor_msgs/OccMap3d.h>
#include <mapping/mapping.h>
#include <cassert>
int main(int argc, char **argv) {
  ros::init(argc, argv, "check_shadow_grid");
  ros::NodeHandle nh;
  auto msg = ros::topic::waitForMessage<quadrotor_msgs::OccMap3d>(
      "/drone0/gridmap_inflate", nh, ros::Duration(10));
  assert(msg && msg->header.frame_id == "world" && !msg->header.stamp.isZero());
  assert(msg->resolution == 0.05f && msg->data.size() == 128 * 128 * 64);
  assert(msg->size_x == 128 && msg->size_y == 128 && msg->size_z == 64);
  assert(msg->offset_x == -64 && msg->offset_y == -64 && msg->offset_z == -32);
  mapping::OccGridMap map;
  map.from_msg(*msg);
  int free_cells = 0;
  for (int z=-33; z<=32; ++z)
    for (int y=-65; y<=64; ++y)
      for (int x=-65; x<=64; ++x) {
        Eigen::Vector3i id(x,y,z);
        bool inside = x>=-64 && x<64 && y>=-64 && y<64 && z>=-32 && z<32;
        bool clear = x>=-62 && x<62 && y>=-62 && y<62 && z>=-30 && z<30;
        assert(map.isInMap(id) == inside && map.isUnKnown(id) == !inside);
        assert(map.isOccupied(id) == (inside && !clear));
        if (clear) ++free_cells;
      }
  assert(std::count(msg->data.begin(),msg->data.end(),-1)==free_cells);
  std::cout << "PASS world grid: " << free_cells << " free, " << msg->data.size()-free_cells << " occupied; outside unknown" << std::endl;
}
