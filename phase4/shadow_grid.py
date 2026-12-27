"""Synthetic free space for the isolated ground shadow planner only."""
import rospy
from quadrotor_msgs.msg import OccMap3d


def make_grid():
    m = OccMap3d()
    m.header.frame_id = 'world'
    m.resolution = 0.05
    m.size_x, m.size_y, m.size_z = 128, 128, 64
    m.offset_x, m.offset_y, m.offset_z = -64, -64, -32
    # RingBuffer uses absolute cell indices modulo size, x fastest.
    # With these centered offsets, the two outer faces meet at size/2.
    wall = [1] * m.size_x
    row = [-1] * 62 + [1] * 4 + [-1] * 62
    plane = row * 62 + wall * 4 + row * 62
    m.data = plane * 30 + wall * (4 * m.size_y) + plane * 30
    return m


if __name__ == '__main__':
    rospy.init_node('shadow_grid')
    pub = rospy.Publisher('/drone0/gridmap_inflate', OccMap3d, queue_size=1, latch=True)
    grid = make_grid()
    grid.header.stamp = rospy.Time.now()
    pub.publish(grid)
    rospy.spin()
