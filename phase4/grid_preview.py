"""Display the synthetic grid geometry only; no planner map publisher."""
import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from shadow_grid import make_grid


def preview(grid):
    sizes = grid.size_x, grid.size_y, grid.size_z
    offsets = grid.offset_x, grid.offset_y, grid.offset_z
    def occupied(p):
        x, y, z = (i % n for i, n in zip(p, sizes))
        return grid.data[(z * sizes[1] + y) * sizes[0] + x] == 1
    outer = [(o, o+n) for o, n in zip(offsets, sizes)]
    inner = []
    for axis, (lo, hi) in enumerate(outer):
        def wall(i):
            p = [0, 0, 0]
            p[axis] = i
            return occupied(p)
        while lo < hi and wall(lo): lo += 1
        while lo < hi and wall(hi-1): hi -= 1
        if lo >= hi: raise ValueError('No free axis through origin')
        inner.append((lo, hi))
    result = MarkerArray()
    for index, (bounds, color) in enumerate([(outer,(1,.48,.08)), (inner,(.18,1,.55)), (inner,(.32,.5,.66))]):
        m = Marker(ns='shadow_grid_preview', id=index, type=Marker.LINE_LIST)
        m.header.frame_id = grid.header.frame_id
        m.pose.orientation.w = 1
        m.lifetime = rospy.Duration(2)
        m.color.r, m.color.g, m.color.b = color
        m.color.a = .95 if index < 2 else .5
        m.scale.x = (.02,.012,.006)[index]
        b = [(lo*grid.resolution, hi*grid.resolution) for lo, hi in bounds]
        if index < 2:
            corners = [Point(x,y,z) for x in b[0] for y in b[1] for z in b[2]]
            for i in range(8):
                for bit in (1,2,4):
                    if not i & bit: m.points.extend([corners[i], corners[i|bit]])
        else:
            for i in range(-6,7):
                t = i*.5
                m.points.extend([Point(t,b[1][0],0),Point(t,b[1][1],0),Point(b[0][0],t,0),Point(b[0][1],t,0)])
        result.markers.append(m)
    return result


if __name__ == '__main__':
    rospy.init_node('phase4_grid_preview', anonymous=True)
    pub = rospy.Publisher('/phase4/view/grid_preview', MarkerArray, queue_size=1)
    msg = preview(make_grid())
    print('Preview only: /phase4/view/grid_preview • world • Ctrl+C to stop', flush=True)
    rate = rospy.Rate(2)
    while not rospy.is_shutdown():
        for m in msg.markers: m.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()
