"""3C display helpers adapted for ground shadow telemetry only."""
import json,math,rospy
from geometry_msgs.msg import PointStamped, Vector3Stamped
from std_msgs.msg import String,Float64
from visualization_msgs.msg import Marker
from visual import snapshot
from scenarios import NS

def stamp(ns):
    return rospy.Time(*divmod(ns, NS))


def send(pub, obj):
    pub.publish(String(data=json.dumps(obj, ensure_ascii=False, allow_nan=False)))


def marker(pub, when, xyz, color, shape, yaw=None):
    msg = Marker()
    msg.header.frame_id, msg.header.stamp = 'map', when
    msg.ns, msg.id = 'phase3_shadow', 0
    msg.action = Marker.ADD if xyz is not None else Marker.DELETE
    msg.lifetime = rospy.Duration(.35)
    msg.type = shape
    msg.pose.orientation.w = 1.
    if xyz is not None:
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = xyz
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = (*color, 1.)
    msg.scale.x, msg.scale.y, msg.scale.z = (.25, .06, .06) if shape == Marker.ARROW else (.13, .13, .13)
    if yaw is not None:
        msg.ns = 'heading'
        msg.scale.x = .65
        msg.pose.orientation.z = math.sin(math.radians(yaw)/2)
        msg.pose.orientation.w = math.cos(math.radians(yaw)/2)
    pub.publish(msg)


class Dashboard:
    def __init__(self):
        def pub(name, cls, latch=False):
            return rospy.Publisher('/phase3/view/'+name, cls, queue_size=128, latch=latch)
        self.raw = pub('ekf', String, True)
        self.status = pub('status', String, True)
        self.flags = pub('flags', Vector3Stamped)
        self.arrow = pub('heading', Marker, True)
        self.age = pub('age_ms', Float64)
        self.input_age = pub('ekf_age_ms', Float64)
        self.yaw = pub('yaw_deg', Float64)
        self.series = {key: (pub(key+'_position', PointStamped), pub(key+'_velocity', Vector3Stamped))
                       for key in ('ekf', 'authorized')}

    def vectors(self, key, ts, sample):
        p, v = PointStamped(), Vector3Stamped()
        p.header.frame_id = v.header.frame_id = 'map'
        p.header.stamp = v.header.stamp = ts
        p.point.x, p.point.y, p.point.z = sample['xyz']
        v.vector.x, v.vector.y, v.vector.z = sample['vel']
        position, velocity = self.series[key]
        position.publish(p)
        velocity.publish(v)

    def update(self, e, row):
        ts = stamp(e['now'])
        view = snapshot(e, row)
        raw, out = view['input'], view['output']
        if e['kind'] == 'begin':
            send(self.raw, {'event': 'WAITING'})
        if raw:
            send(self.raw, dict(raw, elapsed_s=e['t']/NS, now=e['now'], image_stamp=e.get('stamp')))
            if raw['xyz'] is not None:
                self.vectors('ekf', ts, raw)
            if raw['age_ms'] is not None:
                self.input_age.publish(Float64(data=raw['age_ms']))
        if e['kind'] == 'display':
            return
        flags = Vector3Stamped()
        flags.header.frame_id, flags.header.stamp = 'map', ts
        flags.vector.x = float(row['target_valid'])
        flags.vector.y = float(row['source'] == 'predicted')
        flags.vector.z = float(row['tracking_authorized'])
        self.flags.publish(flags)
        send(self.status, dict(scene='3D 实机影子 / 无控制输出',health=row['health'],ekf=row['ekf_status'],input_age_ms=row['input_age_ms'],
                               state=row['state'], source=row['source'], new_observation=e['kind']=='obs',
                               observation_allowed=row['observation_allowed'],
                               valid=row['target_valid'], authorized=row['tracking_authorized'],
                               age_ms=row['observation_age_ms'], yaw_intent_deg=row['yaw_intent_deg'],
                               frames=row['confirm_count'], reason=row['reason'], result=row['result'],
                               elapsed_s=e['t']/NS))
        if out:
            self.vectors('authorized', ts, out)
            self.age.publish(Float64(data=out['age_ms']))
        yaw = row['yaw_intent_deg']
        if yaw is not None:
            self.yaw.publish(Float64(data=yaw))
        marker(self.arrow, ts, row['body'] if yaw is not None else None,
               (.1, .85, 1.), Marker.ARROW, yaw)


