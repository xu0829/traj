import json,rospy
from std_msgs.msg import String
from scenarios import NS

def send(pub, obj):
    pub.publish(String(data=json.dumps(obj, ensure_ascii=False, allow_nan=False)))

class Dashboard:
    def __init__(self):
        self.status=rospy.Publisher('/phase3/view/status',String,queue_size=128,latch=True)
    def update(self,e,row):
        if e['kind']=='display':return
        send(self.status, dict(scene='3D 实机影子 / 无控制输出',health=row['health'],ekf=row['ekf_status'],input_age_ms=row['input_age_ms'],
                               state=row['state'], source=row['source'], new_observation=e['kind']=='obs',
                               observation_allowed=row['observation_allowed'],
                               valid=row['target_valid'], authorized=row['tracking_authorized'],
                               age_ms=row['observation_age_ms'], yaw_intent_deg=row['yaw_intent_deg'],
                               frames=row['confirm_count'], reason=row['reason'], result=row['result'],
                               elapsed_s=e['t']/NS))
