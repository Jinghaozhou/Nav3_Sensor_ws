"""Tracker TF/label/status integration, synthetic geometry in isolated ROS domain."""
import argparse,hashlib,json,os,sys,tempfile,time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from kiss_matcher_localization.msg import LocalizationResult
from std_msgs.msg import String
assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from region_tracker import RegionTracker
def main():
 rclpy.init()
 with tempfile.TemporaryDirectory(prefix='nav3_region_') as temp:
  t=Path(temp);(t/'map').write_bytes(b'synthetic map')
  rng=np.random.default_rng(1);xyz=np.vstack([rng.uniform(-.5,.5,(200,3)),rng.uniform(-.5,.5,(200,3))+[5,0,0]])
  np.savez(t/'regions.npz',xyz=xyz,labels=np.repeat([10,11],200))
  digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
  (t/'manifest.json').write_text(json.dumps(dict(map_sha256=digest(t/'map'),index_sha256=digest(t/'regions.npz'))))
  n=RegionTracker(argparse.Namespace(index=t,map=t/'map',output=t/'out',pose_frame='base_link'))
  states=[];n.create_subscription(String,'/localization/current_region',lambda m:states.append(json.loads(m.data)),10)
  def run(x,applied,seconds):
   end=time.monotonic()+seconds
   while time.monotonic()<end:
    stamp=n.get_clock().now().to_msg();tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_link';tf.header.stamp=stamp;tf.transform.translation.x=float(x);tf.transform.rotation.w=1.
    n.tf_buffer.set_transform(tf,'test_only')
    status=LocalizationResult();status.completed_stamp=stamp;status.applied=applied;n.on_status(status)
    rclpy.spin_once(n,timeout_sec=.05)
  try:
   run(0,True,3.5);assert states[-1]['region_id']==10 and states[-1]['last_reliable_region']==10,states[-1]
   run(5,True,3.5);assert states[-1]['region_id']==11 and states[-1]['last_reliable_region']==11,states[-1]
   run(0,False,1.);assert states[-1]['region_id']==0 and states[-1]['last_reliable_region']==11,states[-1]
   events=[json.loads(x) for x in (t/'out/region_transitions.jsonl').read_text().splitlines()]
   assert any(x['kind']=='transition' and x['from_region']==10 and x['to_region']==11 for x in events),events
   print('PASS base_link TF classification; 2s/3-stamp confirmation; transition; loss reports unknown and retains reliable space_11')
  finally:n.destroy_node()
 rclpy.shutdown()
if __name__=='__main__':main()
