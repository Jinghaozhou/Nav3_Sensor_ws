"""Synthetic protocol/geometry checks, never field accuracy. Requires isolated domain."""
import hashlib,json,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
import numpy as np
import yaml,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Transform,TransformStamped
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster
from tf2_msgs.msg import TFMessage
from kiss_matcher_localization.msg import KeyframeCandidates,LocalizationResult
from kiss_matcher_localization.srv import ConfigureRecovery,Relocalize
assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from local_map_window import build_cloud

def main():
 rclpy.init();node=Node('regional_recovery_test');br=TransformBroadcaster(node)
 local=node.create_publisher(PointCloud2,'/test/local',10)
 candidates=node.create_publisher(KeyframeCandidates,'/localization/keyframe_candidates',10)
 transforms=[];node.create_subscription(TFMessage,'/tf',lambda m:transforms.extend(x for x in m.transforms if x.header.frame_id=='map' and x.child_frame_id=='odom'),30)
 results=[];node.create_subscription(LocalizationResult,'/localization/status',results.append,QoSProfile(depth=30,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 client=node.create_client(ConfigureRecovery,'/localization/configure_recovery')
 rng=np.random.default_rng(17);xyz=rng.uniform([-3,-3,-1],[3,3,2],(4500,3)).astype('f4')
 generation=0;region=2;lib='a'*64;profile='b'*64;bad=False;send=True
 with tempfile.TemporaryDirectory(prefix='nav3_recovery_') as temp:
  t=Path(temp);mapfile=t/'map.pcd'
  data=np.zeros(len(xyz)*2,dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4'),('region_id','<i4')])
  data['x'],data['y'],data['z']=np.vstack([xyz,xyz+[20,0,0]]).T
  data['region_id'][:len(xyz)]=2;data['region_id'][len(xyz):]=10
  mapfile.write_bytes((f'VERSION 0.7\nFIELDS x y z intensity region_id\nSIZE 4 4 4 4 4\nTYPE F F F F I\nCOUNT 1 1 1 1 1\nWIDTH {len(data)}\nHEIGHT 1\nPOINTS {len(data)}\nDATA binary\n').encode()+data.tobytes())
  mapsha=hashlib.sha256(mapfile.read_bytes()).hexdigest()
  (t/'labels.csv').write_text('region_id,region_name\n2,space_2\n10,space_10\n')
  (t/'profile.yaml').write_text(yaml.safe_dump(dict(schema_version=1,map_frame='map',base_frame='base_link',regions=[dict(region_id=i,dynamic_candidates_only=True,seeds=[]) for i in [2,10]])))
  cmd=['/home/pc/Nav3_ws/install/lib/kiss_matcher_localization/navigation_localizer','--ros-args','-r','__ns:=/localization']
  params=dict(map_pcd=str(mapfile),region_labels_csv=str(t/'labels.csv'),initial_region='space_2',local_map_topic='/test/local',region_multistart_enabled='true',region_seed_file=str(t/'profile.yaml'),use_prior_tracking='true',candidate_source='bbs',keyframe_initialization_enabled='true',keyframe_region_id=2,keyframe_expected_candidates=1,keyframe_library_sha256=lib,keyframe_profile_sha256=profile,verbose='false',periodic_interval_sec=1.,retry_interval_sec=1.)
  for k,v in params.items():cmd+=['-p',f'{k}:={v}']
  log=(t/'node.log').open('w');proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  def tick():
   assert proc.poll() is None,(t/'node.log').read_text()[-3000:]
   stamp=node.get_clock().now().to_msg();ns=stamp.sec*10**9+stamp.nanosec
   tf=TransformStamped();tf.header.frame_id='odom';tf.header.stamp=stamp;tf.child_frame_id='base_link';tf.transform.rotation.w=1.;br.sendTransform(tf)
   cloud=build_cloud(stamp,'odom',xyz+100 if bad else xyz-[.4,0,0]);local.publish(cloud)
   if send:
    m=KeyframeCandidates();m.cloud=cloud;m.region_id=region;m.ready=True;m.reason='bbs_competitors_complete';m.window_start_ns=ns-900_000_000;m.map_sha256=mapsha;m.library_sha256=lib;m.profile_sha256=profile;m.recovery_generation=generation
    tf2=Transform();tf2.rotation.w=1.;tf2.translation.x=.4;m.map_to_odom=[tf2];m.ids=['candidate'];m.scores=[1.];candidates.publish(m)
   rclpy.spin_once(node,timeout_sec=.08)
  def until(predicate,seconds=18):
   end=time.monotonic()+seconds
   while not predicate() and time.monotonic()<end:tick()
   assert predicate(),[(x.matched,x.applied,x.reason) for x in results[-12:]]
  def request(target,library=None):
   until(client.service_is_ready)
   r=ConfigureRecovery.Request();r.region_id=target;r.map_sha256=mapsha;r.library_sha256=library or lib;r.profile_sha256=profile;r.expected_candidates=1
   f=client.call_async(r);until(f.done);return f.result()
  try:
   assert not request(10).success # Never initialized.
   until(lambda:any(x.applied for x in results))
   assert any(x.reason=='initialization_wait_confirmation' for x in results)
   assert not request(10).success # Healthy tracking is not reset.
   preview=node.create_client(Relocalize,'/localization/relocalize');until(preview.service_is_ready)
   req=Relocalize.Request();req.apply_if_safe=False;f=preview.call_async(req);until(f.done)
   assert f.result().result.matched and not f.result().result.applied
   send=False;r=request(2);assert r.success and r.generation==1
   generation=r.generation;send=True;count=len(results)
   until(lambda:any(x.applied for x in results[count:]))
   bad=True
   until(lambda:results[-1].reason=='prior_registration_rejected')
   assert not request(10,'invalid').success
   send=False;r=request(10);assert r.success and r.generation==2
   # Return to the same original model: old same-hash packets must still fail.
   r=request(2);assert r.success and r.generation==3
   until(lambda:bool(transforms));assert abs(transforms[-1].transform.translation.x-.4)<.01
   bad=False;send=True
   until(lambda:results[-1].reason=='recovery_packet_before_switch')
   count=len(results);generation=r.generation
   until(lambda:any(x.applied for x in results[count:]))
   recovered=results[count:]
   assert any(x.matched and not x.applied and x.reason=='initialization_wait_confirmation' for x in recovered)
   assert not request(10).success
   print('PASS never-initialized/healthy/malformed guards; atomic model switch; same-model old epoch rejected; two-window recovery; accepted TF retained (no reset).')
   print(json.dumps([(x.matched,x.applied,x.reason) for x in results],ensure_ascii=False))
  finally:
   if proc.poll() is None:
    os.killpg(proc.pid,signal.SIGINT)
    try:proc.wait(timeout=8)
    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
   log.close();print((t/'node.log').read_text()[-1200:])
 node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
