"""Real ROS retriever control with fake search workers/service: no geometric claims."""
import argparse,json,os,sys,tempfile,time
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import rclpy
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from kiss_matcher_localization.msg import LocalizationResult
assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from regional_bbs_retriever import RegionalRetriever
def database(i):
 return SimpleNamespace(region_id=i,map_sha='a'*64,library_sha='b'*64,profile_sha='c'*64,index=[1],close=lambda:None)
def main():
 rclpy.init()
 with tempfile.TemporaryDirectory(prefix='nav3_control_') as temp:
  a=argparse.Namespace(graph=dict(neighbors={'2':[3],'3':[2]}),budget=45.,failures=3,output=Path(temp),map=Path(temp)/'map',odom_body_frame='base_link')
  n=RegionalRetriever(a,database(2));calls=[]
  def call(req):
   calls.append(req.region_id);f=Future();f.set_result(SimpleNamespace(success=True,generation=len(calls),min_cloud_stamp_ns=0));return f
  n.client=SimpleNamespace(service_is_ready=lambda:True,call_async=call)
  def status(applied,reason,matched=False):
   m=LocalizationResult();m.completed_stamp=n.get_clock().now().to_msg();m.local_map_stamp=m.completed_stamp;m.applied=applied;m.matched=matched;m.reason=reason;n.tracking_status(m)
  def poll_until(predicate):
   deadline=time.monotonic()+3
   while not predicate() and time.monotonic()<deadline:n.poll_search();time.sleep(.005)
   assert predicate()
  try:
   status(True,'applied');now=n.get_clock().now().nanoseconds
   n.region_update(String(data=json.dumps(dict(stamp_ns=now,last_reliable_stamp_ns=now,region_id=3,last_reliable_region=3))))
   status(False,'prior_registration_rejected');assert n.policy.plan==[3,2]
   with patch('regional_bbs_retriever.BbsDatabase',side_effect=lambda *a:database(3)),patch('regional_bbs_retriever.validate_sensor_config'):
    poll_until(lambda:n.recovery_generation==1)
   assert calls==[3] and n.db.region_id==3 and n.db.packet_reason=='bbs_competitors_complete'
   for _ in range(3):status(False,'initialization_tf_unavailable')
   assert n.policy.failures==0
   for _ in range(3):status(False,'initialization_no_valid_candidate')
   assert n.policy.failures==3
   # Time budget satisfied: handoff next to anchor's one-hop neighbor only.
   n.policy.started=time.monotonic()-46
   with patch('regional_bbs_retriever.BbsDatabase',side_effect=lambda *a:database(2)),patch('regional_bbs_retriever.validate_sensor_config'):
    poll_until(lambda:n.recovery_generation==2)
   assert calls==[3,2] and n.db.region_id==2
   status(True,'applied');assert n.policy.tracking and not n.policy.plan
   cloud=PointCloud2();cloud.header.frame_id='odom';cloud.header.stamp.sec=100;n.last_cloud=100*10**9;n.cloud(cloud)
   cloud.header.stamp.sec=99
   try:n.cloud(cloud);raise AssertionError('input rollback accepted')
   except RuntimeError as error:assert '时间戳回退' in str(error)
   print('PASS duplicate cloud ignored; input rollback fails closed')
   print('PASS current reliable region before startup region; atomic service ack/model swap; BBS packet protocol; TF waits excluded; failed-region budget; neighbor switch; recovery stops rotation')
  finally:n.close_search();n.destroy_node()
 rclpy.shutdown()
if __name__=='__main__':main()
