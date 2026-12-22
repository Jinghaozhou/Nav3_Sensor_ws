#!/usr/bin/python3
"""整机BBS恢复：最后可靠区优先、候选邻区轮询；仅定位器能应用TF。"""
import argparse,json,time
from pathlib import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from kiss_matcher_localization.srv import ConfigureRecovery
from bbs_retriever import BbsRetriever
from bbs_database import BbsDatabase,bbs_config_for_region
from keyframe_database import validate_sensor_config
from region_profiles import ROOT
from recovery_policy import RecoveryPolicy

class RegionalRetriever(BbsRetriever):
    def __init__(self,a,db):
        self.blocked=False;self.loading=None;self.call=None;self.staged=None;self.switch_region=None
        self.recovery_generation=0;self.last_result_ns=0;self.last_evidence=None;self.last_clock=None;self.retry_service=0.
        self.policy=RecoveryPolicy(a.graph['neighbors'],a.budget,a.failures)
        super().__init__(a,db)
        self.client=self.create_client(ConfigureRecovery,'/localization/configure_recovery')
        self.create_subscription(String,'/localization/current_region',self.region_update,10)
        self.recovery_pub=self.create_publisher(String,'/localization/region_recovery',10)
        self.events=(a.output/'region_recovery.jsonl').open('x')
    def note(self,event,**data):
        d=dict(event=event,stamp_ns=self.get_clock().now().nanoseconds,last_reliable_region=self.policy.last_reliable,**data)
        self.events.write(json.dumps(d,ensure_ascii=False)+'\n');self.events.flush()
        self.recovery_pub.publish(String(data=json.dumps(d,ensure_ascii=False)))
        self.get_logger().info('区域恢复：'+json.dumps(d,ensure_ascii=False))
    def cloud(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if self.last_cloud is not None and stamp<self.last_cloud:
            self.blocked=True;self.invalidate_work()
            self.note('input_time_reset_restart_required')
            raise RuntimeError('点云时间戳回退，停止区域恢复；请重新启动整轮会话')
        if stamp==self.last_cloud:return
        super().cloud(msg)
    def region_update(self,msg):
        try:
            d=json.loads(msg.data);now=self.get_clock().now().nanoseconds
            if 0<=now-d['stamp_ns']<=2_000_000_000 and 0<=now-d['last_reliable_stamp_ns']<=10_000_000_000 and d['region_id']>0:
                self.policy.reliable(d['last_reliable_region'])
        except (ValueError,KeyError,TypeError):pass
    def tracking_status(self,msg):
        n=msg.completed_stamp.sec*10**9+msg.completed_stamp.nanosec
        if n<=self.last_result_ns:return
        self.last_result_ns=n
        was_tracking=self.policy.tracking
        super().tracking_status(msg)
        if msg.applied:
            recovering=bool(self.policy.plan);self.policy.applied();self.blocked=False
            if recovering:self.note('recovered',region=self.db.region_id)
        else:
            self.policy.lost()
            if was_tracking:self.note('tracking_lost',search_plan=self.policy.plan)
            if self.policy.plan and self.policy.started is None:self.blocked=True
            stamp=msg.local_map_stamp.sec*10**9+msg.local_map_stamp.nanosec
            # Infrastructure waits are not evidence that a region is wrong.
            geometric=msg.reason in ('registration_rejected','initialization_no_valid_candidate','initialization_ambiguous','jump_exceeds_limit')
            if stamp and stamp!=self.last_evidence and (msg.reason=='initialization_wait_confirmation' or geometric):
                self.last_evidence=stamp;self.policy.evidence(time.monotonic(),msg.reason=='initialization_wait_confirmation')
    def searching_enabled(self):
        return not self.blocked and super().searching_enabled()
    def unavailable(self,why):
        if hasattr(self,'policy') and any(x in why for x in ('bbs_competitor_search_incomplete','bbs_no_occupancy_candidate','BBS worker response timeout')):
            stamp=self.dispatched_ns
            if stamp is not None and stamp!=self.last_evidence:
                self.last_evidence=stamp;self.policy.evidence(time.monotonic())
        super().unavailable(why)
    def load_region(self,region):
        if region==self.db.region_id:return self.db
        db=BbsDatabase(self.a.map,bbs_config_for_region(region),self.a.output/f'bbs_space_{region}_{time.time_ns()}')
        db.packet_reason='bbs_competitors_complete'
        try:validate_sensor_config(ROOT/'mid360_robot.yaml',db)
        except Exception:db.close();raise
        return db
    def poll_search(self):
        if self.closing:return
        clock=self.get_clock().now().nanoseconds
        if self.last_clock is not None and clock<self.last_clock:
            self.blocked=True;self.invalidate_work();self.note('time_reset_restart_required');raise RuntimeError('时钟回退，停止区域恢复；请重新启动本轮整机会话')
        self.last_clock=clock
        now=time.monotonic()
        if self.loading is not None:
            if not self.loading.done():return
            f=self.loading;self.loading=None
            try:self.staged=f.result()
            except Exception as e:
                self.note('model_unavailable',region=self.switch_region,reason=str(e))
                self.policy.armed(now-self.policy.budget);self.policy.failures=self.policy.required
                return
        if self.staged is not None and self.call is None:
            if self.policy.tracking or not self.policy.plan:
                if self.staged is not self.db:self.staged.close()
                self.staged=None;self.blocked=not self.policy.tracking;return
            if now<self.retry_service or not self.client.service_is_ready():return
            d=self.staged;r=ConfigureRecovery.Request();r.region_id=d.region_id;r.map_sha256=d.map_sha;r.library_sha256=d.library_sha;r.profile_sha256=d.profile_sha;r.expected_candidates=len(d.index)
            self.call=self.client.call_async(r);return
        if self.call is not None:
            if not self.call.done():return
            try:r=self.call.result()
            except Exception as e:self.note('switch_service_error',reason=str(e));r=None
            self.call=None
            if r is not None and r.success:
                old=self.db;self.db=self.staged;self.staged=None
                if old is not self.db:old.close()
                self.invalidate_work();self.clouds.clear();self.last_query=None;self.last_evidence=None
                self.recovery_generation=r.generation;self.policy.armed(now);self.blocked=False
                self.note('search_region',region=self.db.region_id,min_cloud_stamp_ns=r.min_cloud_stamp_ns)
            else:
                self.retry_service=now+2.
                if self.policy.tracking:
                    if self.staged is not self.db:self.staged.close()
                    self.staged=None;self.blocked=False
            return
        desired=self.policy.desired(now)
        if desired is not None:
            self.blocked=True;self.invalidate_work()
            # Drain the old worker first; never close its pipes during search.
            if self.future is not None:
                super().poll_search();return
            self.switch_region=desired;self.loading=self.search_executor.submit(self.load_region,desired)
            return
        super().poll_search()
    def close_search(self):
        super().close_search()
        if self.loading is not None:
            try:
                db=self.loading.result()
                if db is not self.db:db.close()
            except Exception:pass
        if self.staged is not None and self.staged is not self.db:self.staged.close()
        if self.file:self.file.close()
        self.events.close()

def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--map',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--adjacency',type=Path,default=ROOT/'config/region_adjacency.json');p.add_argument('--budget',type=float,default=45.);p.add_argument('--failures',type=int,default=3);p.add_argument('--odom-body-frame',default='base_link',choices=['base_link','imu_link']);a,ros=p.parse_known_args()
 a.graph=json.loads(a.adjacency.read_text())
 if {int(k) for k in a.graph['neighbors']} != set(range(1,14)):raise ValueError('邻接表必须包含全部13区')
 db=BbsDatabase(a.map,a.config,a.output)
 if a.graph['map_sha256']!=db.map_sha:db.close();raise ValueError('adjacency/map mismatch')
 rclpy.init(args=ros);node=None
 try:node=RegionalRetriever(a,db);rclpy.spin(node)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  if node:node.close_search();node.destroy_node()
  db.close()
  if node is not None and node.db is not db:node.db.close()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
