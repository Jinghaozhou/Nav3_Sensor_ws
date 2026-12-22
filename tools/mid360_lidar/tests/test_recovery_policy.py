import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from recovery_policy import RecoveryPolicy
class PolicyTests(unittest.TestCase):
 def make(self):
  p=RecoveryPolicy({'10':[11,12],'11':[10],'12':[10]});p.applied();p.reliable(10);p.lost();return p
 def test_initialization_does_not_guess_region(self):
  p=RecoveryPolicy({'10':[]});p.lost();self.assertIsNone(p.desired(100))
 def test_priority_and_one_hop_only(self):
  p=self.make();self.assertEqual(p.desired(0),10);p.armed(0)
  for _ in range(3):p.evidence(10)
  self.assertIsNone(p.desired(44));self.assertEqual(p.desired(45),11);p.armed(45)
  for _ in range(3):p.evidence(60)
  self.assertEqual(p.desired(90),12);p.armed(90)
  for _ in range(3):p.evidence(110)
  self.assertIsNone(p.desired(135));self.assertIsNone(p.desired(144));self.assertEqual(p.desired(145),10)
 def test_waits_do_not_exhaust_region(self):
  p=self.make();p.armed(0);self.assertIsNone(p.desired(1000))
 def test_confirmation_is_not_interrupted(self):
  p=self.make();p.armed(0)
  for _ in range(3):p.evidence(10)
  p.evidence(40,True);self.assertIsNone(p.desired(50));self.assertEqual(p.desired(71),11)
 def test_lost_tracking_freezes_reliable_anchor(self):
  p=self.make();p.reliable(12);self.assertEqual(p.last_reliable,10)
  p.applied();self.assertIsNone(p.desired(100));p.reliable(12);p.lost();self.assertEqual(p.desired(101),12)
 def test_invalid_graph_rejected(self):
  with self.assertRaises(ValueError):RecoveryPolicy({'10':[11],'11':[]})
 def test_time_reset_clears_anchor(self):
  p=self.make();p.reset();self.assertEqual(p.last_reliable,0);self.assertIsNone(p.desired(100))
if __name__=='__main__':unittest.main()
