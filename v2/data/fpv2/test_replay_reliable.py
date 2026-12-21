import tempfile,unittest
from pathlib import Path
from replay_reliable import receipt,read_stamps,seq_digest,qos_ok
from patch_ouster_reliable import reliable
class ExactDeliveryTests(unittest.TestCase):
    def test_exact_ns(self):
        n=1686285959111228201
        x=[n,n+1,n+2]
        self.assertTrue(receipt(x,x,0)['exact_ordered_match'])
        self.assertFalse(receipt(x,[n,n+2,n+1],0)['exact_ordered_match'])
        self.assertFalse(receipt(x,[n,n+2],0)['exact_ordered_match'])
        self.assertNotEqual(seq_digest(x),seq_digest([n+1,n+1,n+2]))
        self.assertFalse(receipt(x,x,1)['exact_ordered_match'])
    def test_read_stamps(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'imu.stamps';p.write_text('1686285959 111228201\n1686285959 111228202\n')
            self.assertEqual(read_stamps(p),([1686285959111228201,1686285959111228202],0))
            p.write_text('1686285959 1000000000\n')
            self.assertEqual(read_stamps(p),([],1))
    def test_qos(self):
        q={'qualification_pass':True,'sensor_subscriptions':{t:[dict(name='super_lio',reliability='1',durability='2')] for t in ('/lidar','/imu')}}
        r={'lidar_topic':'/lidar','imu_topic':'/imu'}
        self.assertTrue(qos_ok(q,r))
        q['sensor_subscriptions']['/lidar'][0]['reliability']='2'
        self.assertFalse(qos_ok(q,r))
    def test_patch_scoped(self):
        s='#include <algorithm>\nnamespace {\n  const auto ouster_policy = this->declare_parameter<std::string>(\n  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(\nvoid ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){\nvoid ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){'
        p=reliable(s)
        self.assertIn('replay_reliable", false',p)
        self.assertEqual(p.count('fpv2_trace_stamp('),3)
        self.assertIn('lidar_qos.reliable()',p)
        with self.assertRaises(ValueError):reliable(s.replace('imuHandler','badHandler'))
if __name__=='__main__':unittest.main()
