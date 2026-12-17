"""Contract tests with real PfadeNode.step and mocked ROS messages, no motors or ROS."""
from pathlib import Path
import sys, unittest, time
from types import SimpleNamespace as NS
from unittest.mock import MagicMock,patch
import numpy as np
here = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(here))
class Marker:
    DELETEALL=3
    LINE_STRIP=4
    ADD=0
    CYLINDER=3
    SPHERE=2
    def __init__(self):
        self.header=NS()
        self.pose=NS(position=NS(),orientation=NS())
        self.scale=NS()
        self.color=NS()
names='rclpy rclpy.duration rclpy.node rclpy.qos rclpy.time tf2_ros torch geometry_msgs.msg builtin_interfaces.msg nav_msgs.msg sensor_msgs.msg visualization_msgs.msg'.split()
mocks={n:MagicMock() for n in names}
mocks['rclpy.node'].Node=object
mocks['tf2_ros'].TransformException=LookupError
mocks['visualization_msgs.msg'].Marker=Marker
mocks['visualization_msgs.msg'].MarkerArray=NS
mocks['geometry_msgs.msg'].Point=NS
with patch.dict(sys.modules,mocks):
    import integration as app

class Test(unittest.TestCase):
    def setUp(self):
        with np.load(here/'tests/example.npz') as data:
            self.data={k:data[k] for k in data.files}
        a=self.data
        n=self.n=object.__new__(app.Auswahl)
        n.scan=NS(header=NS(stamp=NS(sec=10,nanosec=0),frame_id='laser'),
            ranges=a['ranges'],angle_min=a['start'],angle_increment=a['step'],range_min=.01,range_max=12.)
        n.now=lambda:10.1
        n.tf_buffer=MagicMock()
        n.tf_buffer.lookup_transform.return_value.transform=NS(translation=NS(x=.074,y=0.),rotation=NS(x=0.,y=0.,z=0.,w=1.))
        n.goal_msg=NS()
        n.goal_recv=time.monotonic()
        n.pub=MagicMock()
        n.report=MagicMock()
        n.get_logger=MagicMock()
        n.policy=app.Config()
        n.k=10
        n.cfg={}
        n.model_dir='.'
        n.mod=MagicMock()
        n.model=None
        n.seed=n.n_done=0
        n.t_net=[]
        n.t_last_log=time.time()
        n.showing=True
        n.mod.ziehen.return_value=a['paths']
        n.package_for_scan=lambda *args: (dict(goal=a['goal'],lidar=None,cond=None),None)
    def cleared(self):
        self.n.step()
        arr=self.n.pub.publish.call_args.args[0]
        self.assertEqual(len(arr.markers),1)
        self.assertEqual(arr.markers[0].action,Marker.DELETEALL)
    def test_batch(self):
        self.n.step()
        self.assertEqual(self.n.report.call_args.kwargs['selected_id'],8)
        m=self.n.pub.publish.call_args.args[0].markers
        self.assertEqual(len(m),12)
        self.assertEqual(m[9].color.b,1.)
        self.assertEqual(m[9].points[0].x,0.)
    def test_time(self):
        self.n.now=lambda:10.67
        self.cleared()
    def test_slow_check(self):
        self.n.now=MagicMock(side_effect=[10.4,10.6])
        self.cleared()
    def test_tilt(self):
        self.n.tf_buffer.lookup_transform.return_value.transform.rotation.y=.1
        self.cleared()
    def test_missing_tf(self):
        self.n.tf_buffer.lookup_transform.side_effect=LookupError
        self.cleared()
    def test_no_goal(self):
        self.n.package_for_scan=lambda *a:(None,'kein Ziel')
        self.cleared()
    def test_expired(self):
        self.n.goal_recv-=5
        self.cleared()
    def test_shape(self):
        self.n.mod.ziehen.return_value=np.zeros((10,20,3))
        self.cleared()
    def test_stop(self):
        self.n.mod.ziehen.return_value[0]=0
        self.n.step()
        self.assertIsNone(self.n.report.call_args.kwargs['selected_id'])
    def test_missing_scan_data(self):
        self.n.scan.ranges=np.full(1450,np.inf)
        self.cleared()
if __name__=='__main__': unittest.main()
