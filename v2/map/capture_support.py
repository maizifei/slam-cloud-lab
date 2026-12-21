"""Record paired dense and downsampled scan-end observations."""
import sys,pathlib
from capture_split import Capture,CloudPose,rclpy,ExternalShutdownException
class DenseCapture(Capture):
    def __init__(self,root):
        super().__init__(root)
        self.dense=root/'dense';self.dense.mkdir()
        self.dense_manifest=(self.dense/'packets.txt').open('w',buffering=1);self.dense_n=0
        self.create_subscription(CloudPose,'/lio/map_observation_dense',self.dense_packet,20)
    def dense_packet(self,m):
        old=(self.root,self.packets,self.n)
        self.root,self.packets,self.n=self.dense,self.dense_manifest,self.dense_n
        try:
            self.packet(m);self.dense_n=self.n
        finally:self.root,self.packets,self.n=old
def main():
    rclpy.init();n=DenseCapture(pathlib.Path(sys.argv[1]))
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.dense_manifest.close();n.packets.close();n.odom.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
