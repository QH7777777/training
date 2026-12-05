"""Initialize AMCL from Gazebo ground truth, only for the provided TB3 demo map."""
import math
import subprocess
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState


def main():
    rclpy.init()
    node = rclpy.create_node('initialize_tb3_sim_only')
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.1)
    client = node.create_client(GetState, '/amcl/get_state')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    deadline = time.monotonic()+90
    try:
        active = False
        while time.monotonic()<deadline:
            if client.wait_for_service(timeout_sec=1):
                future=client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                if future.done() and future.result().current_state.id==3 and pub.get_subscription_count():
                    active=True
                    break
            spin(.2)
        if not active:
            raise RuntimeError('AMCL not active or no /initialpose subscriber')
        values=[]
        while time.monotonic()<deadline:
            result=subprocess.run(['gz','model','-m','turtlebot3_waffle','-p'],capture_output=True,text=True,timeout=5)
            try:
                values=list(map(float,result.stdout.split()))
            except ValueError:
                values=[]
            if len(values)==6:
                break
            spin(.5)
        if len(values)!=6:
            raise RuntimeError('Gazebo pose unavailable')
        x,y,_,_,_,yaw=values
        msg=PoseWithCovarianceStamped()
        msg.header.frame_id='map'
        msg.pose.pose.position.x=x
        msg.pose.pose.position.y=y
        msg.pose.pose.orientation.z=math.sin(yaw/2)
        msg.pose.pose.orientation.w=math.cos(yaw/2)
        for index in (0,7,35):
            msg.pose.covariance[index]=.0025
        for _ in range(6):
            node.get_logger().info(f'Simulation-only initial pose x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}')
            pub.publish(msg)
            spin(.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
