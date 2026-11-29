"""ROS 를 쓸 때 반복되는 작은 도우미 함수들.

이 패키지의 프로그램은 스레드 하나로 돕니다. "요청을 보내고 -> 끝날 때까지 기다린다"를
위에서 아래로 순서대로 실행하고, 기다리는 동안 노드를 spin 해서 그사이 도착하는
메시지(큐브 위치, 관절 값, 요청의 답)를 처리합니다.

그래서 기다릴 때는 time.sleep 대신 아래 wait_for / spin_sleep 을 씁니다.
time.sleep 으로 기다리면 그동안 메시지를 하나도 받지 못합니다.
"""
import time

import rclpy
from geometry_msgs.msg import Pose as PoseMsg

from .geometry import Pose


class RosTimeout(TimeoutError):
    """ROS 쪽에서 제때 답이 오지 않았을 때."""


def wait_for(node, future, timeout, what):
    """요청의 답(future)이 올 때까지 spin 하며 기다렸다가 답을 돌려줍니다."""
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RosTimeout(f'timed out after {timeout:.0f} s waiting for {what}')
    return future.result()


def spin_sleep(node, seconds):
    """seconds 초 동안 기다립니다. 기다리는 동안 도착하는 메시지는 계속 처리합니다."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))


def call_action(node, client, goal, timeout, what):
    """액션(시간이 걸리는 동작)을 요청하고 끝날 때까지 기다립니다. (상태, 결과)를 돌려줍니다."""
    handle = wait_for(node, client.send_goal_async(goal), 10.0, f'{what} goal acceptance')
    if not handle.accepted:
        raise RuntimeError(f'{what}: goal rejected by the action server')
    answer = wait_for(node, handle.get_result_async(), timeout, f'{what} result')
    return answer.status, answer.result


def to_pose_msg(pose):
    """우리 Pose -> ROS 메시지."""
    msg = PoseMsg()
    msg.position.x, msg.position.y, msg.position.z = [float(v) for v in pose.position]
    (msg.orientation.x, msg.orientation.y,
     msg.orientation.z, msg.orientation.w) = [float(v) for v in pose.orientation]
    return msg


def from_pose_msg(msg):
    """ROS 메시지 -> 우리 Pose."""
    return Pose(
        (msg.position.x, msg.position.y, msg.position.z),
        (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w),
    )
