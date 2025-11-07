import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
from tf_transformations import quaternion_inverse, quaternion_multiply
from scipy.spatial.transform import Rotation

def euler_to_quaternion(roll, pitch, yaw):
    """
    Convert Euler angles (in degrees) to quaternion using scipy
    Parameters:
        roll: rotation around x-axis (degrees)
        pitch: rotation around y-axis (degrees)
        yaw: rotation around z-axis (degrees)
    Returns:
        quaternion [x, y, z, w]
    """
    # 使用scipy的Rotation类进行转换（XYZ顺序，即roll-pitch-yaw）
    r = Rotation.from_euler('xyz', [roll, pitch, yaw], degrees=True)
    quat = r.as_quat()  # 返回 [x, y, z, w] 格式
    return quat

def combine_transforms(inverse_second=True):
        import numpy as np
        from tf_transformations import quaternion_inverse, quaternion_multiply, quaternion_matrix, quaternion_from_matrix

        # t1: fake_link -> color_optical
        # t2: camera_link -> color_optical
        # Want fake_link -> camera_link

        # 提取平移
        t1_pos = np.array([
            0, 0, 0,
        ])
        t2_pos = np.array([
            0.000, -0.030, -0.000,
        ])
        quat = euler_to_quaternion(
           -90.0, 0.0, -90.0
        )
        q1 = np.array([
            quat[0],
            quat[1],
            quat[2],
            quat[3],
        ])
        q2 = np.array([
            -0.499, 0.501, -0.500, 0.501,
        ])

        if inverse_second:
            # 计算 t2 的逆变换（color_optical->camera_link）
            print("Inverting second transform")
            q2_inv = quaternion_inverse(q2)
            t2_inv_pos = -np.dot(quaternion_matrix(q2_inv)[:3, :3], t2_pos)
            q2 = q2_inv
            t2_pos = t2_inv_pos

        # 组合变换
        q_result = quaternion_multiply(q1, q2)
        t_result = t1_pos + np.dot(quaternion_matrix(q1)[:3, :3], t2_pos)

        result = TransformStamped()
        result.header.frame_id = 'fake_link'
        result.child_frame_id = 'camera_link'
        result.transform.translation.x = float(t_result[0])
        result.transform.translation.y = float(t_result[1])
        result.transform.translation.z = float(t_result[2])
        result.transform.rotation.x = float(q_result[0])
        result.transform.rotation.y = float(q_result[1])
        result.transform.rotation.z = float(q_result[2])
        result.transform.rotation.w = float(q_result[3])
        return result

tf_res = combine_transforms()
print(tf_res.transform.translation.x, tf_res.transform.translation.y, tf_res.transform.translation.z)
print(tf_res.transform.rotation.x, tf_res.transform.rotation.y, tf_res.transform.rotation.z, tf_res.transform.rotation.w)