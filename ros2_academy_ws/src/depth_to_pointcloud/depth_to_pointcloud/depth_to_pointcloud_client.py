import os
import copy

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R

import rclpy
from rclpy.node import Node

import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped 

from ament_index_python.packages import get_package_share_directory

from academy_robot_common_msgs.srv import GrabPose
from depth_to_pointcloud_msgs.srv import GrabPointCloud


class PointCloudRegistration(Node):
    def __init__(self):
        super ().__init__('PointCloudRegistartion')

    # Create service to execute everything in this node
        self.srv = self.create_service(GrabPose, "grab_pose_service", self.handle_request)

    # Send request to get pointcloud and register it afterwards
        self.cli = self.create_client(GrabPointCloud, 'grab_pc_srv')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for service...')

        self.get_logger().info("GrabPose service ready.")

    def handle_request(self, request, response):
        req = GrabPointCloud.Request()
        req.request = True
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        res = future.result()
        arr = pc2.read_points_numpy(res.cloud, field_names=("x", "y", "z"))
        arr = np.asarray(arr, dtype=np.float64)
        arr = arr[~np.isnan(arr).any(axis=1)]

    # Convert obtained points to o3d pointcloud
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(arr)
        self.get_logger().info(f"pcd points: {len(pcd.points)}")

    # Flip to face camera
        transform_matrix = np.array([
            [1, 0, 0, 0],
            [0, -1, 0, 0],
            [0, 0, -1, 0],
            [0, 0, 0, 1]
        ])
        pcd.transform(transform_matrix)
        o3d.visualization.draw_geometries([pcd], window_name="Received Point Cloud")

    # Convert screw mesh to pcd
        pcd2 = self.get_mesh_as_pcd()

    # Crop around detecetd object
        box = o3d.geometry.AxisAlignedBoundingBox(
                        min_bound=[-0.2, 0, -1],  # x, y, z
                        max_bound=[0.2, 1, 1]
                    )
        best_pcd = pcd.crop(box)

    # More filtering to reduce elongation along z axis effect
        best_pcd = self.cut_along_z(best_pcd)
        o3d.visualization.draw_geometries([best_pcd], window_name="Downsampled Point Cloud")

    # Apply registration algorithm
        T = self.register(pcd2, best_pcd)

    # Display regitsration result
        mesh_copy = copy.deepcopy(pcd2)
        object_copy = copy.deepcopy(best_pcd)
        mesh_copy.paint_uniform_color([1.0, 0.0, 0.0])  # red
        mesh_copy.transform(T)

        best_pcd.paint_uniform_color([0.0, 1.0, 0.0])  # green
        evaluation = o3d.pipelines.registration.evaluate_registration(
                mesh_copy, object_copy, 0.02)
        o3d.visualization.draw_geometries([mesh_copy, object_copy])
        object_pose = self.transform_to_pose(T, "robot_front_rgbd_camera_depth_frame")
        response.pose = object_pose
        return response



    def cut_along_z(self, pcd, lower=45, upper=55):
        points = np.asarray(pcd.points)

        z_low = np.percentile(points[:, 2], lower)
        z_high = np.percentile(points[:, 2], upper)

        idx = np.where((points[:, 2] > z_low) & (points[:, 2] < z_high))[0]
        sampled_pcd = pcd.select_by_index(idx)
        voxel_size = 0.001  
        sampled_pcd = sampled_pcd.voxel_down_sample(voxel_size)
        return sampled_pcd
    
    def transform_to_pose(self, T, frame_id) -> PoseStamped:
        pose = PoseStamped()

        # Translation
        pose.pose.position.x = float(T[0, 3])
        pose.pose.position.y = float(T[1, 3])
        pose.pose.position.z = float(T[2, 3])

        # Rotation
        rotation_matrix = T[:3, :3]
        quat = R.from_matrix(rotation_matrix).as_quat()  # [x, y, z, w]

        pose.pose.orientation.x = float(quat[0])
        pose.pose.orientation.y = float(quat[1])
        pose.pose.orientation.z = float(quat[2])
        pose.pose.orientation.w = float(quat[3])

        pose.header.frame_id = frame_id
        return pose

    def preprocess_point_cloud(self, pcd, voxel_size):

        radius_normal = voxel_size * 2
        pcd.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=radius_normal, max_nn=30)
        )

        radius_feature = voxel_size * 5
        pcd_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
            pcd,
            o3d.geometry.KDTreeSearchParamHybrid(radius=radius_feature, max_nn=100)
        )

        return pcd, pcd_fpfh


    def icp_registration(self, source, target, voxel_size, result_ransac):
        distance_threshold = voxel_size * 1.0
        result = o3d.pipelines.registration.registration_icp(
            source,
            target,
            distance_threshold,
            result_ransac.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane()
        )
        return result
    def execute_global_registration(self, source_down, target_down, source_fpfh,
                                    target_fpfh, voxel_size):
        distance_threshold = voxel_size * 1


        result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            source_down, target_down, source_fpfh, target_fpfh, True,
            distance_threshold,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
            3, [
                o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(
                    0.9),
                o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(
                    distance_threshold)
            ], o3d.pipelines.registration.RANSACConvergenceCriteria(100000, 0.999))
        return result

    def register( self, pcd_: o3d.geometry.PointCloud, pcd__: o3d.geometry.PointCloud) -> np.ndarray:
        voxel_size = 0.01

        source_down, source_fpfh = self.preprocess_point_cloud(pcd_, voxel_size)
        target_down, target_fpfh = self.preprocess_point_cloud(pcd__, voxel_size)

        result_ransac = self.execute_global_registration(
            source_down,
            target_down,
            source_fpfh,
            target_fpfh,
            voxel_size
        )
        voxel_size = 0.001
        result_icp = self.icp_registration(
            pcd_,
            pcd__,
            voxel_size,
            result_ransac
        )
        result_icp2 = self.icp_registration(
            pcd_,
            pcd__,
            voxel_size,
            result_icp
        )
        return result_icp2.transformation


    def get_mesh_as_pcd(self):
        pkg = "academy_robot_gazebo_ignition"
        mesh_path = os.path.join(get_package_share_directory(pkg),
                             "meshes", "socket_cap_screw.stl")
        mesh = o3d.io.read_triangle_mesh(str(mesh_path))
        mesh.scale(0.012, center=mesh.get_center())
        mesh.compute_vertex_normals()
        pcd = mesh.sample_points_uniformly(number_of_points=1000)

        return pcd