import airscanner_init
import os
import sys
# os.add_dll_directory(r"D:\codes\Airscanner_A_1020\py_air_scanner")
# sys.path.append(r"D:\codes\Airscanner_A_1020\py_air_scanner")
import py_air_scanner as air
import numpy as np
import open3d as o3d
import cv2
from PIL import Image
from depth2Cloud.depth2Cloud import *

def capture_and_save_point_cloud():
    # 1. 发现设备
    # print("搜索设备...")
    # devices = air.enum_scanners(timeout_ms=1000)
    # if not devices:
    #     print("未发现设备")
    #     return
    #
    # device_info = devices[0]
    # print(f"发现设备: {device_info['name']} @ {device_info['ip']}")

    # 2. 创建扫描器
    scanner = air.Scanner()

    # 3. 连接设备
    print("连接设备...")
    status = scanner.connect_by_ip("10.30.7.157")#device_info['ip']
    if status != air.ErrorCode.kSuccess:
        print(f"连接失败: {status}")
        return
    print("连接成功")
    sdk_ver = scanner.version()
    print(sdk_ver)
    try:
        # 4. 配置参数
        scanner.set_pattern_mode(air.PatternMode.HIGH_ACCURATE)
        # scanner.set_reconstruction_mode(air.ReconstructionMode.STEREO)
        # cam_params_stereo = scanner.get_scanner_params()
        scanner.set_reconstruction_mode(air.ReconstructionMode.SINGLE_LEFT)
        cam_params_left = scanner.get_scanner_params()
        # scanner.set_reconstruction_mode(air.ReconstructionMode.SINGLE_RIGHT)
        # cam_params_right = scanner.get_scanner_params()
        #获取内外参
        print("获取内外参")
        K_left = np.array([[cam_params_left[1]['intrinsics_depth']['fx'], 0.0, cam_params_left[1]['intrinsics_depth']['cx']],
                              [0.0, cam_params_left[1]['intrinsics_depth']['fy'], cam_params_left[1]['intrinsics_depth']['cy']],
                              [0.0, 0.0, 1.0]])
        poses = np.eye(4)

        scanner.set_texture_exposure_time(5000)
        scanner.set_enable_texture_supplementary(True)
        scanner.set_enable_texture(True)
        scanner.set_exposure_time([50000])  # 30ms曝光
        exp_time = scanner.get_exposure_time()

        # 5. 采集数据
        print("开始采集...")
        status, depth, texture, width, height = scanner.capture()

        if status == air.ErrorCode.kSuccess:
            print(f"采集成功: {width}x{height}")
            print(f"深度数据点数: {len(depth)}")
            print(f"纹理数据大小: {len(texture)} 字节")
            print("保存灰度图和深度图")
            gray_array = np.frombuffer(texture, dtype=np.uint8).reshape((height, width))
            cv2.imwrite('output_gray.png', gray_array)
            depth_map = depth.reshape(height, width)
            normalized = ((depth_map - np.min(depth_map)) /
                          (np.max(depth_map) - np.min(depth_map)) * 65535).astype(np.uint16)
            img = Image.fromarray(normalized)
            # img.show()
            img.save("output_depth.png")
            # 6. 解析点云
            status, points, colors = scanner.resolve_point_cloud(ordered=True)
            if status == air.ErrorCode.kSuccess:
                print(f"点云生成成功: {points.shape[0]} 个点")

                # 保存点云数据（示例）
                # save_point_cloud_data(points, colors, "point_cloud.npy")
                pcd = o3d.geometry.PointCloud()
                if colors.max() > 1.0:  # 如果颜色值在0-255范围
                    colors = colors.astype(np.float32) / 255.0
                colors = o3d.utility.Vector3dVector(colors)
                #open3d融合点云
                pcd.points = o3d.utility.Vector3dVector(points)
                # pcd.paint_uniform_color([0, 1, 0])
                pcd.colors = o3d.utility.Vector3dVector(colors)
                # print("len(pcd.points):",len(pcd.points))#add hxz
                o3d.io.write_point_cloud("./output_pointcloud.pcd", pcd)
                # pcd.points = o3d.utility.Vector3dVector(pcd)
                # o3d.visualization.draw_geometries([pcd])
            else:
                print(f"点云生成失败: {status}")
        else:
            print(f"采集失败: {status}")
        #手动逆投影融合点云
        print("手动逆投影融合点云")
        rgb = cv2.imread('output_gray.png')
        depth = cv2.imread('output_depth.png', -1).astype(np.uint16)
        save_ply_name = 'output_pointcloud.ply'
        merge_pointcloud(rgb, depth, K_left, poses, 1000, save_ply_name)
    finally:
        # 7. 断开连接
        scanner.disconnect()
        print("设备已断开连接")

def save_point_cloud_data(points, colors, filename):
    """保存点云数据"""
    point_cloud_data = {
        'points': points,
        'colors': colors
    }
    np.save(filename, point_cloud_data)
    print(f"点云数据已保存: {filename}")

def merge_pointcloud(rgb, depth, K, poses, depth_scale, ply_path):
    current_points_3D = depth_image_to_point_cloud(rgb, depth, scale=depth_scale, K=K, pose=poses)
    write_point_cloud(ply_path, current_points_3D)

if __name__ == "__main__":
    capture_and_save_point_cloud()