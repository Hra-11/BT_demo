import time
import argparse
from etils import epath
import matplotlib.pyplot as plt

import mujoco
import mujoco.viewer
import numpy as np
from scipy.spatial.transform import Rotation

from mujoco_lidar import MjLidarWrapper
from mujoco_lidar import scan_gen

def prepare_rays_for_mujoco(theta, phi):
    """将射线角度转换为MuJoCo需要的float64格式"""
    theta = np.ascontiguousarray(theta, dtype=np.float64)
    phi = np.ascontiguousarray(phi, dtype=np.float64)
    return theta, phi

class LidarVisualizer:
    def __init__(self, mj_model, ray_reduction=4, max_range=20.0):
        """
        Args:
            ray_reduction: 射线缩减因子 (1=原始数量, 2=1/2, 4=1/4, 8=1/8)
            max_range: 最大探测距离
        """
        self.site_name = "lidar_site"
        self.max_range = max_range
        self.ray_reduction = ray_reduction

        # 生成原始射线
        self.rays_theta, self.rays_phi = scan_gen.generate_airy96()
        
        # 降采样以减少射线数量
        if ray_reduction > 1:
            self.rays_theta = self.rays_theta[::ray_reduction]
            self.rays_phi = self.rays_phi[::ray_reduction]

        # 优化内存布局
        self.rays_theta = np.ascontiguousarray(self.rays_theta).astype(np.float32)
        self.rays_phi = np.ascontiguousarray(self.rays_phi).astype(np.float32)

        # 几何体组配置
        geomgroup = np.ones((mujoco.mjNGROUP,), dtype=np.ubyte)
        
        # 创建LiDAR包装器
        self.lidar = MjLidarWrapper(
            mj_model, 
            site_name=self.site_name, 
            backend="cpu", 
            args={
                'bodyexclude': mj_model.body("mocap_body").id, 
                "geomgroup": geomgroup,
                "cutoff_dist": max_range  # 减小探测距离
            }
        )
        
        print(f"✅ LiDAR初始化完成")
        print(f"   - 原始射线数量: {len(self.rays_theta) * ray_reduction}")
        print(f"   - 实际射线数量: {len(self.rays_theta)} (降采样{ray_reduction}倍)")
        print(f"   - 最大探测距离: {max_range}m")

if __name__ == "__main__":
    # 解析命令行参数
    parser = argparse.ArgumentParser(description='优化的MuJoCo LiDAR可视化')
    parser.add_argument('--verbose', action='store_true', help='显示详细输出信息')
    parser.add_argument('--quality', type=int, choices=[1,2,4,8], default=4,
                       help='射线质量 (1=最高质量, 4=中等, 8=低质量但快速)')
    parser.add_argument('--range', type=float, default=20.0,
                       help='最大探测距离 (减小此值可以提高性能)')
    parser.add_argument('--fps', type=int, default=30,
                       help='点云更新频率 (默认30Hz)')
    args = parser.parse_args()

    print("=" * 60)
    print("优化的MuJoCo LiDAR可视化 - 轻薄本优化版")
    print("=" * 60)
    print(f"配置：")
    print(f"- LiDAR型号: Robosense airy-96")
    print(f"- 射线质量: 1/{args.quality} (1=最高质量, 8=最快)")
    print(f"- 最大距离: {args.range}m")
    print(f"- 更新频率: {args.fps}Hz")
    print(f"- 后端: CPU (优化模式)")

    print("===================== LiDAR 模拟使用说明 =====================")
    print("1. 双击选中空中的绿色方块（模拟激光雷达的位置），")
    print("   按下ctrl，点击鼠标左键，拖动鼠标可以旋转绿色方块，")
    print("   按下ctrl和鼠标右键，拖动鼠标可以平移绿色方块")
    print("2. 按 Tab 键切换左侧 UI 的可视化界面；")
    print("   按 Shift+Tab 键切换右侧 UI 的可视化界面。")
    print("=" * 60)

    # 加载模型
    mjcf_file = epath.Path(__file__).parent.parent / "models" / "mjcf" / "mocap_env.xml"
    mj_model = mujoco.MjModel.from_xml_path(mjcf_file.as_posix())
    mj_data = mujoco.MjData(mj_model)

    # 创建LiDAR可视化器（使用降采样）
    node = LidarVisualizer(mj_model, ray_reduction=args.quality, max_range=args.range)

    # 创建定时器
    step_cnt = 0
    render_fps = 60  # MuJoCo渲染帧率
    step_gap = max(1, render_fps // args.fps)  # 根据目标fps调整

    with mujoco.viewer.launch_passive(mj_model, mj_data) as viewer:
        # 初始化可视化点云
        viewer.user_scn.ngeom = node.rays_theta.shape[0]
        for i in range(viewer.user_scn.ngeom):
            mujoco.mjv_initGeom(
                viewer.user_scn.geoms[i],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[0.02, 0, 0],  # 稍微增大点的大小，更容易看到
                pos=[0, 0, 0],
                mat=np.eye(3).flatten(),
                rgba=np.array([1, 0, 0, 0.6])  # 稍微透明
            )
        
        print("Starting simulation...")
        print("Number of rays:", node.rays_theta.shape[0])

        cmap = plt.get_cmap('hsv')
        
        # 性能统计
        frame_count = 0
        last_print = time.time()

        while viewer.is_running():
            # 更新模拟
            for _ in range(int(1. / (render_fps * mj_model.opt.timestep))):
                mujoco.mj_step(mj_model, mj_data)
            step_cnt += 1
            viewer.sync()

            if step_cnt % step_gap == 0:
                start_time = time.time()
                
                # 转换数据类型
                theta_fixed, phi_fixed = prepare_rays_for_mujoco(node.rays_theta, node.rays_phi)
                
                # 执行射线追踪
                node.lidar.trace_rays(mj_data, theta_fixed, phi_fixed)
                
                end_time = time.time()

                # 获取命中点并转换到世界坐标
                local_points = node.lidar.get_hit_points()
                if local_points is not None:
                    world_points = local_points @ node.lidar.sensor_rotation.T + node.lidar.sensor_position

                    # 根据高度设置颜色
                    z_values = world_points[:, 2]
                    if len(z_values) > 0:
                        z_min, z_max = z_values.min(), z_values.max()
                        if z_max > z_min:
                            z_norm = (z_values - z_min) / (z_max - z_min)
                        else:
                            z_norm = np.zeros_like(z_values)
                        
                        colors = cmap(z_norm)
                        
                        # 更新显示
                        for i in range(min(viewer.user_scn.ngeom, len(world_points))):
                            viewer.user_scn.geoms[i].pos[:] = world_points[i]
                            viewer.user_scn.geoms[i].rgba[:] = colors[i]

                frame_count += 1
                
                # 每秒打印一次性能信息
                if args.verbose and time.time() - last_print > 1.0:
                    elapsed = (end_time - start_time) * 1000
                    print(f"FPS: {frame_count:.0f}, 射线追踪耗时: {elapsed:.2f}ms")
                    frame_count = 0
                    last_print = time.time()
