"""Messages shared by the standalone Isaac and Nav2 processes."""

import os

CHINESE = {
    'Loading NVIDIA Full Warehouse': '正在载入 NVIDIA Full Warehouse',
    'Could not reach the NVIDIA Isaac asset library.': '无法访问 NVIDIA Isaac 资产库',
    'Could not load NVIDIA Full Warehouse: ': '无法加载 NVIDIA Full Warehouse：',
    'Placing ': '放置 ',
    'No frame received from the Isaac camera.': 'Isaac 相机没有输出画面',
    'Unexpected Isaac camera frame size.': 'Isaac 相机输出尺寸不正确',
    'The warehouse overview camera could not cut away the roof.': '仓库全景相机的屋顶剖切未生效',
    'Starting the Nav2 global planner': '正在启动 Nav2 全局规划器',
    ' returned an invalid physics pose.': ' 返回了无效的物理位姿',
    ' left the warehouse floor. Check the map and start position.': ' 已离开仓库地面，请核对地图和起点',
    ' remains blocked. Adjust the start or route.': ' 持续受阻，请调整起点或路线',
    'Saving recordings': '正在保存各路视频',
    'Warehouse overview': '仓库全景',
    'Fleet map': '运行地图',
    'Chase · ': '跟随 · ',
    'Video encoding failed. Check the run log and free disk space.': '视频编码失败，请检查仿真日志和剩余磁盘空间',
    'Install Nav2 for ROS 2 Humble or set CVRP_NAV2_IMAGE to a local Nav2 container image.':
        '需要 ROS 2 Humble 的 Nav2，或用 CVRP_NAV2_IMAGE 指定本机的 Nav2 容器镜像',
    'Nav2 initialization failed.': 'Nav2 初始化失败',
    'Nav2 timed out. See the run log.': '等待 Nav2 超时，请检查运行日志',
    'The Nav2 planner exited. Check the ROS installation or container image and the run log.':
        'Nav2 规划服务提前退出，请检查 Nav2 安装或容器镜像及运行日志',
    'Nav2 response timed out.': 'Nav2 响应超时',
    ' did not start.': ' 未启动',
    ' failed to change lifecycle state.': ' 生命周期切换失败',
    'The Nav2 planning action is unavailable.': 'Nav2 全局规划 action 未就绪',
    'The global costmap service is unavailable.': 'Nav2 全局代价地图服务未就绪',
    'Nav2 did not receive a traversable warehouse costmap.': 'Nav2 未收到可通行的仓库代价地图',
    ' had its Nav2 planning request rejected.': ' 的 Nav2 规划请求被拒绝',
    ' has no Nav2 path. Adjust the task position.': ' 的 Nav2 无可用路径，请调整任务点',
}


def msg(english):
    return english if os.environ.get('CVRP_LANGUAGE') == 'en' else CHINESE[english]
