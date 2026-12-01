"""Messages for the local planner API, scoped to the current request."""

from contextvars import ContextVar

language = ContextVar('language', default='zh-CN')

CHINESE = {
    'Isaac scene scripts are missing. Reinstall the project.': '找不到 Isaac 场景脚本，请重新安装项目',
    'Could not generate static Nav2 paths. ': '静态 Nav2 路径生成失败：',
    'The planner did not start.': '规划器未启动',
    'End the current simulation before starting another.': '已有仿真在运行，请先结束当前场景',
    'Set ISAAC_SIM_ROOT to the Isaac Sim installation before starting the workbench.':
        '未找到 Isaac Sim，请在启动工作台时设置 ISAAC_SIM_ROOT',
    'Recording requires FFmpeg with the libx264 encoder.': '录制 MP4 需要安装 FFmpeg（含 libx264 编码器）',
    'Could not start Isaac Sim. {exc}': '无法启动 Isaac Sim：{exc}',
    'Starting Isaac Sim and its renderer': '正在启动 Isaac Sim 和渲染器',
    'Isaac Sim exited. See the run log.': 'Isaac 进程已退出，请查看仿真日志',
    'This simulation has ended or been replaced.': '此仿真已结束或已被替换',
    'This control is unavailable in the current simulation state.': '当前仿真状态无法执行该操作',
    'Invalid camera': '视角无效',
    'Unknown simulation command': '未知的仿真操作',
    'Robot count': '机器人数量',
    'Inflation diameter': '膨胀核尺寸',
    'Invalid start parameters': '起点参数无效',
    'Inflation diameter (pixels)': '膨胀核尺寸（像素）',
    'Task': '任务点',
    'Robot start': '机器人起点',
    'Missing planning parameters': '规划参数不完整',
    'This mission has already been submitted.': '本次任务已经提交',
    'Invalid task list': '任务列表格式无效',
    'Calculate routes for the current mission before running it.': '请先计算当前任务的路线，再运行仿真',
    'The mission has changed. Recalculate routes first.': '参数已修改，请先重新规划',
    'The workbench is in offline mode.': '当前为离线模式',
    'Local access only': '仅支持本机访问',
    'This simulation file is not ready yet.': '仿真文件尚未生成',
    'Resource not found': '未找到资源',
    'Invalid request origin': '请求来源无效',
    'Unknown operation': '未找到操作',
    'Expected a JSON request': '需要 JSON 请求',
    'Invalid request size': '请求大小无效',
    'Another planning request is running. Try again shortly.': '另一个规划请求正在执行，请稍后重试',
    'The request failed. See the server log.': '处理失败，请检查服务终端日志',
    'Invalid preset format': '配置格式无效',
    'Enter a configuration name between 1 and 64 characters.': '请输入 1 至 64 个字符的配置名称',
    'Preset version': '配置版本',
    'Missing configuration parameters': '配置参数不完整',
    'Solver time limit': '求解时限',
    'Capacity': '运力',
    'Robot': '机器人',
    'Each preset can contain up to 128 tasks.': '每套配置最多保存 128 个任务点',
    'Invalid task format': '任务点格式无效',
    'Task demand': '任务需求',
    'This name is in use. Choose another name or overwrite the existing preset.':
        '已有同名配置，请换个名称，或选择已有配置覆盖保存',
    'This preset changed in another window. Reload it or save as a new preset.':
        '配置已在其他窗口修改，请重新载入后再保存，或另存为新配置',
    'Invalid fleet list': '机器人列表格式无效',
    'Use a valid ROS namespace for each robot name.': '机器人名称需使用有效的 ROS 命名空间',
    'Duplicate robot name: {name}': '机器人名称重复：{name}',
    'Invalid robot start source': '机器人起点来源无效',
    '{label} dwell time must be a number between 0 and 86400 seconds.':
        '{label}停留时间应为 0 到 86400 秒之间的数值',
    '{label} must be an integer between {lower} and {upper}.': '{label}应为 {lower} 到 {upper} 之间的整数',
    '{label} requires finite X and Y coordinates.': '{label}需要有限的 X、Y 坐标',
    '{label} is outside the map.': '{label}在地图之外',
    '{label} is inside an obstacle, unknown area or inflation zone.': '{label}位于障碍物、未知区域或膨胀区',
    'No feasible assignment. Check capacity in each region and task loads, or allow more time.':
        '时限内没有找到可行分配，请检查各区域运力、单车容量或增加求解时限',
    'Solver time limit (seconds)': '求解时限（秒）',
    'A mission needs 1 to 32 robots.': '需要 1 至 32 台机器人',
    'A mission needs 1 to 128 tasks.': '需要 1 至 128 个任务点',
    'Invalid format for {label}.': '{label}格式无效',
    '{label} quantity': '{label} 数量',
    'Insufficient capacity. Adjust robot capacities or task demands.': '运力不足，请调整车队容量或任务需求',
    'Task {i}': '任务点 {i}',
    'Task {number} is unreachable from every robot start.': '任务点 {number} 与所有机器人之间都没有可通行路径',
    'Keep at least 1.40 m between the starts for {first} and {second}.':
        '{first} 与 {second} 的起点过近，Carter 需留 1.40 m 间距',
}


def msg(english, **values):
    template = english if language.get() == 'en' else CHINESE[english]
    return template.format(**values) if values else template
