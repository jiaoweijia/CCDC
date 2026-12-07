import sys
import time
from PySide6.QtWidgets import QApplication
from PySide6.QtWidgets import QWidget, QVBoxLayout, QMessageBox, QScrollArea
from PySide6.QtCore import Signal, QTimer, QEvent, QVariantAnimation
from PySide6.QtCore import Qt
import pyqtgraph as pg
import numpy as np
import math
import copy
import itertools
import json
from pathlib import Path
from datetime import datetime
from PoolSafety import pwm_from_input,input_from_pwm,LIVE_REFERENCE_SPEED_CAP,LIVE_POSE_MAX_AGE_S,PWM_MAX,PWM_NEUTRAL
from PoolSafety import live_tracking_input_bounds,live_tracking_pwm,LIVE_TRACKING_PWM_MIN,LIVE_TRACKING_PWM_MAX
from PoolSafety import LIVE_REVERSE_CONFIRMED_USVS
from PoolSafety import LiveTurnResponseMonitor,LivePwmDirectionAdapter
from PoolSafety import POOL_BOUNDS, HULL_RADIUS, NUMERICAL_CLEARANCE, OPEN_END_MARGIN, hull_wall_clearance, require_inside
from USVManager import USVManager
from CommandManager import CommandManager
from MotionCapture import MotionCapture
from CoveragePathPlanner import CoveragePathPlanner
from Avoidance import CircleObstacle, RectangleObstacle
from NavigationGeometry import VesselContact, world_velocity
from Avoidance import surface_distance
from Avoidance import ALGORITHMS,ADAPTER_VERSION,StaticRunLog
from Avoidance import FIELD_PARAMETERS,FieldFormationRoute
from Avoidance import DWAReferenceRoute,DWA_PARAMETERS
from Avoidance import DWAPathReferenceRoute
from Avoidance import SingleVesselCorridorRoute
from Avoidance import OnlineAPF
from Avoidance import OnlineLocalReference,source_hashes
from SoftTerminalPanel import SoftTerminalPanelMixin
from PlainTracking import PlainTrackingMixin

class TrajectoryPlotWidget(PlainTrackingMixin, SoftTerminalPanelMixin, QWidget):
    """参数方程轨迹绘制组件"""
    
    terminal_control_failed = Signal(str)
    CLOVER_TYPES = ("三叶草", "四叶草")
    CLOVER_MARGIN = .12
    trajectory_started = Signal(str)
    trajectory_reset = Signal(str)
    params_changed = Signal()
    usv_state_updated = Signal(str, dict)  # 信号：USV状态更新，参数：(usv_id, 状态字典)
    obstacles_changed = Signal(int)  # 添加/删除后同步界面数量
    obstacle_removed = Signal(str)
    obstacle_position_selected = Signal(float, float)  # 画布放置障碍物：(x, y)
    obstacle_placement_mode_changed = Signal(bool)     # 放置模式开关
    safety_fault = Signal(str)
    navigation_status = Signal(str)
    POOL_BOUNDS = POOL_BOUNDS
    OPEN_TYPES = ('SIN','COS','螺旋线')
    PREVIEW_TYPES = ('圆形','椭圆','8字形','SIN','COS','螺旋线','自定义')

    MAX_TRAJECTORY_POINTS = 100
    animation_interval = 100  # 动画更新间隔（毫秒）
    CIRCLE_TRACKING_WALL_CLEARANCE = .016  # [圆形池壁净空修复 2026-10-31] 参考原圆18mm下的预测跟踪余量。
    
    def __init__(self, usv_manager: USVManager = None, command_manager: CommandManager = None, motion_capture: MotionCapture = None, parent=None):
        super().__init__(parent)
        
        self.single_vessel_mode = False  # MainWindow enables the current single-vessel experiment.
        self.static_algorithm = "corridor"  # [静态三算法 2026-11-02] 保留已验收方法为默认
        self.avoidance_enabled = False
        self.dynamic_avoidance_enabled = False
        self.dynamic_contacts = []
        self._dynamic_rng = np.random.default_rng()
        self.dynamic_elapsed_s = 0.
        self.static_journal = StaticRunLog()
        self._static_plan_report = {}
        self.is_drawing = False
        self._live_turn_response=None
        self._live_pwm_adapter=None
        self.live_status_provider=None
        self.animation_timer = QTimer()
        self.animation_timer.timeout.connect(self.update_animation)
        self._projection_display_station = 0.
        self._projection_display_history = [0.]
        self._projection_animation = QVariantAnimation(self)
        self._projection_animation.setDuration(self.animation_interval)
        self._projection_animation.valueChanged.connect(self._render_path_reference)
        
        self.t = 0.0
        self.t_max = 2 * np.pi
        self.t_step = 1.0  # 时间步长（会根据轨迹参数和期望速度自适应计算）
        self.current_t = 0.0
        self.base_positive = 1630
        self.base_nagitive = 1400
        # 期望跟踪速度（m/s）：参考点沿轨迹推进的速度应匹配实物船能达到的速度，
        # 否则参考点跑得太快，船永远在追，航向剧烈调整导致轨迹歪扭
        self.desired_tracking_speed = 0.5
        
        self.usv_colors = {
            'USV1': (255, 0, 0),
            'USV2': (0, 200, 0), 
            'USV3': (0, 0, 255),
            'USV4': (165, 42, 42),
            'USV5': (255, 165, 0)  # 棕色，提高辨识度
        }
        
        # 默认参数值
        self.traj_type = '圆形'
        self.x_coeff = 1.0
        self.y_coeff = 1.0
        self.x_offset = 0.0
        self.y_offset = 0.0
        self.omega_val = 1.0
        
        # 轨迹周期控制：'infinite'（无限圈）或'single'（单圈）
        self.loop_type = 'infinite'
        
        # 多USV轨迹数据和状态
        self.active_usvs = {}
        self.usv_offsets = {}
        self.trajectory_curves = {}
        self.trajectory_data = {}
        self.current_point_markers = {}
        self.crosshair_markers = {}
        
        # 真实轨迹数据
        self.real_trajectory_curves = {}
        self.real_trajectory_data = {}
        self.usv_markers = {}
        
        # 虚拟领航点原点
        self.virtual_leader_marker = None
        
        # 返航点标记（五角星）
        self.return_point_star = None
        self.return_point_x = -1.81  # 默认值
        self.return_point_y = 0.0  # 默认值
        
        # 动力学仿真相关属性
        self.dynamics_enabled = False  # 是否启用动力学仿真
        self.usv_manager = usv_manager  # USV管理器实例
        self.command_manager = command_manager  # 命令管理器实例
        self.motion_capture = motion_capture  # 运动捕捉实例
        self.dynamics_trajectory_curves = {}  # 动力学仿真轨迹曲线
        self.dynamics_trajectory_data = {}  # 动力学仿真轨迹数据
        
        # 前一个控制状态，用于加权平均
        self.previous_control_states = {}  # 存储每个USV的前一个控制状态
        
        # 覆盖路径规划相关属性
        self.coverage_mode = False  # 是否处于覆盖路径规划模式
        self.temp_coverage_points = []  # 临时存储覆盖区域顶点
        self.coverage_area = []  # 覆盖区域顶点
        self.coverage_path = []  # 覆盖路径点
        self.coverage_waypoints = []  # 覆盖路径航点
        self.dense_coverage_path = []  # 稠密覆盖路径点
        
        # 覆盖路径规划器
        self.coverage_planner = CoveragePathPlanner()
        
        # 覆盖路径曲线和标记
        self.coverage_area_curve = None
        self.coverage_path_curve = None
        self.coverage_waypoint_markers = None
        self.coverage_spacing = 0.5
        self.coverage_angle = 0
        self.coverage_speed = 0.2

        # 打点航点（WTracking）模式相关属性
        self.waypoint_edit_mode = False  # 是否处于鼠标打点采集模式
        self.temp_waypoints = []  # 本次打点过程中临时采集的航点
        self.manual_waypoint_path = []  # 右键确认后的手动航点航线
        self.manual_waypoint_curve = None  # 手动航线曲线
        self.manual_waypoint_markers = None  # 手动航点标记

        # 障碍物（避障）：id -> Obstacle 对象；对应的绘图项字典
        self.obstacle_placement_mode = False
        self.obstacles = {}
        self.obstacle_plot_items = {}
        self.dynamic_plot_items = {}
        self._obstacle_seq = 0
        self._obstacle_right_click = False
        self._obstacle_context_pos = None
        # [静态三算法接口 2026-11-02] Moving-obstacle code archived.

        # 路径跟踪相关属性
        self.tracking_mode = 'TTracking'  # PTracking路径跟踪模式,TTracking轨迹跟踪类型
        self.current_paths = {}  # 存储每个USV的路径点
        self.current_waypoint_indices = {}  # 存储每个USV当前目标航迹点索引
        self.waypoint_reached_threshold = 0.2  # 航迹点到达阈值（米）

        # 切换控制相关属性
        self.exchange_control_enabled = False  # 是否启用切换控制
        self.exchange_time = 0  # 切换时间（实时秒）
        self.exchange_time_threshold = 0  # 切换时间对应的current_t阈值
        self.exchange_biases = {}  # 存储需要切换的USV的第二组偏置 {usv_id: (x_bias, y_bias)}
        self.exchange_biases_from = {}  # 存储USV的原始偏置（过渡起始值）{usv_id: (x_bias, y_bias)}
        self.exchange_duration = 0  # 过渡持续时间（实时秒）
        self.exchange_duration_threshold = 0  # 过渡持续时间对应的current_t单位

        # 时间显示相关属性
        self.start_time = time.time()  # 软件启动时间
        self.experiment_start_time = None  # 实验开始时间（动画启动时记录）
        self.time_display = None  # 时间显示文本
        
        # 创建布局
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(0, 0, 0, 0)
        
        # 创建绘图组件
        self.plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.plot_widget, 1)
        self.outer_layout = self.layout
        self.terminal_controls_widget = QWidget()
        self.layout = QVBoxLayout(self.terminal_controls_widget)
        self.terminal_controls_scroll = QScrollArea()
        self.terminal_controls_scroll.setWidgetResizable(True)
        self.terminal_controls_scroll.setMaximumHeight(185)
        self.terminal_controls_scroll.setMinimumHeight(145)
        self.terminal_controls_scroll.setWidget(self.terminal_controls_widget)
        self.outer_layout.addWidget(self.terminal_controls_scroll)
        
        # 初始化绘图相关组件
        self.setup_plot()
        self._setup_soft_terminal_controls()
        
        # 安装事件过滤器以捕获鼠标事件
        self.plot_widget.viewport().installEventFilter(self)
        # Qt/pyqtgraph can deliver clicks to the scene instead of the viewport.
        self.plot_widget.scene().sigMouseClicked.connect(self._on_plot_scene_clicked)
    #绘图界面的初始化函数：pyqtgraph 画布样式，并预先创建画面上所有"图元"——参考轨迹线、虚拟领航点、返航五角星、水池边界框、时间文本
    def setup_plot(self):
        """初始化绘图组件"""
        # 设置绘图区域属性
        self.plot_widget.setBackground('w')
        self.plot_widget.setAspectLocked(True)
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.setLabel('left', 'Y (m)')
        self.plot_widget.setLabel('bottom', 'X (m)')
        self.plot_widget.setXRange(-2, 2)
        self.plot_widget.setYRange(-2, 2)
        
        # 初始化静态轨迹（所有USV共享的参考轨迹）
        self.static_curve = self.plot_widget.plot(pen=pg.mkPen('gray', style=Qt.DashLine, width=2))
        
        # 初始化虚拟领航点原点标记
        self.virtual_leader_marker = self.plot_widget.scatterPlot(
            [0], [0], size=10, brush=pg.mkBrush('red'), symbol='o'
        )
        
        # 初始化返航点五角星标记（默认隐藏）
        self.return_point_star = self.plot_widget.scatterPlot(
            [self.return_point_x], [self.return_point_y],
            size=20, brush=pg.mkBrush(255, 215, 0), pen=pg.mkPen('black', width=2),
            symbol='star'
        )
        self.return_point_star.hide()
        
        # 绘制边界矩形
        # 给定的两个点：(2.342, -0.72) 和 (-1.943, 1.334)
        min_x, max_x, min_y, max_y = self.POOL_BOUNDS
        
        # 矩形的四个顶点
        rect_points = [
            (min_x, min_y),
            (max_x, min_y),
            (max_x, max_y),
            (min_x, max_y),
            (min_x, min_y)  # 回到起点闭合矩形
        ]
        
        # 提取x和y坐标
        rect_x, rect_y = zip(*rect_points)
        
        # 绘制矩形
        self.plot_widget.plot(
            rect_x, rect_y,
            pen=pg.mkPen('blue', width=2, style=Qt.SolidLine)
        )
        
        # 初始化静态轨迹
        self.draw_static_trajectory()

        # 在画布左上角添加时间显示
        self.time_display = pg.TextItem(
            text="",
            anchor=(0, 0),
            color='k',
            fill=pg.mkBrush(255, 255, 255, 180)
        )
        self.time_display.setPos(self.plot_widget.viewRange()[0][0], self.plot_widget.viewRange()[1][1])
        self.plot_widget.addItem(self.time_display)

    def set_dead_zone(self, base_positive, base_nagitive):
        """设置死区"""
        self.base_positive = base_positive
        self.base_nagitive = base_nagitive
    #用户在界面上改了轨迹类型/系数/频率等参数后，调用它一次性完成"存参数 → 重算步长 → 重绘轨迹 → 重置领航点 → 发信号通知"全套刷新动作
    def update_params(self, traj_type, x_coeff, y_coeff, x_offset, y_offset, omega, loop_type=None, experiment_type=None, desired_speed=None):
        """更新轨迹参数"""
        # [轨迹边界修复 2026-10-27] 换曲线/几何参数必须先停，不能沿用旧曲线动量。
        if self.is_drawing and (traj_type,x_coeff,y_coeff,x_offset,y_offset,omega)!=(self.traj_type,self.x_coeff,self.y_coeff,self.x_offset,self.y_offset,self.omega_val):
            self.stop_drawing()
        self.traj_type = traj_type
        self.x_coeff = x_coeff
        self.y_coeff = y_coeff
        self.x_offset = x_offset
        self.y_offset = y_offset
        self.omega_val = omega

        # 如果提供了期望跟踪速度，则更新（参考点沿轨迹推进的速度）
        if desired_speed is not None:
            self.desired_tracking_speed = float(desired_speed)

        # 如果提供了loop_type，则更新
        if loop_type is not None:
            self.loop_type = loop_type

        # 根据轨迹参数和期望速度自适应计算 t_step，保证参考点推进速度匹配船速
        self._compute_t_step()

        # 更新静态轨迹
        self.draw_static_trajectory()
        
        # 更新虚拟领航点位置
        reference_x, reference_y = self.calculate_point(0)
        self.virtual_leader_marker.setData([reference_x], [reference_y])
        
        # 如果正在绘制，重置轨迹
        if not self.is_drawing:
            self.reset_trajectory()
        
        # 发出参数变更信号
        self.params_changed.emit()
    #整个轨迹系统的"位置计算器"——输入轨迹参数 t，输出虚拟领航点（参考点）在水池世界坐标系中的位置 (x, y)，单位米。
    def calculate_point(self, t, x_coeff=None, y_coeff=None, x_offset=None, y_offset=None, omega=None, interval=0.0):
        if not self.avoidance_enabled or self.traj_type in self.CLOVER_TYPES:
            return self._clover_calculate_point(t, x_coeff, y_coeff, x_offset, y_offset, omega, interval)
        # 如果没有提供参数，使用实例变量
        if x_coeff is None:
            x_coeff = self.x_coeff
        if y_coeff is None:
            y_coeff = self.y_coeff
        if x_offset is None:
            x_offset = self.x_offset
        if y_offset is None:
            y_offset = self.y_offset
        if omega is None:
            omega = self.omega_val
            
        traj_type = self.traj_type
        
        if traj_type == '圆形':
            x = y_coeff * 0.6 * np.sin(omega * t + interval) + x_offset
            y = y_coeff * 0.6 * np.cos(omega * t + interval) + y_offset
        elif traj_type == '椭圆':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * 0.5 * np.cos(omega * t + interval) + y_offset
        elif traj_type == '8字形':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * np.sin(omega * t + interval) * np.cos(omega * t + interval) + y_offset
        elif traj_type == 'SIN':
            y = x_coeff/10.0 * np.sin(4*omega * t + interval) + y_offset
            x = y_coeff * 0.015 * t + x_offset-1.5
        elif traj_type == 'COS':
            y = x_coeff/10.0 * np.cos(4*omega * t + interval) + y_offset
            x = y_coeff * 0.015 * t + x_offset-1.5
        elif traj_type == '螺旋线':
            x = x_coeff * 0.1 * t * np.cos(omega * t + interval) + x_offset
            y = y_coeff * 0.1 * t * np.sin(omega * t + interval) + y_offset
        elif traj_type == '自定义':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * np.cos(omega * t + interval) + y_offset
        else:
            x = np.sin(omega * t + interval) + x_offset
            y = np.cos(omega * t + interval) + y_offset
        
        return x, y
    #自适应计算每帧推进轨迹参数 t 的步长`t_step` ，让虚拟领航点沿轨迹移动的世界速度恰好等于船的期望跟踪速度。
    # [轨迹边界修复 2026-10-27] 所有界面轨迹使用有序参数预览；八字交点不做全局重投影。
    def set_single_vessel_mode(self,enabled):
        if self.is_drawing:raise ValueError('请先停止实验再改变单船模式')
        if enabled and len(self.usv_offsets)>1:raise ValueError('单船模式只能选择一条实验船')
        self.single_vessel_mode=bool(enabled)
        self._prepared_tracking_signature=None;self._formation_route=None
        if enabled:
            self.set_usvs({k:(0.,0.,0.) for k in self.usv_offsets})
            self.exchange_control_enabled=False

    def _simulation_preview_enabled(self):
        return (self.avoidance_enabled and self.dynamics_enabled and self.traj_type in self.PREVIEW_TYPES and bool(self.usv_offsets)
                and all(self.usv_manager.get_control_system(key) is not None for key in self.usv_offsets))

    def _tracking_preview_enabled(self):
        return (self.avoidance_enabled and self.single_vessel_mode and self.traj_type in self.PREVIEW_TYPES and bool(self.usv_offsets)
                and all(self.usv_manager.get_control_system(k) is not None for k in self.usv_offsets))

    def _live_sample(self, key, startup=False):
        if not self.usv_manager.is_usv_connected(key):raise ValueError(f'{key}未连接，已停止实船控制')
        if self.command_manager.live_fault:raise ValueError(self.command_manager.live_fault)
        self._live_obstacle_measurements={}
        for obstacle in self.get_obstacles() if self.avoidance_enabled else ():
            source=getattr(obstacle,'mocap_source',None)
            if source is None:continue
            sample=self.motion_capture.get_obstacle_sample(obstacle.obs_id,LIVE_POSE_MAX_AGE_S)
            if sample['body_id']!=source['body_id']:raise ValueError('障碍动捕编号改变，已停止实验')
            displacement=float(np.linalg.norm(np.asarray(sample['position'][:2])-obstacle.position))
            self._live_obstacle_measurements[obstacle.obs_id]=dict(sample,displacement_m=displacement)
            if displacement>source['position_tolerance_m']:
                raise ValueError(f'{obstacle.obs_id}已移出本轮静态定位包络，已停桨；停止后重新识别')
        if startup:return self.motion_capture.wait_live_sample(key,LIVE_POSE_MAX_AGE_S)
        return self.motion_capture.get_live_sample(key,LIVE_POSE_MAX_AGE_S)

    def _check_live_path(self, points):
        if not self.avoidance_enabled:
            return
        from Avoidance import segment_surface_distance
        from PoolSafety import live_obstacle_margin
        points=np.asarray(points,dtype=float)
        require_inside(points,'实船预测船体')
        wall=self.CIRCLE_TRACKING_WALL_CLEARANCE if self.traj_type=='圆形' else NUMERICAL_CLEARANCE
        if hull_wall_clearance(points).min()<wall-1e-8:raise ValueError('实船池壁安全净空不足，已停桨')
        margin=live_obstacle_margin(self.static_algorithm,self.traj_type,self.tracking_mode) if not self.dynamics_enabled else .05
        for obstacle in self.get_obstacles():
            if surface_distance(points,obstacle).min()<HULL_RADIUS+margin-1e-8:
                raise ValueError('实船障碍安全净空不足，已停桨')
            if len(points)>1 and segment_surface_distance(points[:-1],points[1:],obstacle).min()<HULL_RADIUS+margin-1e-8:
                raise ValueError('实船预测段经过障碍安全区，已停桨')

    def _legacy_live_state(self, key):
        if not self.avoidance_enabled:
            return self.motion_capture.get_usv_state(key)
        """Point/path modes use a fresh pose, never a previous online preview."""
        sample=self._live_sample(key)
        self._check_live_path(np.asarray(sample['state'])[None,3:5])
        control=self.usv_manager.get_control_system(key)
        control.live_tracking=False
        control.live_allow_reverse=False;control.live_input_lower=None
        control.tracking_reference_preview=None
        control.tracking_terminal_heading=None
        control.tracking_position_target=None
        control.tracking_yaw_disturbance=0.
        control.tracking_heading_alignment=False
        control.tracking_forward_turn=False
        control.live_input_upper=PWM_MAX-self.base_positive
        self._legacy_measurement=sample
        return sample['state']

    def _send_legacy_live_command(self, key, result):
        """Use the same zero/rounding/input convention as online TTracking."""
        control=self.usv_manager.get_control_system(key)
        pwms=[pwm_from_input(v,self.base_positive,self.base_nagitive) for v in (result['pwml'],result['pwmr'])]
        actual=[input_from_pwm(v,self.base_positive,self.base_nagitive) for v in pwms]
        latest=self._live_sample(key)
        candidate=copy.deepcopy(control.dynamics);candidate.set_state(latest['state'])
        candidate.previous_arx_derivatives=control.mpc._prev_derivs.copy()
        points=[candidate.get_state()[3:5].copy()]
        for _ in range(2):
            candidate.update_state(*actual);points.append(candidate.get_state()[3:5].copy())
        self._check_live_path(points)
        if not self.command_manager.send_control_command(key,*pwms):
            raise ValueError('实船指令发送失败或看门狗已停桨')
        control.Tp,control.Ts=actual;control.mpc._prev_ctrl=tuple(actual)
        result.update(pwml=actual[0],pwmr=actual[1])
        self._last_legacy_live_packet=dict(measurement=self._legacy_measurement,pre_send_measurement=latest,
            actual_pwm=pwms,model_inputs=actual,reverse_allowed=False)

    def _online_apf_enabled(self):
        return (self.single_vessel_mode and self.static_algorithm == 'apf'
                and self.tracking_mode == 'TTracking' and self._tracking_preview_enabled())

    def _online_local_enabled(self):
        return (self.single_vessel_mode and self.static_algorithm in ('dwa','corridor')
                and self.tracking_mode == 'TTracking' and self._tracking_preview_enabled())

    def _online_reference_enabled(self):
        return self._online_apf_enabled() or self._online_local_enabled()

    def _online_controller(self):
        return self._online_apf if self._online_apf_enabled() else self._online_local

    def _initialize_online_local(self):
        previous=getattr(self,'_online_local',None)
        if previous is not None:previous.close()
        if len(self.usv_offsets)!=1:raise ValueError('在线局部避障只允许一条船')
        if self.static_algorithm=='dwa' and self.traj_type not in ('圆形','椭圆','8字形'):
            raise ValueError('在线DWA当前支持圆形、椭圆和8字形')
        end=self.reference_parameter_end()
        if end<=1e-8:raise ValueError('在线局部避障需要非零长度原轨迹')
        phases=np.linspace(0.,end,721)
        offsets=next(iter(self.usv_offsets.values()))
        nominal=np.array([self._nominal_point(t,offsets) for t in phases])
        if not np.isfinite(nominal).all():raise ValueError('原轨迹包含非有限值')
        require_inside(nominal[0],'在线局部避障起始船体')
        wall=self.CIRCLE_TRACKING_WALL_CLEARANCE if self.traj_type=='圆形' else NUMERICAL_CLEARANCE
        self._online_local=OnlineLocalReference(phases,nominal,self.traj_type,self.static_algorithm,wall,self.traj_type not in self.OPEN_TYPES)
        self._formation_route=None;self._planned_sides={k:{} for k in self.usv_offsets};self._coordinated_gaps={}
        self._prepared_tracking_signature=self._tracking_plan_signature()
        self._static_plan_report=dict(algorithm=self.static_algorithm,status='online_initialized',
            reference_generation='online_local',offline_avoidance_route=False,online_frames=0,
            geometry_check='finite_nominal_and_initial_hull_only',nominal_stations=len(phases),
            parameters=self._online_local.algorithm_parameters,
            execution_policy='runtime_local_admissibility_and_bottom_guards',avoidance_success=None,
            literature_reproduction=False,experiment_scope='single_vessel')

    def _initialize_online_apf(self):
        if len(self.usv_offsets) != 1:
            raise ValueError('在线APF需要且只允许选择一条船')
        end = self.reference_parameter_end()
        if end <= 1e-8:
            raise ValueError('在线APF需要非零长度原轨迹')
        phases = np.linspace(0., end, 721)
        offsets = next(iter(self.usv_offsets.values()))
        nominal = np.array([self._nominal_point(t, offsets) for t in phases])
        if not np.isfinite(nominal).all():raise ValueError('原轨迹包含非有限值')
        require_inside(nominal[0], '在线APF起始船体')
        wall = self.CIRCLE_TRACKING_WALL_CLEARANCE if self.traj_type == '圆形' else NUMERICAL_CLEARANCE
        self._online_apf = OnlineAPF(phases, nominal, self.traj_type not in self.OPEN_TYPES, wall)
        self._online_apf.configure_curve(self.traj_type)
        self._formation_route = None
        self._planned_sides = {k:{} for k in self.usv_offsets}
        self._coordinated_gaps = {}
        self._prepared_tracking_signature = self._tracking_plan_signature()
        self._static_plan_report = dict(algorithm='apf', status='online_initialized',
            reference_generation='online_local_pure_apf', offline_avoidance_route=False,
            geometry_check='finite_nominal_and_initial_hull_only', nominal_stations=len(phases),
            nominal_wall_gap_m=float(hull_wall_clearance(nominal).min()),
            parameters=dict(self._online_apf.parameters), execution_policy='record_static_failures_continue',
            collision_response_model=False, avoidance_success=None, online_frames=0,
            literature_reproduction=False, experiment_scope='single_vessel')

    def _apf_observation_enabled(self):
        """Simulation only: observe a pure field's failures, without route repair."""
        return (self.static_algorithm=='apf' and self.tracking_mode=='TTracking'
                and self._simulation_preview_enabled())

    def _nominal_point(self, phase, offsets):
        bx, by, interval = offsets
        x,y=self.calculate_point(phase,interval=interval*np.pi/100)
        angle=self.calculate_leader_direction(phase)
        return np.array([x+bx*np.cos(angle)-by*np.sin(angle),y+bx*np.sin(angle)+by*np.cos(angle)])

    def reference_parameter_end(self):
        if self.traj_type not in self.OPEN_TYPES:
            return 2*np.pi/abs(self.omega_val) if abs(self.omega_val)>1e-8 else 0.
        offsets=tuple(sorted(self.usv_offsets.items())) or (('reference',(0.,0.,0.)),)
        key=(self.traj_type,self.x_coeff,self.y_coeff,self.x_offset,self.y_offset,self.omega_val,offsets)
        if getattr(self,'_reference_end_key',None)==key:return self._reference_end
        def safe(t):
            points=np.array([self._nominal_point(t,value) for _,value in offsets])
            return np.all(hull_wall_clearance(points)>=OPEN_END_MARGIN-HULL_RADIUS)
        if not safe(0.):end=0.
        else:
            t=0.;end=0.
            for _ in range(10000):
                rate=max(np.linalg.norm(self._nominal_point(t+.01,value)-self._nominal_point(t,value))/.01 for _,value in offsets)
                if rate<1e-9:break
                step=min(1.,.02/rate,.02/max(abs(self.omega_val),1e-6))
                if not safe(t+step):
                    lo,hi=t,t+step
                    for _ in range(35):
                        mid=(lo+hi)/2
                        if safe(mid):lo=mid
                        else:hi=mid
                    end=lo;break
                t+=step;end=t
            else:raise ValueError('开放轨迹未找到有限池内终点，请检查参数')
        self._reference_end_key,self._reference_end=key,end
        return end

    def _tracking_point(self, phase, offsets, control):
        if self.traj_type in self.OPEN_TYPES:phase=float(np.clip(phase,0,self.reference_parameter_end()))
        point=self._nominal_point(phase,offsets)
        if self._online_reference_enabled():return point  # local planning uses runtime state only
        # [USV2启动几何修复 2026-10-27] 必要时使用已通过全队检查的局部刚体旋转。
        formation=getattr(self,'_formation_route',None)
        if formation is not None:
            leader_offsets=next(iter(self.usv_offsets.values()))
            return formation.point(phase,point,self._nominal_point(phase,leader_offsets))
        obstacles = self.get_obstacles()
        if obstacles:
            future=phase+.001/max(abs(self.omega_val),1e-6)
            if self.traj_type in self.OPEN_TYPES:future=min(future,self.reference_parameter_end())
            ahead=self._nominal_point(future,offsets)
            modified, _ = control.obstacle_avoidance.modify_reference_path(point, ahead, obstacles)
            # [启动/平滑 2026-10-27] 从实际摆放的原轨迹起点C2接入局部绕行。
            # 闭合曲线同时在周期接缝处回到相同起点，避免跨圈跳变。
            end=self.reference_parameter_end()
            if end>1e-8:
                station=phase if self.traj_type in self.OPEN_TYPES else phase % end
                distance=station if self.traj_type in self.OPEN_TYPES else min(station,end-station)
                eps=.001/max(abs(self.omega_val),1e-6)
                initial_rate=np.linalg.norm(self._nominal_point(eps,offsets)-self._nominal_point(0.,offsets))/eps
                q=float(np.clip(distance*initial_rate/.45,0.,1.))
                fade=10*q**3-15*q**4+6*q**5
                point=point+fade*(np.asarray(modified)-point)
            else:point=modified
        return np.asarray(point)

    def _tracking_plan_signature(self):
        return (self.single_vessel_mode,self.static_algorithm,self.traj_type,self.x_coeff,self.y_coeff,self.x_offset,self.y_offset,self.omega_val,
                tuple(sorted(self.usv_offsets.items())),
                tuple((o.obs_id,tuple(o.position),getattr(o,'radius',None),getattr(o,'width',None),getattr(o,'height',None),getattr(o,'angle',None)) for o in self.get_obstacles()))

    def set_static_algorithm(self, key):
        """[静态三算法 2026-11-02] Never change a running experiment's identity."""
        if key not in ALGORITHMS:raise ValueError('未知静态避障算法')
        if self.is_drawing:raise ValueError('请先停止实验再切换避障算法')
        self.static_algorithm=key
        self._prepared_tracking_signature=None
        self._formation_route=None

    def set_avoidance_enabled(self, enabled):
        if self.is_drawing:
            raise ValueError('请先停止实验再切换避障模式')
        self.avoidance_enabled = bool(enabled)
        self._prepared_tracking_signature = None
        if not self.avoidance_enabled:
            self.set_dynamic_avoidance(False)
            online = getattr(self, '_online_local', None)
            if online is not None:
                online.close()
            self._online_local = self._online_apf = self._formation_route = None
        if self.usv_manager is not None:
            from NavigationSafety import reset_navigation_state
            for system in self.usv_manager.control_systems.values():
                reset_navigation_state(system)
                system.navigation_checks_enabled = self.avoidance_enabled
    def export_static_log(self, path):
        self.static_journal.export(path,self._static_plan_report)

    def _prepare_tracking_plan(self):
        """Same ordered rigid-reference interface and validation for all methods."""
        signature=self._tracking_plan_signature()
        if getattr(self,'_prepared_tracking_signature',None)==signature:return
        if self._online_apf_enabled():
            self._initialize_online_apf()
            return
        if self._online_local_enabled():
            self._initialize_online_local()
            return
        begin=time.perf_counter()
        self._static_plan_report={'algorithm':self.static_algorithm,'status':'planning',
            'experiment_scope':'single_vessel' if self.single_vessel_mode else 'formation',
            'formation_constraints':not self.single_vessel_mode,'parameters':dict(FIELD_PARAMETERS) if self.static_algorithm=='apf' else dict(DWA_PARAMETERS) if self.static_algorithm=='dwa' else None}
        try:
            if self.static_algorithm=='corridor':
                self._prepare_optimized_tracking_plan()
            else:
                self._formation_route=None
                end=self.reference_parameter_end()
                if end<=1e-8:raise ValueError('避障对比需要非零长度原轨迹')
                phases=np.linspace(0,end,721)
                nominal=np.array([[self._nominal_point(t,o) for o in self.usv_offsets.values()] for t in phases])
                if self.static_algorithm=='dwa':
                    if self.single_vessel_mode and self.traj_type in ('椭圆','8字形'):
                        self._formation_route=DWAPathReferenceRoute(phases,nominal,self.get_obstacles())
                    elif self.traj_type=='圆形':
                        self._formation_route=DWAReferenceRoute(phases,nominal,self.get_obstacles(),[self.x_offset,self.y_offset],abs(self.y_coeff)*.6)
                    else:raise ValueError('DWA当前支持单船圆形、椭圆和8字形；其他轨迹或编队尚未验证')
                else:self._formation_route=FieldFormationRoute(self.static_algorithm,phases,nominal,self.get_obstacles(),self.traj_type not in self.OPEN_TYPES,
                    record_failures=self._apf_observation_enabled())
                self._planned_sides={k:{} for k in self.usv_offsets}
                self._coordinated_gaps={}
                self._prepared_tracking_signature=signature
            # Dense validation rejects a field's unsafe output, never repairs it
            # using corridor optimization. Identical surfaces/margins for all IDs.
            end=self.reference_parameter_end()
            dense=np.linspace(0,end,5761) if end>1e-8 else np.array([0.])
            nominal=np.array([[self._nominal_point(t,o) for o in self.usv_offsets.values()] for t in dense])
            points=np.array([[self._tracking_point(t,o,self.usv_manager.get_control_system(k)) for k,o in self.usv_offsets.items()] for t in dense])
            if not np.isfinite(points).all():raise ValueError('参考包含非有限值')
            observation=self._apf_observation_enabled()
            issues=[]
            def check(condition,message):
                if condition:return
                if observation:issues.append(message)
                else:raise ValueError(message)
            wall=float(hull_wall_clearance(points).min())
            required=self.CIRCLE_TRACKING_WALL_CLEARANCE if self.traj_type=='圆形' and (len(self.usv_offsets)>=3 or self.single_vessel_mode) else NUMERICAL_CLEARANCE
            check(wall>=required-1e-8,f'连续整队参考池壁净空不足：{wall:.6f}m')
            gaps=[float(surface_distance(points,o).min()-HULL_RADIUS) for o in self.get_obstacles()]
            check(not gaps or min(gaps)>=.04-1e-5,f'连续整队参考障碍净空不足：{min(gaps) if gaps else None}m；未切换其他算法')
            check(np.max(abs(points[[0,-1]]-nominal[[0,-1]]))<=1e-5,'参考没有回接原轨迹起终点')
            if len(dense)>1:
                guide=nominal[:,0]
                if hasattr(self._formation_route,'nominal_phase'):
                    mapped=self._formation_route.nominal_phase(dense)
                    guide=np.array([self._nominal_point(t,next(iter(self.usv_offsets.values()))) for t in mapped])
                progress=np.sum(np.gradient(points[:,0],axis=0)*np.gradient(guide,axis=0),axis=1)
                check(not np.any(progress<0.),'领船参考出现逆原轨迹进度的折返')
            for i,j in itertools.combinations(range(points.shape[1]),2):
                if np.linalg.norm(points[:,i]-points[:,j],axis=1).min()<2*HULL_RADIUS+NUMERICAL_CLEARANCE:
                    raise ValueError('连续参考船间净空不足')
                error=abs(np.linalg.norm(points[:,i]-points[:,j],axis=1)-np.linalg.norm(nominal[:,i]-nominal[:,j],axis=1))
                if error.max()>1e-5:raise ValueError('连续参考改变船间距，已拒绝启动')
            route=self._formation_route
            self._static_plan_report.update(status='geometry_observed' if observation else 'geometry_passed',
                geometry_issues=issues,reference_generation='offline_pure_apf' if observation else 'offline_reference',
                execution_policy='record_static_failures_continue' if observation else 'reject_invalid_geometry',
                field_failed_stations=getattr(route,'failed_stations',[]),
                collision_response_model=False,avoidance_success=None,
                wall_gap_m=wall,obstacle_gap_m=min(gaps) if gaps else None,
                validation_stations=len(dense),parameters=getattr(route,'parameters',None),
                optimizer_converged=getattr(route,'optimization_success',None),route_class=type(route).__name__,
                literature_reproduction=False,adapter_version=ADAPTER_VERSION)
        except Exception as error:
            self._prepared_tracking_signature=None
            self._static_plan_report.update(status='rejected',reason=str(error))
            if hasattr(error,'diagnostics'):
                self._static_plan_report['planning_failure']=error.diagnostics
                if self.static_algorithm=='apf':self._static_plan_report['field_failure']=error.diagnostics
            raise
        finally:self._static_plan_report['planning_seconds']=time.perf_counter()-begin

    def _prepare_optimized_tracking_plan(self):
        """Retained single-vessel reference interface; no fleet search."""
        if not self.single_vessel_mode or len(self.usv_offsets)!=1:
            raise ValueError('当前仅保留单船避障参考，请只选择一条船')
        signature=self._tracking_plan_signature()
        if getattr(self,'_prepared_tracking_signature',None)==signature:return
        self._formation_route=None
        end=self.reference_parameter_end()
        if self.traj_type in self.OPEN_TYPES and end<=1e-6:raise ValueError('开放轨迹起点没有足够的池内空间，请调整偏置或参数')
        phases=np.linspace(0,end,721)
        nominal=np.array([[self._nominal_point(t,o)] for t in phases for o in self.usv_offsets.values()])
        self._formation_route=SingleVesselCorridorRoute(phases,nominal,self.get_obstacles(),self.traj_type not in self.OPEN_TYPES)
        self._planned_sides={k:{} for k in self.usv_offsets};self._coordinated_gaps={}
        self._prepared_tracking_signature=signature

    def _tracking_geometry(self, phase, offsets, control):
        eps = .002/max(abs(self.omega_val),1e-6)
        center=phase
        if self.traj_type in self.OPEN_TYPES:
            end=self.reference_parameter_end()
            if end<1e-8:return self._tracking_point(0,offsets,control),1.,0.,0.
            eps=min(eps,end/4);center=float(np.clip(phase,eps,end-eps))
        a = self._tracking_point(center-eps, offsets, control)
        b = self._tracking_point(center, offsets, control)
        c = self._tracking_point(center+eps, offsets, control)
        derivative = (c-a)/(2*eps)
        second = (c-2*b+a)/(eps*eps)
        rate = max(float(np.linalg.norm(derivative)),1e-8)
        curvature = float(derivative[0]*second[1]-derivative[1]*second[0])/(rate**3)
        return self._tracking_point(phase,offsets,control), rate, math.atan2(derivative[1],derivative[0]), curvature

    def _tracking_previews(self, horizon=None, phase_schedule=None, return_phases=False):
        phase = self.current_t
        controls={k:self.usv_manager.get_control_system(k) for k in self.usv_offsets}
        preview={k:[] for k in controls};dt=self.animation_interval/1000.
        count=max(c.mpc.N for c in controls.values()) if horizon is None else horizon
        phase_values=[]
        for index in range(count+1):
            if phase_schedule is not None:phase=float(phase_schedule[index])
            phase_values.append(phase)
            geometry={k:self._tracking_geometry(phase,self.usv_offsets[k],c) for k,c in controls.items()}
            max_rate=max(g[1] for g in geometry.values())
            phase_rate=min(self._tracking_pace/max_rate,.1/max(abs(self.omega_val),1e-6)/dt)
            # [三船统一避障 2026-10-30] 按最急转弯成员统一限速，不让单船脱离编队。
            # Match the joint phase clock, including single-boat route adapters.
            joint_clock=getattr(getattr(self,'_formation_route',None),'smooth_rejoin',False)
            turn_limit=.35 if len(controls)>=3 or joint_clock else .45
            phase_rate=min(phase_rate,min(turn_limit/max(abs(g[3])*g[1],1e-8) for g in geometry.values()))
            if self.traj_type in self.OPEN_TYPES:phase_rate=min(phase_rate,max(0.,self.reference_parameter_end()-phase)/dt)
            if phase_schedule is not None:
                phase_rate=float((phase_schedule[min(index+1,count)]-phase_schedule[index])/dt) if index<count else float((phase_schedule[-1]-phase_schedule[-2])/dt)
            for k,(point,rate,heading,curvature) in geometry.items():
                preview[k].append([rate*phase_rate,0.,rate*phase_rate*curvature,*point,heading])
            phase+=phase_rate*dt
        result={k:np.array(v) for k,v in preview.items()}
        return (result,np.asarray(phase_values)) if return_phases else result

    def _compute_joint_circle_step(self,ramp):
        """[静态圆形蠕动修复 2026-11-02] Shared clock, unchanged hull/yaw limits."""
        items=[(o,self.usv_manager.get_control_system(k)) for k,o in self.usv_offsets.items()]
        def geometry(phase):return [self._tracking_geometry(phase,o,c) for o,c in items]
        now=geometry(self.current_t);rate_now=max(g[1] for g in now)
        pace=min(max(0.,self.desired_tracking_speed),.20)
        phase=self.current_t
        for index in range(6):
            row=now if index==0 else geometry(phase)
            rate=max(g[1] for g in row)
            phase_limit=min(.35/max(abs(g[3])*g[1],1e-8) for g in row)
            pace=min(pace,math.sqrt((phase_limit*rate)**2+2*.3*.05*index))
            phase+=.05/rate
        for (offsets,control),g in zip(items,now):
            error=float(np.linalg.norm(np.asarray(control.get_state())[3:5]-g[0]))
            pace=min(pace,max(0.,self.desired_tracking_speed)*min(1.,.12/max(error,1e-8)))
        if ramp:pace=min(pace,getattr(self,'_tracking_pace',0.)+.03)
        dt=self.animation_interval/1000.
        step=pace*dt/rate_now
        # Check the interval, so a changing arc rate cannot jump over a bend.
        for phase in np.linspace(self.current_t,self.current_t+step,5):
            row=geometry(phase)
            step=min(step,.20*dt/max(g[1] for g in row),
                     .35*dt/max(max(abs(g[3])*g[1] for g in row),1e-8))
        self.t_step=step;self._tracking_pace=step*rate_now/dt

    def _original_usv5_tracking_enabled(self):
        return (not self.dynamics_enabled and self.tracking_mode=='TTracking'
                and set(self.usv_offsets)=={'USV5'} and not self.get_obstacles())

    def _compute_original_live_t_step(self):
        # GitHub 063c160: the real-boat clock was configured at self.t, once
        # when parameters changed, not ramped/projected from the measured boat.
        dt=1e-4
        x1,y1=self.calculate_point(self.t)
        x2,y2=self.calculate_point(self.t+dt)
        arc_rate=math.hypot(x2-x1,y2-y1)/dt
        self.t_step=1. if arc_rate<1e-6 else float(np.clip(
            self.desired_tracking_speed*(self.animation_interval/1000.)/arc_rate,.001,2.))

    def _initialize_usv5_live_station(self, source, state):
        points=source.source[:-1] if source.closed else source.source
        distances=np.linalg.norm(points-state[3:5],axis=1)
        candidates=np.flatnonzero(distances<=distances.min()+.01)
        tangent=source.spline(source.arc[candidates],1)
        headings=np.arctan2(tangent[:,1],tangent[:,0])
        errors=np.abs(np.arctan2(np.sin(headings-state[5]),np.cos(headings-state[5])))
        station=float(source.arc[candidates[np.argmin(errors)]])
        source.station=source.reference_station=station
        source._live_entry_active=False
        self.current_t=source.phase(station)

    def _original_live_reference_points(self, source, state, lookahead):
        # Keep two-point LOS, but never let its target lap a boat still joining.
        source._live_entry_active=False
        source.station=source.project(state[3:5],source.station)
        previous=source.reference_station
        source.reference_station=source.station+lookahead
        if not source.closed:source.reference_station=min(source.reference_station,source.length)
        source.reference_speed=(source.reference_station-previous)/(self.animation_interval/1000.)
        self.current_t=source.phase(source.reference_station)
        x_bias,y_bias,interval=self.usv_offsets['USV5']
        points=[]
        for phase in (self.current_t,self.current_t+self.t_step):
            x,y=self.calculate_point(phase,x_offset=self.x_offset,y_offset=self.y_offset,interval=interval*np.pi/100)
            angle=self.calculate_leader_direction(phase)
            points.append((x+x_bias*np.cos(angle)-y_bias*np.sin(angle),
                           y+x_bias*np.sin(angle)+y_bias*np.cos(angle)))
        return points

    def _compute_t_step(self, ramp=True):
        """根据轨迹参数和期望跟踪速度自适应计算时间步长 t_step。

        原理：参考点沿轨迹推进的世界速度应匹配实物船能达到的速度。
        参考点世界速度 = (弧长速率 m/单位t) * (t_step / 控制周期s)
        令其等于 desired_tracking_speed，反解 t_step。
        """
        if not self.avoidance_enabled or self.traj_type in self.CLOVER_TYPES:
            return self._clover__compute_t_step()
        if self._original_usv5_tracking_enabled():
            self._compute_original_live_t_step()
            return
        if self._online_reference_enabled():
            self.t_step = 0.
            self._tracking_pace = 0.
            return  # the online field owns the local source progress, not an offline clock
        if self._simulation_preview_enabled():
            if self.is_drawing:self._prepare_tracking_plan()
            # [静态圆形蠕动修复 2026-11-02] This route has one phase
            # clock: compare each member's yaw per phase, not yaw per metre
            # followed by a second scaling using another member's arc rate.
            if getattr(getattr(self,'_formation_route',None),'smooth_rejoin',False):
                self._compute_joint_circle_step(ramp)
                return
            pace = max(0., self.desired_tracking_speed)
            # [USV2启动几何修复 2026-10-27] 复杂共同绕行限速，减少转弯后模型侧滑带来的间距波动。
            if len(self.usv_offsets)>=3 or getattr(self,'_formation_route',None) is not None:
                # [圆形编队池界修复 2026-10-28] 小半径整圈旋转的侧滑更大，采用单独的规划限速。
                pace=min(pace,.20 if len(self.usv_offsets)>=3 or self.traj_type in ('圆形','8字形') else .35)
            rate_now = None
            for key, offsets in self.usv_offsets.items():
                control = self.usv_manager.get_control_system(key)
                point, rate, _, _ = self._tracking_geometry(self.current_t, offsets, control)
                rate_now = rate if rate_now is None else max(rate_now, rate)
                phase = self.current_t
                # 0.25m制动前视；保持曲线形状，只限制沿曲线的推进速度。
                for index in range(6):
                    _, look_rate, _, curvature = self._tracking_geometry(phase, offsets, control)
                    turn_pace = (.35 if len(self.usv_offsets)>=3 else .45)/max(abs(curvature),1e-8)
                    pace = min(pace, math.sqrt(turn_pace**2+2*.3*.05*index))
                    phase += .05/look_rate
                error = float(np.linalg.norm(np.asarray(control.get_state())[3:5]-point))
                pace = min(pace, max(0.,self.desired_tracking_speed)*min(1.,.12/max(error,1e-8)))
                if self.traj_type in self.OPEN_TYPES:
                    pace=min(pace,math.sqrt(max(0.,2*.3*(self.reference_parameter_end()-self.current_t)*rate)))
            if ramp:pace = min(pace, getattr(self,'_tracking_pace',0.)+.03)
            self._tracking_pace = pace
            self.t_step = min(pace*self.animation_interval/1000./rate_now,
                              .1/max(abs(self.omega_val),1e-6))
            if self.traj_type in self.OPEN_TYPES:self.t_step=min(self.t_step,max(0.,self.reference_parameter_end()-self.current_t))
            elif abs(self.omega_val)<1e-8:self.t_step=0.;self._tracking_pace=0.
            return
        # dt = 0.01
        dt = 1e-4  # 更小的数值微步长，降低微分误差
        # x1, y1 = self.calculate_point(0)
        t_now = self.t
        x1, y1 = self.calculate_point(t_now)
        x2, y2 = self.calculate_point(t_now + dt)

        # x2, y2 = self.calculate_point(dt)
        # 参数 t 的弧长速率（m / 单位t），取 t=0 附近的局部值
        arc_rate = math.hypot(x2 - x1, y2 - y1) / dt #t每增1，参考点沿轨迹移动的距离为arc_rate * dt
        if arc_rate < 1e-6:  #轨迹几乎不动
            self.t_step = 1.0 
            return
        control_period = self.animation_interval / 1000.0  # 100/1000=0.1秒
        # V_ref = arc_rate * t_step / control_period = desired_tracking_speed
        self.t_step = self.desired_tracking_speed * control_period / arc_rate
        # 限制范围，防止参数异常导致 t_step 过大或过小
        self.t_step = float(np.clip(self.t_step, 0.001, 2.0))
    #把"一个完整周期的参考轨迹"采样成 200 个点，画成画面上那条灰色虚线。 它只负责静态显示，不参与控制。
    def draw_static_trajectory(self):
        if not self.avoidance_enabled:
            return self._plain_draw_static_trajectory()
        # 静态轨迹始终显示一个完整的2π周期，不受loop_type影响
        if self.traj_type in self.OPEN_TYPES:
            t_max=self.reference_parameter_end()
        elif self.omega_val != 0:
            # 计算显示一个完整周期所需的时间
            t_max = 2 * np.pi / self.omega_val
        else:
            t_max = self.t_max
        
        t_values = np.linspace(0, t_max, 200)
        x_values = []
        y_values = []
        
        for t in t_values:
            x, y = self.calculate_point(t)
            x_values.append(x)
            y_values.append(y)
        
        self.static_curve.setData(x_values, y_values)
        # self.update_axis_range(x_values, y_values)#更新坐标轴范围
    #"开始实验"按钮的入口函数：做防重入检查 → 复位进度 → 按模式初始化画面/编队 → 启动 100ms 控制定时器、记录实验时间、发出启动信号。 启动后每帧的工作交给定时器回调     
    def start_drawing(self, prepared_signature=None):
        if not self.avoidance_enabled:
            return self._start_plain_drawing()
        if self.dynamic_avoidance_enabled:
            if not self.dynamics_enabled or not self.single_vessel_mode:
                raise ValueError('动态避障目前仅支持单船仿真')
            if not self.dynamic_contacts:
                raise ValueError('请先配置至少一艘动态障碍船')
            self.dynamic_elapsed_s=0.
        if self.is_drawing:return
        try:self._start_static_drawing(prepared_signature)
        except Exception as error:
            self.static_journal.fail(error)
            self.stop_drawing()
            raise

    def _start_static_drawing(self, prepared_signature=None):
        if self.is_drawing:
            return
        # [USV2启动几何修复 2026-10-27] 每次启动保存准确布局，失败后也能直接复现。
        scene={'saved_at':datetime.now().isoformat(),'simulation':self.dynamics_enabled,
               'headless':QApplication.platformName()=='offscreen',
               'tracking_mode':self.tracking_mode,'type':self.traj_type,
               'parameters':[self.x_coeff,self.y_coeff,self.x_offset,self.y_offset,self.omega_val],
               'speed':self.desired_tracking_speed,'boats':self.usv_offsets,
               'experiment_scope':'single_vessel' if self.single_vessel_mode else 'formation',
               'formation_constraints':not self.single_vessel_mode,
               'avoidance_mode':'static','algorithm':self.static_algorithm,
               'obstacles':[dict(id=o.obs_id,position=list(o.position),
                   **{k:getattr(o,k) for k in ('radius','width','height','angle','mocap_source') if hasattr(o,k)}) for o in self.get_obstacles()]}
        from hashlib import sha256
        scene.update(adapter_version=ADAPTER_VERSION,model_sha256=sha256(Path(__file__).with_name('USVController.py').read_bytes()).hexdigest(),
            hull_radius_m=HULL_RADIUS,pool_bounds_m=POOL_BOUNDS,real_model_status='user_ARX_loaded_hardware_validation_pending',
            signed_thrust_simulation=True,real_boat_validated=False,
            source_hashes=source_hashes(),
            controller_parameters={k:{name:getattr(self.usv_manager.get_control_system(k).mpc,name) for name in
                ('N','Q','R','kT','a','motor_power')} for k in self.usv_offsets},
            model_equations=self.usv_manager.get_control_system(next(iter(self.usv_offsets))).mpc.ARX_EQUATIONS if self.usv_offsets else None)
        if self.tracking_mode=='RTracking':
            scene.update(selected_static_algorithm=self.static_algorithm,algorithm='return_point',
                control_pipeline='point guidance with legacy obstacle adapter; not a three-algorithm comparison')
        self._archive_stopped_live_run()
        self.static_journal.begin(scene)
        if prepared_signature is None:
            self._static_plan_report={}
        if not self.dynamics_enabled and self.tracking_mode=='TTracking' and not self._tracking_preview_enabled():
            raise ValueError('实船在线避障需要单船及受支持的参考轨迹')
        try:
            folder=Path(__file__).resolve().parent/'artifacts'/'start_scenes';folder.mkdir(parents=True,exist_ok=True)
            (folder/('start_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')).write_text(json.dumps(scene,ensure_ascii=False,indent=2),encoding='utf-8')
        except OSError as error:self.navigation_status.emit('启动场景快照保存失败：'+str(error))
        if self.single_vessel_mode and len(self.usv_offsets)!=1:
            raise ValueError('单船对比需要且只允许选择一条船')
        if not self.usv_offsets:
            raise ValueError('请先勾选至少一艘参加实验的无人船')
        if self.tracking_mode=='PTracking' and any(not self.current_paths.get(key) for key in self.active_usvs):
            raise ValueError('当前是PTracking路径跟踪，请先加载所选船的路径；返航请将实验类型选为RTracking')
        if self.dynamics_enabled and not self._simulation_preview_enabled() and self.tracking_mode=='TTracking':
            raise ValueError('当前池内轨迹预览需要NMPC控制律，请选择NMPC后开始')
        if self.tracking_mode=='TTracking' and self._tracking_preview_enabled():
            if prepared_signature is not None:
                if (prepared_signature != self._tracking_plan_signature()
                        or prepared_signature != getattr(self, '_prepared_tracking_signature', None)
                        or self._static_plan_report.get('status') not in ('geometry_passed', 'geometry_observed')):
                    raise ValueError('后台几何结果已失效，请重新开始')
            else:
                self._prepared_tracking_signature=None
                self._prepare_tracking_plan()

        if not self.dynamics_enabled and self.tracking_mode!='TTracking':
            self.command_manager.live_fault=None
            for key in self.active_usvs:
                state=self._legacy_live_state(key)
                self.usv_manager.get_control_system(key).dynamics.set_state(state)
            if self.tracking_mode=='RTracking':
                self._check_live_path([[self.return_point_x,self.return_point_y]])
        if not self.dynamics_enabled and self.tracking_mode=='TTracking':
            self.command_manager.live_fault=None
            key=next(iter(self.usv_offsets));sample=self._live_sample(key,startup=True)
            state=np.asarray(sample['state']);self._check_live_path(state[None,3:5])
            source=self._online_controller()
            pwm_from_input(0.,self.base_positive,self.base_nagitive)
            reverse_confirmed=key in LIVE_REVERSE_CONFIRMED_USVS
            self._live_turn_response=LiveTurnResponseMonitor() if reverse_confirmed and self.static_algorithm=='apf' else None
            self._live_pwm_adapter=LivePwmDirectionAdapter() if reverse_confirmed and (self.static_algorithm=='apf'
                or (self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形') and self.get_obstacles())) else None
            if self._live_turn_response is not None and self.traj_type=='8字形':
                cap=source.live_eight_parameters['alignment_motion']['maximum_pwm_difference']
                self._live_turn_response.parameters=dict(self._live_turn_response.parameters,
                    minimum_pwm_difference=cap,minimum_pwm_deflection=cap/2.)
            live_lower,live_upper=(live_tracking_input_bounds(self.base_positive,self.base_nagitive)
                if reverse_confirmed else (0.,PWM_MAX-self.base_positive))
            self.usv_manager.get_control_system(key).dynamics.set_state(state)
            source.command_position=state[3:5].copy();source.command_heading=float(state[5]);source.command_speed=max(0.,float(state[0]))
            if self.static_algorithm=='apf':
                source.initialize_live(state)
                self._static_plan_report['parameters']=dict(source.parameters)
            elif self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形') and self.get_obstacles():
                source.initialize_live(state)
                prefix='dwa' if self.static_algorithm=='dwa' else 'lcco'
                self.static_journal.scene[prefix+'_live_reference_anchor']='measured_pose_and_velocity_window' if prefix=='dwa' else 'measured_pose_projected_to_checked_LCCO_curve'
                self.static_journal.scene[prefix+'_live_execution_parameters']=dict(source.live_execution_parameters)
            self._live_prediction = None
            self._live_prediction_audit = None
            self._live_last_frame=time.monotonic()
            self.static_journal.scene.update(input_convention='deadzone_offset',control_period_s=.1,
                pwm_range=[LIVE_TRACKING_PWM_MIN,LIVE_TRACKING_PWM_MAX] if reverse_confirmed else [1000,2000],neutral_pwm=1500,deadzone_positive=self.base_positive,
                deadzone_negative=self.base_nagitive,allow_reverse=reverse_confirmed,model_input_range=[live_lower,live_upper],
                reverse_confirmation='operator_confirmed_manual_reverse_and_differential_turn_20261114' if reverse_confirmed else None,
                terminal_heading_objective=('checked_forward_arc_or_field_direction' if self.traj_type=='8字形' else 'apf_field_direction')
                    if reverse_confirmed and self.static_algorithm=='apf' else 'preview_heading',
                live_heading_parameters=dict(source.live_heading_parameters) if reverse_confirmed and self.static_algorithm=='apf' else None,
                live_entry_parameters=dict(source.live_entry_parameters) if reverse_confirmed and self.static_algorithm=='apf' else None,
                live_yaw_feedback_parameters=dict(source.live_yaw_feedback_parameters) if reverse_confirmed and self.static_algorithm=='apf' and source._live_entry_enabled else None,
                live_alignment_parameters=dict(source.live_alignment_parameters) if reverse_confirmed and self.static_algorithm=='apf' and source._live_entry_enabled else None,
                live_eight_parameters=dict(source.live_eight_parameters) if self.static_algorithm=='apf' and self.traj_type=='8字形' else None,
                live_forward_turn_parameters=dict(source.live_forward_turn_parameters) if self.static_algorithm=='apf' and self.traj_type=='8字形' else None,
                live_forward_turn_rate_objective='existing_heading_weight_times_prediction_horizon_squared'
                    if self.static_algorithm=='apf' and self.traj_type=='8字形' else None,
                live_turn_response_parameters=dict(self._live_turn_response.parameters) if self._live_turn_response is not None else None,
                live_pwm_transition_parameters=dict(self._live_pwm_adapter.parameters) if self._live_pwm_adapter is not None else None,
                pose_timeout_s=LIVE_POSE_MAX_AGE_S,reference_speed_cap_mps=LIVE_REFERENCE_SPEED_CAP)
            from PoolSafety import live_obstacle_margin
            self.static_journal.scene['live_obstacle_margin_m']=live_obstacle_margin(self.static_algorithm,self.traj_type,self.tracking_mode)
        self.is_drawing = True
        self.static_journal.status='running'
        if self._apf_observation_enabled():
            self.navigation_status.emit('纯APF仿真观察：碰障/卡滞如实记录并继续；数值或底层保护故障仍终止。')
        self.current_t = 0.0
        if self._original_usv5_tracking_enabled():self._compute_original_live_t_step()
        self._projection_animation.stop()
        self._projection_display_station = 0.
        self._projection_display_history = [0.]
        self._tracking_pace = 0.
        self._terminal_hold_ticks=0
        # RTracking模式：返航模式，不需要轨迹曲线，只启动计时器
        if self.tracking_mode == 'RTracking':
            self.setup_usv_trajectory_curves()
            for key in self.active_usvs:
                state=self.usv_manager.get_control_system(key).get_state()
                x,y=map(float,state[3:5])
                self.dynamics_trajectory_data[key]={'x':[x],'y':[y]}
                if key not in self.dynamics_trajectory_curves:
                    self.dynamics_trajectory_curves[key]=self.plot_widget.plot(
                        pen=pg.mkPen(self.usv_colors.get(key,(128,128,128)),style=Qt.DashLine,width=2))
                self.dynamics_trajectory_curves[key].setData([x],[y])
                self.current_point_markers[key].setData([x],[y])
                self.crosshair_markers[key].setData([x],[y])
            if not self.dynamics_enabled:self.command_manager.arm_live(self.active_usvs)
            self.animation_timer.start(self.animation_interval)
            self.experiment_start_time = time.time()
            self.trajectory_started.emit("started")
            return
        
        # 初始化所有激活USV的轨迹数据
        self.setup_usv_trajectory_curves()
        
        # 计算参考轨迹的当前方向角（所有USV共享相同的参考轨迹方向）
        reference_angle = self.calculate_leader_direction(self.current_t)
        
        # 计算参考轨迹的初始位置并更新虚拟领航点原点
        reference_x, reference_y = self.calculate_point(0)
        self.virtual_leader_marker.setData([reference_x], [reference_y])
        
        # 计算初始位置并更新标记
        for usv_id in self.active_usvs:
            x_bias, y_bias, interval = self.usv_offsets[usv_id]
            
            # 将相对偏移量转换为全局坐标系下的偏移量
            # 基于参考轨迹的初始方向角进行旋转变换
            global_x_bias = x_bias * np.cos(reference_angle) - y_bias * np.sin(reference_angle)
            global_y_bias = x_bias * np.sin(reference_angle) + y_bias * np.cos(reference_angle)
            
            # 计算当前时间点的轨迹坐标（应用轨迹整体偏移量和转换后的全局偏移量）
            x, y = self.calculate_point(0, x_offset=self.x_offset + global_x_bias, y_offset=self.y_offset + global_y_bias, interval=interval * np.pi/100)
            
            if self.dynamics_enabled:
                cs=self.usv_manager.get_control_system(usv_id)
                sides=getattr(self,'_planned_sides',{}).get(usv_id,{})
                cs.obstacle_avoidance.path_detour_sides=dict(sides)
                angle=(self.calculate_leader_direction(0.) if self._online_reference_enabled()
                       else self._tracking_geometry(0.,(x_bias,y_bias,interval),cs)[2])
                self.usv_manager.reset_control_system(usv_id, [0.,0.,0.,x,y,angle])
                cs.obstacle_avoidance.path_detour_sides=dict(sides)

            self.current_point_markers[usv_id].setData([x], [y])
            self.crosshair_markers[usv_id].setData([x], [y])
        
        self.static_journal.initial_boats={k:np.asarray(self.usv_manager.get_control_system(k).get_state()).tolist() for k in self.usv_offsets} if self.dynamics_enabled else {}
        if not self.dynamics_enabled and self.tracking_mode=='TTracking':
            if self._original_usv5_tracking_enabled():
                source=self._online_controller()
                self._initialize_usv5_live_station(source,np.asarray(self._live_sample('USV5')['state']))
                self._projection_display_station=source.reference_station;self._projection_display_history=[source.reference_station]
                self._render_path_reference(source.reference_station)
            elif self.static_algorithm=='apf' or (self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形')):
                source=self._online_controller();self.current_t=source.phase(source.station)
                self._projection_display_station=source.station;self._projection_display_history=[source.station]
                self._render_path_reference(source.station)
        if not self.dynamics_enabled:self.command_manager.arm_live(self.usv_offsets)
        self.animation_timer.start(self.animation_interval)  # 定时器间隔改为animation_interval毫秒
        self.experiment_start_time = time.time()

        self.trajectory_started.emit("started")
    #计算虚拟领航点在轨迹参数 t 处的"前进方向角"——即轨迹切线方向，单位弧度，范围 (-π, π]。
    def calculate_leader_direction(self, t):
        """计算领航者在指定时间点的方向（轨迹的切线方向）"""
        if not self.avoidance_enabled or self.traj_type in self.CLOVER_TYPES:
            return self._clover_calculate_leader_direction(t)
        # 使用中心差分法计算方向
        delta_t = 0.01
        x1, y1 = self.calculate_point(t - delta_t)
        x2, y2 = self.calculate_point(t + delta_t)
        
        # 计算方向向量
        dx = x2 - x1
        dy = y2 - y1
        
        # 计算方向角（弧度）
        angle = np.arctan2(dy, dx)
        
        return angle
    #定时心跳 + 模式分发 刷新左上角时钟
    def update_animation(self):
        if not self.avoidance_enabled:
            return self._plain_update_animation()
        try:
            return self._update_animation_checked()
        except (RuntimeError, ValueError) as exc:
            self.stop_drawing()
            self.terminal_status_label.setText('运行停止：'+str(exc))
            self.terminal_control_failed.emit(str(exc))

    def _update_animation_checked(self):
        if not self.avoidance_enabled:
            return self._update_plain_animation()
        # 更新时间显示
        if self.time_display is not None:
            view_range = self.plot_widget.viewRange()
            self.time_display.setPos(view_range[0][0], view_range[1][1])
            current_time = time.time()
            elapsed_software = current_time - self.start_time
            software_time_str = f"{int(elapsed_software // 3600):02d}:{int((elapsed_software % 3600) // 60):02d}:{int(elapsed_software % 60):02d}"
            if self.experiment_start_time is not None:
                elapsed_experiment = current_time - self.experiment_start_time
                experiment_time_str = f"{elapsed_experiment:.1f}s"
                self.time_display.setText(f"系统运行: {software_time_str}\n实验仿真: {experiment_time_str}")
            else:
                self.time_display.setText(f"系统运行: {software_time_str}")

        # 检查是否处于路径跟踪模式
        if self.tracking_mode == 'PTracking':  
            if self.current_paths:
                try:self.update_path_tracking()
                except (ValueError,RuntimeError,KeyError) as error:
                    self.static_journal.fail(error);self.stop_drawing();self.safety_fault.emit(str(error))
            else:
                 self.stop_drawing()
                # 弹窗提示，没有路径，
                 QMessageBox.warning(
                    self,
                    "路径跟踪启动失败",
                    "请先加载路径。",
                    QMessageBox.Ok
                ) 
                 self.animation_timer.stop()
        elif self.tracking_mode == 'WTracking':
            if self.current_paths:
                try:self.update_waypoint_tracking()
                except (ValueError,RuntimeError,KeyError) as error:
                    self.static_journal.fail(error);self.stop_drawing();self.safety_fault.emit(str(error))
            else:
                self.stop_drawing()
                # 弹窗提示，还没有打点航线
                QMessageBox.warning(
                    self,
                    "打点航点启动失败",
                    "请先在“路径规划-打点航点”中打点并右键确认生成航线。",
                    QMessageBox.Ok
                )
                self.animation_timer.stop()
        elif self.tracking_mode == 'TTracking':
            try:self.update_trajevtory_tracking()
            except Exception as error:
                self.stop_drawing();self.safety_fault.emit(str(error))
        elif self.tracking_mode == 'RTracking':
            try:self.update_return_tracking()
            except (ValueError,RuntimeError,KeyError) as error:
                self.static_journal.fail(error);self.stop_drawing();self.safety_fault.emit(str(error))
        if self.dynamic_avoidance_enabled:self._refresh_dynamic_obstacle_plot()
    #返航模式
    def update_return_tracking(self):
        if not self.avoidance_enabled:
            return self._plain_update_return_tracking()
        """
        更新返航跟踪状态：引导选中的USV回到预设的返航点
        """
        return_reached_threshold = 0.2  # 到达返航点阈值（米）
        all_reached_return = False
        
        for usv_id in self.active_usvs:                  
            # 使用USV控制器导航到返航点
            target_point = (self.return_point_x, self.return_point_y)
            next_target = (self.return_point_x - 0.14, self.return_point_y - 0.14)
            if self.dynamics_enabled is False: #实船走下面
                # 获取USV当前状态
                current_state = self._legacy_live_state(usv_id)
                if len(self.active_usvs)==1 and np.linalg.norm(np.asarray(current_state)[3:5]-target_point)<return_reached_threshold:
                    self.stop_drawing()
                    self.navigation_status.emit('已到达返航点，已请求停桨')
                    return
                result = self._control_with_terminal(usv_id, target_point, next_target, current_state, obstacles=self.get_obstacles())
                if result is None:raise ValueError('返航控制器没有返回有效状态')
                self._send_legacy_live_command(usv_id, result)
                n=self.static_journal.frames
                if n==0:self.static_journal.initial_boats[usv_id]=list(current_state)
                self.static_journal.history.append(dict(frame=n,simulation_time_s=None,
                    measurement_time_s=self._legacy_measurement['timestamp'],
                    boats={usv_id:dict(state=list(current_state),reference=list(target_point),
                        reference_state=[result['desired_speed'],0.,0.,*target_point,result['desired_heading']])},
                    live=dict(self._last_legacy_live_packet),
                    wall_gap_m=float(hull_wall_clearance(np.asarray(current_state)[3:5]))))
                self.static_journal.frames=n+1
            else:
                # 动力学仿真模式
                result = self._control_with_terminal(usv_id, target_point, next_target, obstacles=self.get_obstacles())
            
            if result is not None:
                dynamic_x = result.get('x', 0)
                dynamic_y = result.get('y', 0)
                
                # 发出USV状态更新信号
                self.usv_state_updated.emit(str(usv_id), result)
                
                # 更新动力学轨迹数据
                if usv_id in self.dynamics_trajectory_data:
                    self.dynamics_trajectory_data[usv_id]['x'].append(dynamic_x)
                    self.dynamics_trajectory_data[usv_id]['y'].append(dynamic_y)
                    
                    if len(self.dynamics_trajectory_data[usv_id]['x']) > self.MAX_TRAJECTORY_POINTS:
                        self.dynamics_trajectory_data[usv_id]['x'] = self.dynamics_trajectory_data[usv_id]['x'][-self.MAX_TRAJECTORY_POINTS:]
                        self.dynamics_trajectory_data[usv_id]['y'] = self.dynamics_trajectory_data[usv_id]['y'][-self.MAX_TRAJECTORY_POINTS:]
                    
                    if usv_id in self.dynamics_trajectory_curves:
                        self.dynamics_trajectory_curves[usv_id].setData(
                            self.dynamics_trajectory_data[usv_id]['x'],
                            self.dynamics_trajectory_data[usv_id]['y']
                        )
                
                # 更新当前点和十字准线为实际位置
                if usv_id in self.current_point_markers:
                    self.current_point_markers[usv_id].setData([dynamic_x], [dynamic_y])
                if usv_id in self.crosshair_markers:
                    self.crosshair_markers[usv_id].setData([dynamic_x], [dynamic_y])

                if((dynamic_x - target_point[0])**2 + (dynamic_y - target_point[1])**2 < return_reached_threshold**2):
                    all_reached_return = True
                else:
                    all_reached_return = False
        
        # 所有USV都到达返航点，自动停止
        if all_reached_return:
            self.stop_drawing()
    #PtracKing路径跟踪模式
    def update_path_tracking(self):
        if not self.avoidance_enabled:
            return self._plain_update_path_tracking()
        """
        更新路径跟踪状态
        """
        # 检查是否所有USV都到达了终点
        all_reached_end = True
        
        for usv_id in self.active_usvs:
            if usv_id not in self.current_paths or not self.current_paths[usv_id]:#该USV没有路径等，跳过控制
                continue
            
            # 获取当前路径和目标航迹点索引
            path = self.current_paths[usv_id]
            index = self.current_waypoint_indices[usv_id]
            
            # 检查是否到达最后一个航迹点
            if index >= len(path):
                # 到达终点，停止控制
                continue
            
            all_reached_end = False
            
            # 获取当前目标航迹点和下一个航迹点
            target_point = path[index]
            next_target_point = path[min(index + 1, len(path) - 1)]
            
            # 实船 使用动力学仿真更新位置，传递预先计算的参考点和下一个参考点
            if self.dynamics_enabled is False:
                # 获取USV当前状态
                current_state = self._legacy_live_state(usv_id)
                result = self._control_with_terminal(usv_id, target_point, next_target_point, current_state, obstacles=self.get_obstacles())
                if result is not None:
                    self._send_legacy_live_command(usv_id, result)
            else:
                # 动力学仿真模式
                # 传递当前目标点和下一个目标点
                result = self._control_with_terminal(usv_id, target_point, next_target_point, obstacles=self.get_obstacles())
            self.current_waypoint_indices[usv_id] += 1
            # 只有当control_usv返回有效结果时才进行解包
            if result is not None:
                dynamic_x = result['x']
                dynamic_y = result['y']
                                        
                # 发出USV状态更新信号，确保usv_id是字符串类型
                self.usv_state_updated.emit(str(usv_id), result)
                
                # 更新动力学轨迹数据
                if usv_id in self.dynamics_trajectory_data:
                    self.dynamics_trajectory_data[usv_id]['x'].append(dynamic_x)
                    self.dynamics_trajectory_data[usv_id]['y'].append(dynamic_y)
                    
                    # 限制动力学轨迹数据点数量，防止内存泄漏
                    if len(self.dynamics_trajectory_data[usv_id]['x']) > self.MAX_TRAJECTORY_POINTS:
                        self.dynamics_trajectory_data[usv_id]['x'] = self.dynamics_trajectory_data[usv_id]['x'][-self.MAX_TRAJECTORY_POINTS:]
                        self.dynamics_trajectory_data[usv_id]['y'] = self.dynamics_trajectory_data[usv_id]['y'][-self.MAX_TRAJECTORY_POINTS:]
                    
                    # 更新动力学轨迹曲线
                    if usv_id in self.dynamics_trajectory_curves:
                        self.dynamics_trajectory_curves[usv_id].setData(
                            self.dynamics_trajectory_data[usv_id]['x'],
                            self.dynamics_trajectory_data[usv_id]['y']
                        )
                    
                    # 更新当前点标记和十字准线为动力学仿真位置
                    if usv_id in self.current_point_markers:
                        self.current_point_markers[usv_id].setData([dynamic_x], [dynamic_y])
                    if usv_id in self.crosshair_markers:
                        self.crosshair_markers[usv_id].setData([dynamic_x], [dynamic_y])
        
        # 如果所有USV都到达了终点，停止动画
        if all_reached_end:
            self.stop_drawing()
    #WTracking（打点航点）模式 的核心循环，每 100ms 调用一次。
    def update_waypoint_tracking(self):
        """
        更新打点航点跟踪状态

        WTracking 与 PTracking 使用同一套逐航点跟踪内核（current_paths +
        current_waypoint_indices），区别只在航线来源：PTracking 的航线来自外部加载/
        覆盖规划；WTracking 的航线来自鼠标手动打点、右键确认后生成的航线。
        单独保留入口函数，方便后续为打点模式定制逻辑（如到点判断、不同速度）。
        """
        self.update_path_tracking()
    #TTracking（轨迹跟踪/虚拟领航者编队）模式 的核心循环，每 100ms 调用一次。            
    def update_trajevtory_tracking(self):
        if not self.avoidance_enabled:
            return self._update_plain_tracking()
        """[静态三算法接口 2026-11-02] One frame, shared inter-vessel safety."""
        saved={k:copy.deepcopy(self.usv_manager.get_control_system(k).dynamics) for k in self.usv_offsets} if self.dynamics_enabled else {}
        phase=self.current_t
        dynamic_elapsed=self.dynamic_elapsed_s
        begin=time.perf_counter()
        try:
            self._update_trajevtory_tracking()
            if self.dynamic_avoidance_enabled and self.dynamics_enabled:
                next_time=dynamic_elapsed+self.animation_interval/1000.
                for key,old_dynamics in saved.items():
                    old_position=np.asarray(old_dynamics.get_state())[3:5]
                    new_position=np.asarray(self.usv_manager.get_control_system(key).get_state())[3:5]
                    for contact in self.dynamic_contacts:
                        before=old_position-contact.position_at(dynamic_elapsed)
                        after=new_position-contact.position_at(next_time)
                        displacement=after-before
                        fraction=float(np.clip(-(before@displacement)/max(displacement@displacement,1e-12),0.,1.))
                        gap=float(np.linalg.norm(before+fraction*displacement)-HULL_RADIUS-contact.radius)
                        if gap<0.:
                            raise ValueError(f'{key}与{contact.obs_id}发生动态扫掠碰撞，已回滚本帧')
                self.dynamic_elapsed_s += self.animation_interval/1000.
            if any(not np.isfinite(self.usv_manager.get_control_system(k).get_state()).all() for k in saved):
                raise ValueError('仿真状态数值发散，已终止；结果不能作为正常航行')
            for a,b in itertools.combinations(saved,2):
                start=saved[a].get_state()[3:5]-saved[b].get_state()[3:5]
                end=self.usv_manager.get_control_system(a).get_state()[3:5]-self.usv_manager.get_control_system(b).get_state()[3:5]
                step=end-start;q=float(np.clip(-(start@step)/max(step@step,1e-12),0,1))
                if np.linalg.norm(start+q*step)<2*HULL_RADIUS+NUMERICAL_CLEARANCE:
                    raise ValueError('下一帧船间净空不足，整帧已拒绝；未裁剪或传送船的位置')
        except Exception as error:
            self.static_journal.fail(error)
            for key,value in saved.items():self.usv_manager.get_control_system(key).dynamics=value
            self.current_t=phase
            self.dynamic_elapsed_s=dynamic_elapsed
            if not self.dynamics_enabled:
                self.command_manager.disarm_live()
                try:
                    key=next(iter(self.usv_offsets));control=self.usv_manager.get_control_system(key)
                    self._static_plan_report['failure_context']=dict(state=control.get_state().tolist(),
                        mpc=getattr(control.mpc,'last_solve_failure',None),
                        model_prediction_audit=getattr(self,'_live_prediction_audit',None),
                        turn_response=None if self._live_turn_response is None else dict(self._live_turn_response.last),
                        pwm_transition=None if self._live_pwm_adapter is None else dict(self._live_pwm_adapter.last),
                        measured_obstacle_approach=getattr(self._online_controller(),'_live_obstacle_approach_details',None),
                        online=getattr(self._online_controller(),'last',{}))
                    folder=Path(__file__).resolve().parent/'artifacts'/'live_failures';folder.mkdir(parents=True,exist_ok=True)
                    target=folder/('failure_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                    self.static_journal.export(target,self._static_plan_report)
                    self.navigation_status.emit('实船失败日志已保存：'+str(target))
                except Exception as log_error:self.navigation_status.emit('实船失败日志保存失败：'+str(log_error))
            raise
        if self.static_journal.scene is not None:
            boats={}
            for k in self.usv_offsets:
                cs=self.usv_manager.get_control_system(k)
                boats[k]={'state':np.asarray(cs.get_state()).tolist(),'reference':list(cs.reference_point),
                    'commanded_thrust_model_input':[float(cs.Tp),float(cs.Ts)],'traffic':{},
                    'desired_speed_mps':float(cs.desired_speed),'desired_heading_rad':float(cs.desired_heading),
                    'reference_state':np.asarray(cs.tracking_reference_preview[0]).tolist() if cs.tracking_reference_preview is not None else None,
                    'solver_status':(cs.mpc.solver.stats().get('return_status','not_solved')
                                     if cs.current_control=='NMPC' else cs.current_control)}
            positions=np.array([b['state'][3:5] for b in boats.values()])
            n=self.static_journal.frames
            self.static_journal.history.append({'frame':n,'simulation_time_s':(n+1)*.1,'wall_elapsed_s':time.monotonic()-self.static_journal.wall_start,
                'phase_before':phase,'phase_after':self.current_t,'reference_pace_mps':self._tracking_pace,
                'frame_compute_s':time.perf_counter()-begin,'boats':boats,
                'wall_gap_m':float(hull_wall_clearance(positions).min()),
                'pair_distances_m':{a+'-'+b:float(np.linalg.norm(positions[i]-positions[j]))
                    for i,a in enumerate(boats) for j,b in enumerate(boats) if i<j},
                'obstacle_gap_m':min((float(surface_distance(positions,o).min()-HULL_RADIUS) for o in self.get_obstacles()),default=None)})
            if self._online_apf_enabled():
                self.static_journal.history[-1]['online_apf'] = dict(self._online_apf.last)
                self._static_plan_report['online_frames'] = n+1
                self._static_plan_report['force_evaluations'] = self._online_apf.force_evaluations
            elif self._online_local_enabled():
                self.static_journal.history[-1]['online_local'] = dict(self._online_local.last)
                self._static_plan_report['online_frames'] = n+1
            if not self.dynamics_enabled:
                self.static_journal.history[-1]['simulation_time_s']=None
                self.static_journal.history[-1]['measurement_time_s']=self._last_live_packet['measurement']['timestamp']
                self.static_journal.history[-1]['live']=dict(self._last_live_packet)
            self.static_journal.frames+=1
            if self._apf_observation_enabled() or (self.single_vessel_mode and self._simulation_preview_enabled()):
                starts=np.array([saved[k].get_state()[3:5] for k in boats])
                messages=self.static_journal.observe_apf(starts,positions,self.get_obstacles(),
                    self.usv_offsets,self.reference_parameter_end(),required_wall=self.CIRCLE_TRACKING_WALL_CLEARANCE
                    if self.traj_type=='圆形' and (len(boats)>=3 or self.single_vessel_mode) else NUMERICAL_CLEARANCE,
                    label=ALGORITHMS[self.static_algorithm])
                for message in messages:self.navigation_status.emit(message)

    def _render_path_reference(self, station):
        """Render the governed original-curve reference, never drive control from animation."""
        if not self._online_reference_enabled():return
        source = self._online_controller()
        self._projection_display_station = float(station)
        point = source.point(self._projection_display_station)
        self.virtual_leader_marker.setData([point[0]], [point[1]])
        key = next(iter(self.usv_offsets))
        if key in self.trajectory_curves:
            start = min(self._projection_display_history[0], self._projection_display_station)
            values = np.linspace(start, self._projection_display_station,
                                 max(2, int(math.ceil((self._projection_display_station-start)/.005))+1))
            values = values % source.length if source.closed else np.clip(values, 0, source.length)
            points = source.spline(values)
            self.trajectory_curves[key].setData(points[:,0], points[:,1])
        source.last.update(display_reference_kind='governed_original_reference',
            display_source_station_m=self._projection_display_station,
            display_reference_point=list(map(float, point)),
            display_projection_lag_m=float(max(0., source.reference_station-self._projection_display_station)))

    def _plain_live_tracking_preview(self, controller, state, count, desired_speed):
        """Reuse the original curve preview when no obstacle is configured."""
        controller._live_entry_active=False
        controller._live_alignment_active=False
        controller._live_forward_turn_active=False
        controller._live_forward_terminal_heading=None
        controller._live_contour_heading_capture=False
        controller.station=controller.project(state[3:5],controller.station)
        self.current_t=controller.phase(controller.reference_station)
        key=next(iter(self.usv_offsets))
        error=float(np.linalg.norm(state[3:5]-self._nominal_point(self.current_t,self.usv_offsets[key])))
        dt=self.animation_interval/1000.
        target=max(0.,desired_speed)*min(1.,.12/max(error,1e-8))
        seed=max(0.,controller.command_speed or 0.)
        self._tracking_pace=min(target,seed+controller.parameters['acceleration_cap_mps2']*dt)
        previews,phases=self._tracking_previews(horizon=count,return_phases=True)
        preview=previews[key]
        controller.command_speed=float(preview[0,0])
        controller.last=dict(reference_generation='original_curve_tracking',avoidance_active=False,
            live_forward_turn_active=False,live_heading_alignment_active=False,
            nominal_preview_phases=phases.tolist())
        self.static_journal.scene['navigation_mode']='original_curve_tracking'
        self.static_journal.scene['terminal_heading_objective']='preview_heading'
        self._static_plan_report['reference_generation']='original_curve_tracking'
        return preview,phases

    def _update_online_apf_tracking(self):
        key = next(iter(self.usv_offsets))
        control = self.usv_manager.get_control_system(key)
        controller = self._online_controller()
        if self.dynamic_avoidance_enabled:
            if not self.dynamics_enabled:raise ValueError('动态避障仅开放仿真，实船入口禁止启动')
            controller.dynamic_contacts=tuple(self.dynamic_contacts)
            controller.dynamic_now=self.dynamic_elapsed_s
        else:
            controller.dynamic_contacts=()
        effective_speed=self.desired_tracking_speed if self.dynamics_enabled else min(self.desired_tracking_speed,LIVE_REFERENCE_SPEED_CAP)
        sample=None
        prediction_audit=None
        if not self.dynamics_enabled:
            sample=self._live_sample(key)
            previous=getattr(self, '_live_prediction', None)
            if previous is not None:
                elapsed=sample['timestamp']-previous['measurement_time_s']
                error=np.asarray(sample['state'])-np.asarray(previous['predicted_state'])
                error[5]=math.atan2(math.sin(error[5]),math.cos(error[5]))
                comparable=abs(elapsed-previous['prediction_period_s'])<=.03
                prediction_audit=dict(previous,measurement_interval_s=float(elapsed),
                    comparable_period=bool(comparable),measured_state=list(sample['state']),
                    # Retain raw paired states even when a delayed frame prevents comparison.
                    state_error=error.tolist() if comparable else None)
            self._live_prediction_audit=prediction_audit
            now=time.monotonic()
            if now-self._live_last_frame>.30:raise ValueError('实船控制更新超时，已停桨')
            self._live_last_frame=now
            control.dynamics.set_state(sample['state'])
            self._check_live_path(np.asarray(sample['state'])[None,3:5])
            control.live_tracking=True
            control.live_allow_reverse=key in LIVE_REVERSE_CONFIRMED_USVS and not self._original_usv5_tracking_enabled()
            control.live_input_lower,control.live_input_upper=(live_tracking_input_bounds(self.base_positive,self.base_nagitive)
                if control.live_allow_reverse else (None,PWM_MAX-self.base_positive))
            if self._original_usv5_tracking_enabled():
                control.live_input_lower=0.
                control.live_input_upper=live_tracking_input_bounds(self.base_positive,self.base_nagitive)[1]
        else:
            control.live_tracking=False;control.live_allow_reverse=False;control.live_input_lower=None
        original_tracking=bool(sample is not None and self._original_usv5_tracking_enabled())
        plain_tracking=bool(sample is not None and not self.get_obstacles() and not original_tracking)
        control.tracking_yaw_disturbance=0.
        if sample is not None and self.static_algorithm=='apf':
            controller.check_live_obstacle_approach(sample['state'],self.get_obstacles(),desired_speed=effective_speed)
        if not (plain_tracking or original_tracking) and sample is not None and self.static_algorithm=='apf' and control.live_allow_reverse and controller._live_entry_enabled:
            control.tracking_yaw_disturbance=controller.update_live_yaw_feedback(
                sample['state'],sample['timestamp'],getattr(self,'_live_prediction',None))
        live_measured_preview=bool(sample is not None and (self.static_algorithm=='apf'
            or (self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形'))))
        make_preview=controller.preview_live if live_measured_preview else controller.preview
        if original_tracking:
            reference_point,next_reference_point=self._original_live_reference_points(
                controller,control.get_state(),control.los_guidance.lookahead_distance)
            preview=None
            controller._live_entry_active=False;controller._live_alignment_active=False
            controller._live_forward_turn_active=False;controller._live_contour_heading_capture=False
            controller.last=dict(reference_generation='measured_progress_two_point_los',avoidance_active=False,
                original_source_commit='063c160',original_reference_point=list(reference_point),
                original_next_reference_point=list(next_reference_point),original_t_step=self.t_step)
            self.static_journal.scene['navigation_mode']='measured_progress_two_point_los'
            self.static_journal.scene['allow_reverse']=False
            self.static_journal.scene['model_input_range']=[control.live_input_lower,control.live_input_upper]
            self.static_journal.scene['terminal_heading_objective']='LOS_single_target'
            self._static_plan_report['reference_generation']='measured_progress_two_point_los'
        elif plain_tracking:
            preview,nominal_phases=self._plain_live_tracking_preview(controller,control.get_state(),control.mpc.N,effective_speed)
        else:
            preview = make_preview(control.get_state(), self.get_obstacles(), control.mpc.N,
                                         self.animation_interval/1000., effective_speed)
        if sample is not None and preview is not None:self._check_live_path(preview[:,3:5])
        control.tracking_reference_preview = preview
        control.tracking_speed_limit_mps=effective_speed if original_tracking else None
        control.tracking_terminal_heading=None
        control.tracking_position_target=None
        control.tracking_heading_alignment=False
        control.tracking_forward_turn=False
        if not (plain_tracking or original_tracking) and sample is not None and self.static_algorithm=='apf' and control.live_allow_reverse:
            control.tracking_terminal_heading=controller.live_terminal_heading(sample['state'],sample['timestamp'])
            control.tracking_heading_alignment=controller._live_alignment_active
            control.tracking_position_target=controller.live_position_target(sample['state'],self.get_obstacles(),effective_speed)
            control.tracking_forward_turn=bool(self.traj_type=='8字形' and controller._live_forward_turn_active
                and not control.tracking_heading_alignment)
        elif (sample is not None and self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形')
                and control.live_allow_reverse and self.get_obstacles()):
            (control.tracking_terminal_heading,control.tracking_heading_alignment,
             control.tracking_position_target)=controller.live_tracking_targets(
                sample['state'],self.get_obstacles(),control.mpc.N,self.animation_interval/1000.,effective_speed)
            # During ordinary DWA cruise use forward-only input bounds. Tiny
            # alternating reverse requests repeatedly reset the ESC dwell.
            # Alignment and measured overspeed retain the full signed range.
            if controller._live_forward_only_active and not control.tracking_heading_alignment:
                control.live_input_lower=0.
            elif controller._live_translation_braking:
                threshold=controller.live_execution_parameters['alignment_motion']['translation_exit_mps']
                if sample['state'][0]>threshold:control.live_input_upper=0.
                elif sample['state'][0]<-threshold:control.live_input_lower=0.
            elif getattr(controller,'_live_reference_pending',False):
                control.live_input_lower=control.live_input_upper=0.
        control.tracking_wall_clearance = controller.parameters['wall_clearance_m']
        control.traffic_contacts = []
        if not original_tracking:
            reference_point,next_reference_point=tuple(preview[0,3:5]),tuple(preview[1,3:5])
        result = self._control_with_terminal(key, reference_point, next_reference_point,
                                              usv_state=sample['state'] if sample is not None else None,obstacles=self.get_obstacles())
        if result is None:raise ValueError('在线局部控制器没有返回有效状态')
        if sample is not None:
            latest=self._live_sample(key)
            if self.static_algorithm=='apf':
                controller.check_live_obstacle_approach(latest['state'],self.get_obstacles(),desired_speed=effective_speed)
            converter=live_tracking_pwm if control.live_allow_reverse else pwm_from_input
            requested_pwms=[converter(v,self.base_positive,self.base_nagitive) for v in (control.Tp,control.Ts)]
            alignment_motion=(dict(controller.live_eight_parameters['alignment_motion'],
                speed_mps=float(np.linalg.norm(latest['state'][:2])),yaw_rate_rps=float(latest['state'][2]))
                if self.static_algorithm=='apf' and self.traj_type=='8字形' else None)
            if self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形') and self.get_obstacles():
                alignment_motion=dict(controller.live_execution_parameters['alignment_motion'],
                    speed_mps=float(np.linalg.norm(latest['state'][:2])),yaw_rate_rps=float(latest['state'][2]))
            pwms=requested_pwms if self._live_pwm_adapter is None else self._live_pwm_adapter.prepare(
                requested_pwms,time.monotonic(),alignment=control.tracking_heading_alignment,
                positive=self.base_positive,negative=self.base_nagitive,alignment_motion=alignment_motion,
                moving_turn=bool(self.static_algorithm=='apf' and self.traj_type=='8字形'
                    and controller._live_forward_turn_active and not control.tracking_heading_alignment))
            actual=[input_from_pwm(v,self.base_positive,self.base_nagitive) for v in pwms]
            response=None if self._live_turn_response is None else self._live_turn_response.check(
                latest['timestamp'],latest['state'],pwms,control.tracking_heading_alignment)
            candidate=copy.deepcopy(control.dynamics);candidate.set_state(latest['state'])
            candidate.previous_arx_derivatives=control.mpc._prev_derivs.copy()
            points=[candidate.get_state()[3:5].copy()]
            next_state=None
            for step in range(2):
                candidate.update_state(*actual)
                predicted=candidate.get_state().copy()
                predicted[2]+=candidate.T*control.tracking_yaw_disturbance
                candidate.set_state(np.r_[predicted, candidate.previous_arx_derivatives])
                points.append(candidate.get_state()[3:5].copy())
                if step==0:next_state=candidate.get_state().copy()
            self._check_live_path(points)
            if not self.command_manager.send_control_command(key,*pwms):raise ValueError('实船指令发送失败或看门狗已停桨')
            if self._live_pwm_adapter is not None:self._live_pwm_adapter.commit(pwms,time.monotonic())
            control.Tp,control.Ts=actual;control.mpc._prev_ctrl=tuple(actual)
            result.update(pwml=actual[0],pwmr=actual[1])
            reported_status=None
            if self.live_status_provider is not None:
                reported_status=copy.deepcopy(self.live_status_provider(key))
                if reported_status is not None:
                    received=reported_status.get('received_at')
                    reported_status['age_s']=None if received is None else time.time()-received
            self._last_live_packet=dict(measurement=sample,pre_send_measurement=latest,actual_pwm=pwms,
                obstacle_measurements=copy.deepcopy(self._live_obstacle_measurements),
                requested_pwm=requested_pwms,
                pwm_transition=None if self._live_pwm_adapter is None else dict(self._live_pwm_adapter.last),
                reported_status=reported_status,
                model_inputs=actual,reverse_allowed=control.live_allow_reverse,
                navigation_heading_weight=min(control.mpc.Q[3],control.mpc.Q[4])*control.los_guidance.lookahead_distance**2
                    if control.live_allow_reverse else 0.,
                terminal_heading_target_rad=control.tracking_terminal_heading,
                position_tracking_target_m=None if control.tracking_position_target is None else control.tracking_position_target.tolist(),
                yaw_disturbance_rps2=control.tracking_yaw_disturbance,
                heading_alignment=control.tracking_heading_alignment,
                forward_turn=bool((self.static_algorithm=='apf' and controller._live_forward_turn_active)
                    or (self.static_algorithm in ('dwa','corridor') and getattr(controller,'_live_forward_turn_active',False))),
                forward_turn_rate_tracking=bool(control.tracking_forward_turn),
                execution_input_lower=None if control.live_input_lower is None else float(control.live_input_lower),
                execution_input_upper=None if control.live_input_upper is None else float(control.live_input_upper),
                navigation_weights=dict(control.mpc.last_navigation_weights)
                    if hasattr(control.mpc,'last_navigation_weights') else None,
                measured_obstacle_approach=dict(controller._live_obstacle_approach_details) if self.static_algorithm=='apf' else None,
                turn_response=response,
                model_prediction_audit=prediction_audit)
            self._live_prediction=dict(measurement_time_s=latest['timestamp'],prediction_period_s=float(candidate.T),
                predicted_state=next_state.tolist(),applied_model_inputs=list(actual),actual_pwm=list(pwms),
                yaw_disturbance_rps2=control.tracking_yaw_disturbance,
                nominal_yaw_rate_rps=float(next_state[2]-candidate.T*control.tracking_yaw_disturbance),
                assumption='previous command held for one model period; firmware execution not acknowledged')
        self._tracking_pace = float(result['desired_speed'] if original_tracking else preview[0,0])
        old = self.current_t
        if not original_tracking and not (sample is not None and self.static_algorithm in ('dwa','corridor') and self.traj_type in ('椭圆','8字形') and self.get_obstacles()):
            controller.station = controller.project(control.get_state()[3:5], controller.station)
        if original_tracking:
            progress=dict(reference_station_m=controller.reference_station,reference_phase=self.current_t,
                path_reference_speed_mps=controller.reference_speed,path_reference_avoiding=False,
                path_reference_lead_m=controller.reference_station-controller.station,
                requested_speed_limit_mps=effective_speed)
        elif plain_tracking:
            phase=float(nominal_phases[1]);cycle=math.floor(phase/controller.end) if controller.closed else 0
            station=float(cycle*controller.length+np.interp(phase-cycle*controller.end,controller.phases,controller.arc))
            step=station-controller.reference_station
            controller.reference_station=station;controller.reference_speed=step/(self.animation_interval/1000.)
            progress=dict(reference_station_m=station,reference_phase=phase,
                path_reference_speed_mps=controller.reference_speed,path_reference_step_m=step,
                path_reference_avoiding=False)
        else:
            progress = controller.advance_reference(control.get_state(), self.get_obstacles(),
                self.animation_interval/1000., effective_speed)
        self.current_t = progress['reference_phase']
        if not original_tracking:self.t_step = self.current_t-old
        display_point = controller.point(controller.reference_station)
        controller.last.update(progress)
        controller.last.update(committed_source_phase=controller.phase(controller.station),
            committed_source_error_m=float(np.linalg.norm(control.get_state()[3:5]-controller.point(controller.station))),
            raw_projection_station_m=float(controller.station),
            raw_projection_point=list(map(float,controller.point(controller.station))),
            display_transition_ms=self._projection_animation.duration(),
            avoidance_reference_point=None if original_tracking else list(map(float,preview[1,3:5])))
        self.usv_state_updated.emit(str(key), result)
        for data, curves, point in ((self.trajectory_data, self.trajectory_curves, display_point),
                (self.dynamics_trajectory_data, self.dynamics_trajectory_curves, (result['x'], result['y']))):
            if key in data:
                for axis, value in zip(('x','y'), point):
                    data[key][axis].append(float(value))
                    data[key][axis] = data[key][axis][-self.MAX_TRAJECTORY_POINTS:]
                if key in curves and data is not self.trajectory_data:curves[key].setData(data[key]['x'], data[key]['y'])
        for markers in (self.current_point_markers, self.crosshair_markers):
            if key in markers:markers[key].setData([result['x']], [result['y']])
        self._projection_display_history.append(controller.reference_station)
        self._projection_display_history = self._projection_display_history[-self.MAX_TRAJECTORY_POINTS:]
        self._projection_animation.stop()
        self._projection_animation.blockSignals(True)
        self._projection_animation.setStartValue(self._projection_display_station)
        self._projection_animation.setEndValue(float(controller.reference_station))
        self._projection_animation.setCurrentTime(0)
        self._projection_animation.blockSignals(False)
        self._render_path_reference(self._projection_display_station)
        self._projection_animation.start()
        if self.loop_type == 'single' and self.current_t >= controller.end and controller.phase(controller.station) >= controller.end:
            self.stop_drawing()

    def _update_trajevtory_tracking(self):
        """
        更新轨迹跟踪状态
        """
        if self._online_reference_enabled():
            self._update_online_apf_tracking()
            return
        # [启动/平滑 2026-10-27] 本帧统一快照，避免先更新的船影响后更新船的判断。
        if self._simulation_preview_enabled():self._compute_t_step()
        extended=self._tracking_previews() if self._simulation_preview_enabled() else {}
        previews={k:p[:self.usv_manager.get_control_system(k).mpc.N+1] for k,p in extended.items()}
        fleet={}
        for key in self.usv_offsets:
            cs=self.usv_manager.get_control_system(key)
            value=cs.get_state() if self.dynamics_enabled else self.motion_capture.get_usv_state(key)
            if value is None or np.asarray(value).shape!=(6,) or not np.isfinite(value).all():
                raise ValueError(f'{key}缺少有效定位，不能执行船间避碰')
            fleet[key]=np.asarray(value,dtype=float).copy()
        # Contacts are used only for the independent physical sweep guard.
        for key in fleet:
            self.usv_manager.get_control_system(key).traffic_contacts=[
                VesselContact(other,tuple(s[3:5]),tuple(world_velocity(s)),float(s[5]))
                for other,s in fleet.items() if other!=key]
        # 为每个激活的USV更新轨迹
        for usv_id in self.active_usvs:
            # 获取USV相对于领航者的偏移量
            x_bias, y_bias, interval = self.usv_offsets[usv_id]

            # 切换控制：如果启用且达到切换时间，进行平滑过渡  慢慢从旧位置到新位置过渡
            if self.exchange_control_enabled and self.current_t >= self.exchange_time_threshold:
                if usv_id in self.exchange_biases and usv_id in self.exchange_biases_from:
                    from_x, from_y = self.exchange_biases_from[usv_id] #旧位置
                    to_x, to_y = self.exchange_biases[usv_id] #新位置
                    if self.current_t < self.exchange_time_threshold + self.exchange_duration_threshold:
                        # 过渡期间，使用(1-t)线性插值
                        t_factor = (self.current_t - self.exchange_time_threshold) / self.exchange_duration_threshold
                        x_bias = (1 - t_factor) * from_x + t_factor * to_x
                        y_bias = (1 - t_factor) * from_y + t_factor * to_y
                    else:
                        # 过渡结束后，完全使用目标偏置
                        x_bias = to_x
                        y_bias = to_y
            # 计算领航者的当前位置和方向角（不带有任何偏移量）
            leader_x, leader_y = self.calculate_point(self.current_t, x_offset=self.x_offset, y_offset=self.y_offset, interval=interval * np.pi/100)
            leader_angle = self.calculate_leader_direction(self.current_t)
            
            # 计算领航者的下一个参考点位置：增量取 t_step，使其与参考点每步实际推进一致，
            # 这样控制器用 segment_length/delta_t 估算的速度才等于真实参考点推进速度。
            delta_t = self.t_step
            leader_next_x, leader_next_y = self.calculate_point(self.current_t + delta_t, x_offset=self.x_offset, y_offset=self.y_offset, interval=interval * np.pi/100)
            
            # 更新虚拟领航点原点位置
            self.virtual_leader_marker.setData([leader_x], [leader_y])
            
            
            # 将相对偏移量转换为全局坐标系下的偏移量
            # 基于领航者的当前方向角进行旋转变换
            global_x_bias = x_bias * np.cos(leader_angle) - y_bias * np.sin(leader_angle)
            global_y_bias = x_bias * np.sin(leader_angle) + y_bias * np.cos(leader_angle)
            
            # 计算USV的期望位置（领航者位置加上相对偏移量）虚拟领航者编队法的基本几何关系
            x = leader_x + global_x_bias
            y = leader_y + global_y_bias
            
            # 更新轨迹数据
            self.trajectory_data[usv_id]['x'].append(x)
            self.trajectory_data[usv_id]['y'].append(y)
            
            # 限制轨迹数据点数量，防止内存泄漏
            if len(self.trajectory_data[usv_id]['x']) > self.MAX_TRAJECTORY_POINTS:
                self.trajectory_data[usv_id]['x'] = self.trajectory_data[usv_id]['x'][-self.MAX_TRAJECTORY_POINTS:]
                self.trajectory_data[usv_id]['y'] = self.trajectory_data[usv_id]['y'][-self.MAX_TRAJECTORY_POINTS:]
            
            # 更新轨迹曲线
            self.trajectory_curves[usv_id].setData(
                self.trajectory_data[usv_id]['x'], 
                self.trajectory_data[usv_id]['y']
            )
            # 计算USV的参考点（带偏移量），传递给控制函数避免重复计算
            usv_reference_point = (x, y)
            
            # 计算领航者下一个位置的方向角
            leader_next_angle = self.calculate_leader_direction(self.current_t + delta_t)
            
            # 将相对偏移量转换为下一个时间点的全局坐标系下的偏移量
            # 基于领航者下一个位置的方向角进行旋转变换
            next_global_x_bias = x_bias * np.cos(leader_next_angle) - y_bias * np.sin(leader_next_angle)
            next_global_y_bias = x_bias * np.sin(leader_next_angle) + y_bias * np.cos(leader_next_angle)
            
            # 计算USV的下一个期望位置（领航者下一个位置加上相对偏移量）
            next_x = leader_next_x + next_global_x_bias
            next_y = leader_next_y + next_global_y_bias
            usv_next_reference_point = (next_x, next_y)
            
            # [循迹调试 2026-10-27] 预览完整未来弧段，避免追逐快速远去的单点。
            control = self.usv_manager.get_control_system(usv_id)
            control.tracking_reference_preview = None
            # [圆形池壁净空修复 2026-10-31] 原圆顶部几何净空18mm；三船圆形单独留16mm预测净空。
            # 不移动/缩小圆、不改船间距，其他轨迹及实船保持原有约束。
            control.tracking_wall_clearance = (self.CIRCLE_TRACKING_WALL_CLEARANCE if self.dynamics_enabled and self.traj_type=='圆形'
                                                and (len(self.usv_offsets)>=3 or self.single_vessel_mode) else NUMERICAL_CLEARANCE)
            if self._simulation_preview_enabled():
                preview = previews[usv_id]
                control.tracking_reference_preview = preview
                usv_reference_point = tuple(preview[0,3:5])
                usv_next_reference_point = tuple(preview[1,3:5])
            # 使用动力学仿真更新位置，传递预先计算的参考点和下一个参考点
            # 确保USV ID在激活列表中
            if usv_id in self.active_usvs and usv_id in self.usv_offsets:
                if self.dynamics_enabled is False:
                    usv_state = self._legacy_live_state(usv_id)
                    # 直接传递参考点和下一个参考点，避免重复计算
                    result = self._control_with_terminal(usv_id, usv_reference_point, usv_next_reference_point, usv_state, obstacles=self.get_obstacles())
                    if result is None:raise ValueError('实船控制器没有返回有效状态')
                    self._send_legacy_live_command(usv_id, result)
                else:
                    # 直接传递参考点和下一个参考点，避免重复计算
                    result = self._control_with_terminal(usv_id, usv_reference_point, usv_next_reference_point, obstacles=self.get_obstacles())
                    
            # 只有当control_usv返回有效结果时才进行解包
            if result is not None:
                dynamic_x = result['x']
                dynamic_y = result['y']
                                        
                # 发出USV状态更新信号，确保usv_id是字符串类型
                self.usv_state_updated.emit(str(usv_id), result)
                
                # 更新动力学轨迹数据
                if usv_id in self.dynamics_trajectory_data:
                    self.dynamics_trajectory_data[usv_id]['x'].append(dynamic_x)
                    self.dynamics_trajectory_data[usv_id]['y'].append(dynamic_y)
                    
                    # 限制动力学轨迹数据点数量，防止内存泄漏
                    if len(self.dynamics_trajectory_data[usv_id]['x']) > self.MAX_TRAJECTORY_POINTS:
                        self.dynamics_trajectory_data[usv_id]['x'] = self.dynamics_trajectory_data[usv_id]['x'][-self.MAX_TRAJECTORY_POINTS:]
                        self.dynamics_trajectory_data[usv_id]['y'] = self.dynamics_trajectory_data[usv_id]['y'][-self.MAX_TRAJECTORY_POINTS:]
                    
                    # 更新动力学轨迹曲线
                    if usv_id in self.dynamics_trajectory_curves:
                        self.dynamics_trajectory_curves[usv_id].setData(
                            self.dynamics_trajectory_data[usv_id]['x'],
                            self.dynamics_trajectory_data[usv_id]['y']
                        )
                    
                    # 更新当前点标记和十字准线为动力学仿真位置
                    if usv_id in self.current_point_markers:
                        self.current_point_markers[usv_id].setData([dynamic_x], [dynamic_y])
                    if usv_id in self.crosshair_markers:
                        self.crosshair_markers[usv_id].setData([dynamic_x], [dynamic_y])
            
        # Static references keep their existing progress clock.
        self.current_t += self.t_step
        if self.dynamics_enabled and self.traj_type in self.OPEN_TYPES:
            end=self.reference_parameter_end();self.current_t=min(self.current_t,end)
            settled=(self.current_t>=end-1e-6 and all(
                np.linalg.norm(np.asarray(self.usv_manager.get_control_system(k).get_state())[3:5]-self._tracking_point(end,offsets,self.usv_manager.get_control_system(k)))<.03
                and np.linalg.norm(np.asarray(self.usv_manager.get_control_system(k).get_state())[:2])<.03
                and abs(float(self.usv_manager.get_control_system(k).get_state()[2]))<.05
                for k,offsets in self.usv_offsets.items()))
            self._terminal_hold_ticks=self._terminal_hold_ticks+1 if settled else 0
            if self._terminal_hold_ticks>=21:
                self.stop_drawing()
                self.navigation_status.emit(f'{self.traj_type}已到达池内终点并停稳2秒，实验完成')
        
        # 单圈模式下，当达到完整的2π周期时停止
        if self.loop_type == 'single' and self.omega_val != 0 and self.traj_type not in self.OPEN_TYPES:
            # 计算当前累计角度
            current_angle = self.omega_val * self.current_t
            # 当累计角度达到或超过2π时停止
            if current_angle >= 2 * np.pi:
                self.stop_drawing()
    def _archive_stopped_live_run(self):
        """Persist committed real trajectory/return frames before mode replacement."""
        journal=self.static_journal
        scene=journal.scene
        if (not scene or scene.get('simulation') is not False
                or scene.get('tracking_mode') not in ('TTracking','RTracking') or not journal.history
                or journal.status=='running'):return
        key=(scene.get('saved_at',id(scene)),journal.frames,journal.status)
        if getattr(self,'_live_archive_key',None)==key:return
        try:
            folder=Path(getattr(self,'live_archive_directory',Path(__file__).resolve().parent/'artifacts'/'live_runs'))
            folder.mkdir(parents=True,exist_ok=True)
            algorithm=scene.get('algorithm','unknown')
            filename=f'{algorithm}_{scene["tracking_mode"]}_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'
            target=folder/filename
            journal.export(target,self._static_plan_report)
            self._live_archive_key=key
            self._last_live_archive_path=str(target)
            self.navigation_status.emit('实船运行日志已自动保存：'+str(target))
        except OSError as error:
            self.navigation_status.emit('实船运行日志自动保存失败，请手动导出：'+str(error))

    #停止绘画
    def stop_drawing(self):
        if not self.avoidance_enabled:
            return self._plain_stop_drawing()
        if not self.dynamics_enabled:
            self.command_manager.disarm_live()
            if self.static_journal.scene is not None:
                self.static_journal.scene['stop_request']=dict(timestamp=time.time(),pwm=[1500,1500],watchdog_fault=self.command_manager.live_fault)
        online=getattr(self,'_online_local',None)
        if online is not None:online.close()
        if self.static_algorithm=='corridor':self._prepared_tracking_signature=None
        self._projection_animation.stop()
        self.static_journal.finish()
        self._archive_stopped_live_run()
        self.is_drawing = False
        # self.current_paths = {}  # 存储每个USV的路径点
        self.current_waypoint_indices = {}  # 存储每个USV当前目标航迹点索引
        self.animation_timer.stop()
        
        self.trajectory_started.emit("stopped")
    #复位轨迹
    def reset_trajectory(self):
        if not self.avoidance_enabled:
            return self._plain_reset_trajectory()
        if self.is_drawing:
            self.stop_drawing()
        
        self.current_t = 0.0
        self._projection_animation.stop()
        self._projection_display_station = 0.
        self._projection_display_history = [0.]
        
        # 计算参考轨迹的初始位置和方向角
        reference_x, reference_y = self.calculate_point(0)
        reference_angle = self.calculate_leader_direction(0)
        
        # 更新虚拟领航点原点位置
        self.virtual_leader_marker.setData([reference_x], [reference_y])
        
        # 重置所有USV的轨迹数据和标记
        # 使用set交集确保只处理存在于所有必要字典中的USV ID
        usv_ids_to_process = set(self.active_usvs.keys()) & set(self.trajectory_curves.keys()) & set(self.current_point_markers.keys()) & set(self.crosshair_markers.keys())
        
        for usv_id in usv_ids_to_process:
            # 重置轨迹数据
            if usv_id in self.trajectory_data:
                self.trajectory_data[usv_id] = {'x': [], 'y': []}
            
            # 清除轨迹曲线
            if usv_id in self.trajectory_curves:
                self.trajectory_curves[usv_id].setData([], [])
            
            # 计算初始位置
            if usv_id in self.usv_offsets:
                x_bias, y_bias, interval = self.usv_offsets[usv_id]
                
                # 将相对偏移量转换为全局坐标系下的偏移量
                # 基于参考轨迹的初始方向角进行旋转变换
                global_x_bias = x_bias * np.cos(reference_angle) - y_bias * np.sin(reference_angle)
                global_y_bias = x_bias * np.sin(reference_angle) + y_bias * np.cos(reference_angle)
                
                # 计算当前时间点的轨迹坐标（应用轨迹整体偏移量和转换后的全局偏移量）
                x, y = self.calculate_point(0, x_offset=self.x_offset + global_x_bias, y_offset=self.y_offset + global_y_bias, interval=interval * np.pi/100)
                
                # 更新标记
                if usv_id in self.current_point_markers:
                    self.current_point_markers[usv_id].setData([x], [y])
                if usv_id in self.crosshair_markers:
                    self.crosshair_markers[usv_id].setData([x], [y])
                
                # 重置动力学轨迹数据和曲线
                if usv_id in self.dynamics_trajectory_data:
                    self.dynamics_trajectory_data[usv_id] = {'x': [], 'y': []}
                
                # 清除动力学轨迹曲线（只有当曲线存在时才操作）
                if usv_id in self.dynamics_trajectory_curves:
                    self.dynamics_trajectory_curves[usv_id].setData([], [])
                
                # 重置USV控制系统
                self.usv_manager.reset_control_system(usv_id, [0.0, 0.0, 0.0, x, y, reference_angle])
    #清除轨迹
    def clear_trajectory(self):
        """
        只清除当前绘图内容，不参与船舶实验
        """
        # 清除所有USV的轨迹数据和曲线，但不停止绘制，不重置USV控制系统
        # 使用set交集确保只处理存在于所有字典中的USV ID
        usv_ids_to_process = set(self.active_usvs.keys()) & set(self.trajectory_curves.keys())
        
        for usv_id in usv_ids_to_process:
            # 清除轨迹数据
            if usv_id in self.trajectory_data:
                self.trajectory_data[usv_id] = {'x': [], 'y': []}
            
            # 清除轨迹曲线
            if usv_id in self.trajectory_curves:
                self.trajectory_curves[usv_id].setData([], [])
            
            # 清除动力学轨迹数据和曲线
            if usv_id in self.dynamics_trajectory_data:
                self.dynamics_trajectory_data[usv_id] = {'x': [], 'y': []}
            if usv_id in self.dynamics_trajectory_curves:
                self.dynamics_trajectory_curves[usv_id].setData([], [])
        
        # 保持当前时间和位置不变
        
        self.trajectory_reset.emit("reset")
    #设置轨迹周期类型 单圈/多圈
    def set_loop_type(self, loop_type):
        """设置轨迹周期类型并更新轨迹"""
        self.loop_type = loop_type
        self.draw_static_trajectory()
    #更新激活的船队以及船队偏置        
    def set_usvs(self, usvs_config):
        if not self.avoidance_enabled:
            return self._plain_set_usvs(usvs_config)
        """
        设置激活的USV及其偏移量
        参数:
            usvs_config: 字典，键为USV ID（如'USV1'），值为(x_bias, y_bias, interval)
        """
        if self.single_vessel_mode:
            if len(usvs_config)>1:raise ValueError('单船对比只能选择一条船，不能启用编队')
            usvs_config={k:(0.,0.,0.) for k in usvs_config}
        if self.is_drawing and dict(usvs_config)!=self.usv_offsets:self.stop_drawing()
        # 保存旧的USV配置用于比较
        old_active_usvs = set(self.active_usvs.keys())
        
        # 清除旧的USV配置
        self.active_usvs.clear()
        self.usv_offsets.clear()
        
        # 设置新的USV配置
        for usv_id, (x_bias, y_bias, interval) in usvs_config.items():
            self.active_usvs[usv_id] = True
            self.usv_offsets[usv_id] = (x_bias, y_bias, interval)
        
        # 新的USV配置
        new_active_usvs = set(self.active_usvs.keys())
        
        # 计算需要添加和移除的USV
        usvs_to_add = new_active_usvs - old_active_usvs
        usvs_to_remove = old_active_usvs - new_active_usvs
        
        # 如果正在绘制，只更新必要的部分而不重置整个轨迹
        if self.is_drawing:
            # 处理需要移除的USV
            for usv_id in usvs_to_remove:
                # 从轨迹数据中移除
                if usv_id in self.trajectory_data:
                    del self.trajectory_data[usv_id]
                # 从轨迹曲线中移除
                if usv_id in self.trajectory_curves:
                    self.plot_widget.removeItem(self.trajectory_curves[usv_id])
                    del self.trajectory_curves[usv_id]
                # 从标记中移除
                if usv_id in self.current_point_markers:
                    self.plot_widget.removeItem(self.current_point_markers[usv_id])
                    del self.current_point_markers[usv_id]
                if usv_id in self.crosshair_markers:
                    self.plot_widget.removeItem(self.crosshair_markers[usv_id])
                    del self.crosshair_markers[usv_id]
                # 处理动力学相关数据                
                if usv_id in self.dynamics_trajectory_data:
                    del self.dynamics_trajectory_data[usv_id]
                if usv_id in self.dynamics_trajectory_curves:
                    self.plot_widget.removeItem(self.dynamics_trajectory_curves[usv_id])
                    del self.dynamics_trajectory_curves[usv_id]
            
            # 处理需要添加的USV
            if usvs_to_add:
                # 计算当前参考轨迹的方向角
                reference_angle = self.calculate_leader_direction(self.current_t)
                
                # 为新添加的USV创建轨迹曲线和标记
                for usv_id in usvs_to_add:
                    color_rgb = self.usv_colors.get(usv_id, (128, 128, 128))
                    
                    # 创建轨迹曲线
                    self.trajectory_curves[usv_id] = self.plot_widget.plot(
                        pen=pg.mkPen(color_rgb, width=2)
                    )
                    
                    # 创建当前点标记
                    self.current_point_markers[usv_id] = self.plot_widget.scatterPlot(
                        [0], [0], size=5, brush=pg.mkBrush(color_rgb), symbol='o'
                    )
                    
                    # 创建十字准线标记
                    self.crosshair_markers[usv_id] = self.plot_widget.scatterPlot(
                        [0], [0], size=15, symbol='+', brush=pg.mkBrush(color_rgb)
                    )
                    
                    # 初始化轨迹数据
                    self.trajectory_data[usv_id] = {'x': [], 'y': []}
                    
                    # 计算当前时间点的轨迹坐标
                    x_bias, y_bias, interval = self.usv_offsets[usv_id]
                    global_x_bias = x_bias * np.cos(reference_angle) - y_bias * np.sin(reference_angle)
                    global_y_bias = x_bias * np.sin(reference_angle) + y_bias * np.cos(reference_angle)
                    x, y = self.calculate_point(self.current_t, x_offset=self.x_offset + global_x_bias, y_offset=self.y_offset + global_y_bias, interval=interval * np.pi/100)
                    
                    # 更新标记位置
                    self.current_point_markers[usv_id].setData([x], [y])
                    self.crosshair_markers[usv_id].setData([x], [y])
                    
                    # 初始化动力学轨迹数据和曲线
                    self.dynamics_trajectory_data[usv_id] = {'x': [], 'y': []}
                    self.dynamics_trajectory_curves[usv_id] = self.plot_widget.plot(
                        pen=pg.mkPen(color_rgb, style=Qt.DashLine, width=2)
                    )
                    
                    # 重置USV控制系统，设置正确的初始状态
                    if self.usv_manager is not None:
                        initial_state = [0.0, 0.0, 0.0, x, y, reference_angle]
                        self.usv_manager.reset_control_system(usv_id, initial_state)
        else:
            # 如果没有在绘制，正常设置USV配置
            self.setup_usv_trajectory_curves()
            # 立即更新所有标记到正确的初始位置
            if self.active_usvs:
                # 计算参考轨迹的初始方向角
                reference_angle = self.calculate_leader_direction(0)
                
                # 计算参考轨迹的初始位置并更新虚拟领航点原点
                reference_x, reference_y = self.calculate_point(0)
                self.virtual_leader_marker.setData([reference_x], [reference_y])
                
                # 更新所有USV的标记位置
                for usv_id in self.active_usvs:
                    x_bias, y_bias, interval = self.usv_offsets[usv_id]
                    
                    # 将相对偏移量转换为全局坐标系下的偏移量
                    global_x_bias = x_bias * np.cos(reference_angle) - y_bias * np.sin(reference_angle)
                    global_y_bias = x_bias * np.sin(reference_angle) + y_bias * np.cos(reference_angle)
                    
                    # 计算当前时间点的轨迹坐标
                    x, y = self.calculate_point(0, x_offset=self.x_offset + global_x_bias, y_offset=self.y_offset + global_y_bias, interval=interval * np.pi/100)
                    
                    # 更新标记
                    self.current_point_markers[usv_id].setData([x], [y])
                    self.crosshair_markers[usv_id].setData([x], [y])
    
    #下发队形切换参数
    def set_exchange_control_params(self, exchange_enabled, exchange_time, exchange_biases, exchange_duration=0, exchange_biases_from=None):
        """
        设置切换控制参数

        参数:
            exchange_enabled: 是否启用切换控制
            exchange_time: 切换时间（实时秒）
            exchange_biases: 字典，键为USV ID（如'USV1'），值为(x_bias, y_bias)
            exchange_duration: 过渡持续时间（实时秒），从exchange_time起经过此时间后完全采用目标偏置
            exchange_biases_from: 字典，键为USV ID，值为原始(x_bias, y_bias)（过渡起始值）
        """
        self.exchange_control_enabled = exchange_enabled and not self.single_vessel_mode
        self.exchange_time = exchange_time
        # 将实时秒转换为current_t单位
        # current_t每帧增加t_step，帧间隔为animation_interval毫秒
        # 所以current_t速率 = t_step / (animation_interval/1000) 单位/秒
        self.exchange_time_threshold = exchange_time * (1000.0 / self.animation_interval) * self.t_step
        self.exchange_biases = exchange_biases
        self.exchange_duration = exchange_duration
        self.exchange_duration_threshold = exchange_duration * (1000.0 / self.animation_interval) * self.t_step
        self.exchange_biases_from = exchange_biases_from if exchange_biases_from else {}
    #设置制导率
    def set_guidance_law(self, guidance_law):
        """
        设置所有USV的制导率
        
        参数:
            guidance_law: 制导率名称，可选值: 'LOS', 'PP'
        """
        if self.usv_manager is not None:
            for usv_id in self.usv_manager.get_registered_usvs():
                self.usv_manager.set_guidance_law(usv_id, guidance_law)
    #设置控制率
    def set_control_law(self, control_law):
        """
        设置所有USV的控制率
        
        参数:
            control_law: 控制率名称，可选值: 'PID', 'NMPC'
        """
        if self.usv_manager is not None:
            for usv_id in self.usv_manager.get_registered_usvs():
                self.usv_manager.set_control_law(usv_id, control_law)
        self._terminal_selected_control = control_law
        self._apply_soft_terminal_controls()
    #实物船/动力学仿真开关
    def enable_dynamics(self, enabled):
        if not self.avoidance_enabled:
            return self._plain_enable_dynamics(enabled)
        """
        启用或禁用动力学仿真
        
        参数:
            enabled: 是否启用动力学仿真
        """
        self.dynamics_enabled = enabled
        if enabled:
            # 确保USV已经注册到USVManager
            if self.usv_manager is not None:
                for usv_id in self.active_usvs:
                    # 如果USV还没有注册，就自动注册它
                    if (not self.usv_manager.is_usv_connected(usv_id)
                            or self.usv_manager.get_control_system(usv_id) is None):
                        # 使用默认IP和端口注册USV（仿真模式）
                        if not self.usv_manager.register_usv(usv_id, "127.0.0.1", 7020):
                            raise RuntimeError(f'{usv_id}控制器创建失败：{self.usv_manager.last_registration_error}')
                
        # 初始化动力学轨迹曲线
        self.setup_dynamics_trajectory_curves()
        # 重新应用所有UI参数到控制器算法
        if self.usv_manager is not None:
            # 获取主窗口实例，以便访问UI参数
            app = QApplication.instance()
            main_window = None
            for widget in app.topLevelWidgets():
                if hasattr(widget, 'ui') and hasattr(widget, 'usv_manager'):
                    main_window = widget
                    break
            
            if main_window is not None:
                # 重新加载所有USV的控制参数
                for usv_index in range(1, 6):
                    usv_id = f'USV{usv_index}'
                    if usv_id in self.active_usvs and hasattr(main_window, 'load_control_params'):
                        # 使用MainWindow的公共方法加载所有参数
                        main_window.load_control_params(usv_index)
    #重建参考轨迹图形 图形初始化
    def setup_usv_trajectory_curves(self):
        """为激活的USV创建轨迹曲线和标记"""
        # 清除旧的轨迹曲线和标记
        for curve in self.trajectory_curves.values():
            self.plot_widget.removeItem(curve)
        for marker in self.current_point_markers.values():
            self.plot_widget.removeItem(marker)
        for marker in self.crosshair_markers.values():
            self.plot_widget.removeItem(marker)
        
        self.trajectory_curves.clear()
        self.current_point_markers.clear()
        self.crosshair_markers.clear()
        self.trajectory_data.clear()
        
        # 为每个激活的USV创建轨迹曲线和标记
        for usv_id in self.active_usvs:
            # 获取USV颜色
            color_rgb = self.usv_colors.get(usv_id, (128, 128, 128))
            
            # 创建轨迹曲线
            self.trajectory_curves[usv_id] = self.plot_widget.plot(
                pen=pg.mkPen(color_rgb, width=2)
            )
            
            # 创建当前点标记
            self.current_point_markers[usv_id] = self.plot_widget.scatterPlot(
                [0], [0], size=5, brush=pg.mkBrush(color_rgb), symbol='o'
            )
            
            # 创建十字准线标记
            self.crosshair_markers[usv_id] = self.plot_widget.scatterPlot(
                [0], [0], size=15, symbol='+', brush=pg.mkBrush(color_rgb)
            )
            
            # 初始化轨迹数据
            self.trajectory_data[usv_id] = {'x': [], 'y': []}
    #重建虚线并重置控制器初态
    def setup_dynamics_trajectory_curves(self):
        """
        为激活的USV创建动力学仿真轨迹曲线
        """
        # 清除旧的动力学轨迹曲线
        for curve in self.dynamics_trajectory_curves.values():
            self.plot_widget.removeItem(curve)
        
        self.dynamics_trajectory_curves.clear()
        self.dynamics_trajectory_data.clear()
        
        # 计算参考轨迹的初始方向角
        reference_angle = self.calculate_leader_direction(0)
        
        # 为每个激活的USV创建动力学轨迹曲线
        for usv_id in self.active_usvs:
            # 获取USV颜色（使用半透明效果区分）
            color_rgb = self.usv_colors.get(usv_id, (128, 128, 128))
            
            # 创建动力学轨迹曲线（使用虚线样式区分）
            self.dynamics_trajectory_curves[usv_id] = self.plot_widget.plot(
                pen=pg.mkPen(color_rgb, style=Qt.DashLine, width=2)
            )
            
            # 初始化动力学轨迹数据
            self.dynamics_trajectory_data[usv_id] = {'x': [], 'y': []}
            
            # 计算USV的初始位置，考虑偏移量
            x_bias, y_bias, interval = self.usv_offsets[usv_id]
            
            # 将相对偏移量转换为全局坐标系下的偏移量
            global_x_bias = x_bias * np.cos(reference_angle) - y_bias * np.sin(reference_angle)
            global_y_bias = x_bias * np.sin(reference_angle) + y_bias * np.cos(reference_angle)
            
            # 计算初始位置
            x, y = self.calculate_point(0, x_offset=self.x_offset + global_x_bias, y_offset=self.y_offset + global_y_bias, interval=interval * np.pi/100)
            
            # 重置USV控制系统，设置正确的初始状态
            if self.usv_manager is not None:
                initial_state = [0.0, 0.0, 0.0, x, y, reference_angle]
                self.usv_manager.reset_control_system(usv_id, initial_state)
    #查询最新参考位置
    def get_current_position(self, usv_id=None):
        """获取当前位置
        
        参数:
            usv_id: USV ID，如果为None，则返回第一个激活的USV的位置
        """
        if not self.trajectory_data:
            return (0, 0)
        
        if usv_id is None:
            usv_id = next(iter(self.trajectory_data.keys()), None)
            if usv_id is None:
                return (0, 0)
        
        data = self.trajectory_data.get(usv_id, {'x': [], 'y': []})
        if data['x']:
            return (data['x'][-1], data['y'][-1])
        return (0, 0)
    #查询历史轨迹数据
    def get_trajectory_data(self, usv_id=None):
        """获取轨迹数据
        
        参数:
            usv_id: USV ID，如果为None，则返回所有USV的轨迹数据
        """
        if usv_id is None:
            return self.trajectory_data.copy()
        return self.trajectory_data.get(usv_id, {'x': [], 'y': []}).copy()
    #追加一个真实船位点并刷新画面，记录外部上报的实船实测位置
    def update_real_trajectory(self, usv_id, x, y):
        if usv_id not in self.real_trajectory_data:
            self.real_trajectory_data[usv_id] = {'x': [], 'y': []}
            color_rgb = self.usv_colors.get(usv_id, (128, 128, 128))
            color_name = '#%02x%02x%02x' % color_rgb
            self.real_trajectory_curves[usv_id] = self.plot_widget.plot(
                pen=pg.mkPen(color_name, width=2)
            )
            self.usv_markers[usv_id] = self.plot_widget.scatterPlot(
                [x], [y], size=20, brush=pg.mkBrush(color_name), symbol='t'
            )
        
        data = self.real_trajectory_data[usv_id]
        data['x'].append(x)
        data['y'].append(y)
        
        if len(data['x']) > self.MAX_TRAJECTORY_POINTS:
            data['x'] = data['x'][-self.MAX_TRAJECTORY_POINTS:]
            data['y'] = data['y'][-self.MAX_TRAJECTORY_POINTS:]
        
        self.real_trajectory_curves[usv_id].setData(data['x'], data['y'])
        self.usv_markers[usv_id].setData([x], [y])
    #查询某船真实历史轨迹
    def get_real_trajectory(self, usv_id):
        return self.real_trajectory_data.get(usv_id)
    #清空所有历史真实轨迹
    def clear_real_trajectories(self):
        for curve in self.real_trajectory_curves.values():
            curve.setData([], [])
        for marker in self.usv_markers.values():
            marker.setData([0], [0])
        self.real_trajectory_data = {}
        self.current_paths = {}
    #清空所有历史动力学轨迹 虚线轨迹
    def clear_dynamics_trajectories(self):
        """
        清除所有动力学轨迹曲线和数据
        """
        for curve in self.dynamics_trajectory_curves.values():
            curve.setData([], [])
        self.dynamics_trajectory_curves.clear()
        self.dynamics_trajectory_data.clear()
    #覆盖规划模式下的鼠标/键盘拦截
    def eventFilter(self, source, event):
        """
        事件过滤器，用于捕获鼠标事件
        """
        # ==================== [旧代码-已注释停用] 原 eventFilter 仅支持覆盖规划模式 ====================
        # if source == self.plot_widget.viewport() and self.coverage_mode:
        #     if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
        #         # 鼠标左键点击，添加顶点
        #         pos = event.pos()
        #         view_pos = self.plot_widget.plotItem.vb.mapSceneToView(pos)
        #         x, y = view_pos.x(), view_pos.y()
        #         self.temp_coverage_points.append((x, y))
        #         self.draw_coverage_area()
        #         return True
        #     elif event.type() == QEvent.MouseButtonPress and event.button() == Qt.RightButton:
        #         # 鼠标右键点击结束绘制，计算覆盖路径
        #         if len(self.temp_coverage_points) >= 3:
        #             self.coverage_area = self.temp_coverage_points.copy()
        #             self.temp_coverage_points = []
        #             self.generate_coverage_path()
        #             self.draw_coverage_path()
        #         return True
        #     elif event.type() == QEvent.KeyPress:
        #         if event.key() == Qt.Key_Escape:
        #             # 取消绘制
        #             self.temp_coverage_points = []
        #             self.draw_coverage_area()
        #             return True
        # return super().eventFilter(source, event)
        # ==================== 外层先判视口，内部区分打点航点/覆盖规划两种模式 ====================
        if source == self.plot_widget.viewport():
            # Windows可能在释放后才派发菜单，命中项已删除时也须消费该事件。
            if event.type() == QEvent.MouseButtonPress:
                self._obstacle_context_pos = None
            if event.type() == QEvent.ContextMenu and self._obstacle_context_pos == event.pos():
                self._obstacle_context_pos = None
                return True
            # 消费删除点击的释放/菜单事件，避免弹出ViewBox菜单或触发缩放。
            if self._obstacle_right_click:
                if event.type() == QEvent.ContextMenu:
                    return True
                if event.type() == QEvent.MouseButtonRelease and event.button() == Qt.RightButton:
                    self._obstacle_right_click = False
                    return True
            if (not self.waypoint_edit_mode and not self.coverage_mode
                    and (event.type() == QEvent.ContextMenu or
                         (event.type() == QEvent.MouseButtonPress and event.button() == Qt.RightButton))):
                scene_pos = self.plot_widget.mapToScene(event.pos())
                vb = self.plot_widget.plotItem.vb
                if vb.sceneBoundingRect().contains(scene_pos):
                    point = vb.mapSceneToView(scene_pos)
                    tolerance = 5 * min(abs(v) for v in vb.viewPixelSize())
                    hit = next((key for key, obs in reversed(list(self.obstacles.items()))
                                if obs.distance_to_point((point.x(), point.y())) <= tolerance), None)
                    dynamic_hit = next((c.obs_id for c in reversed(self.dynamic_contacts)
                        if np.linalg.norm(c.position_at(self.dynamic_elapsed_s)-
                                          np.array([point.x(),point.y()])) <= c.radius+tolerance),None)
                    if hit is not None or dynamic_hit is not None or self.obstacle_placement_mode:
                        if event.type() == QEvent.ContextMenu:
                            return True
                        self._obstacle_right_click = True
                        self._obstacle_context_pos = event.pos()
                        if hit is not None:
                            self.remove_obstacle(hit)
                        elif dynamic_hit is not None:
                            self.remove_dynamic_obstacle(dynamic_hit)
                        return True
            # 打点航点采集模式（WTracking）：左键添加航点，右键确认生成航线，Esc取消当次采集
            if self.waypoint_edit_mode:
                if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                    # 鼠标左键点击，添加一个航点
                    pos = event.pos()
                    view_pos = self.plot_widget.plotItem.vb.mapSceneToView(pos)
                    self.temp_waypoints.append((view_pos.x(), view_pos.y()))
                    self._draw_manual_waypoint_items(self.temp_waypoints)
                    return True
                elif event.type() == QEvent.MouseButtonPress and event.button() == Qt.RightButton:
                    # 鼠标右键点击结束打点，至少2个点才能构成航线
                    if len(self.temp_waypoints) >= 2:
                        self._confirm_manual_waypoints()
                    return True
                elif event.type() == QEvent.KeyPress and event.key() == Qt.Key_Escape:
                    # 取消本次打点，恢复显示已确认的航线（若有）
                    self.temp_waypoints = []
                    self._draw_manual_waypoint_items(self.manual_waypoint_path)
                    return True
            # 覆盖路径规划模式（逻辑与旧代码一致，仅因外层条件拆分而整体内移一层）
            elif self.coverage_mode:
                if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                    # 鼠标左键点击，添加顶点
                    pos = event.pos()
                    view_pos = self.plot_widget.plotItem.vb.mapSceneToView(pos)
                    x, y = view_pos.x(), view_pos.y()
                    self.temp_coverage_points.append((x, y))
                    self.draw_coverage_area()
                    return True
                elif event.type() == QEvent.MouseButtonPress and event.button() == Qt.RightButton:
                    # 鼠标右键点击结束绘制，计算覆盖路径
                    if len(self.temp_coverage_points) >= 3:
                        self.coverage_area = self.temp_coverage_points.copy()
                        self.temp_coverage_points = []
                        self.generate_coverage_path()
                        self.draw_coverage_path()
                    return True
                elif event.type() == QEvent.KeyPress:
                    if event.key() == Qt.Key_Escape:
                        # 取消绘制
                        self.temp_coverage_points = []
                        self.draw_coverage_area()
                        return True
            # 障碍物放置模式：左键点击画布发射位置信号，Esc退出放置模式
            elif self.obstacle_placement_mode:
                if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                    self._place_obstacle_at_scene(self.plot_widget.mapToScene(event.pos()))
                    return True
                elif event.type() == QEvent.KeyPress and event.key() == Qt.Key_Escape:
                    # 退出障碍物放置模式
                    self.set_obstacle_placement_mode(False)
                    return True
        return super().eventFilter(source, event)

    def _on_plot_scene_clicked(self,event):
        if self.obstacle_placement_mode and event.button()==Qt.LeftButton:
            self._place_obstacle_at_scene(event.scenePos())

    def _place_obstacle_at_scene(self,scene_pos):
        if self.is_drawing:return
        view_pos=self.plot_widget.plotItem.vb.mapSceneToView(scene_pos)
        x,y=float(view_pos.x()),float(view_pos.y())
        if not np.isfinite((x,y)).all():return
        # Do not rely on sceneBoundingRect: its cached geometry can lag after resize.
        xmin,xmax,ymin,ymax=self.POOL_BOUNDS
        if not xmin<=x<=xmax or not ymin<=y<=ymax:
            self.navigation_status.emit('请在蓝色水池边界内点击放置障碍物')
            return
        previous=getattr(self,'_last_obstacle_click',None)
        now=time.monotonic()
        if previous is not None and now-previous[0]<.08 and np.linalg.norm(np.array([x,y])-previous[1])<.01:
            return
        self._last_obstacle_click=(now,np.array([x,y]))
        self.obstacle_position_selected.emit(x,y)
    #启动覆盖路径规划模式
    def start_coverage_planning(self, spacing=0.5, angle=0, speed=0.2):
        """
        开始覆盖路径规划
        """
        self.set_obstacle_placement_mode(False)  # 与障碍物放置模式互斥
        self.coverage_mode = True
        self.waypoint_edit_mode = False  # 与打点航点采集模式互斥
        self.temp_coverage_points = []
        self.coverage_area = []
        self.coverage_path = []
        self.coverage_waypoints = []
        self.dense_coverage_markers = {}
        self.coverage_spacing = spacing
        self.coverage_angle = angle
        self.coverage_speed = speed
        self.clear_coverage_display()
    #停止覆盖路径规划
    def stop_coverage_planning(self):
        """
        停止覆盖路径规划
        """
        self.coverage_mode = False

    # ===== 打点航点（WTracking）模式 =====
    def start_waypoint_picking(self):
        """
        进入打点航点采集模式：清除旧航线，开始接收鼠标左键打点
        """
        self.set_obstacle_placement_mode(False)  # 与障碍物放置模式互斥
        self.waypoint_edit_mode = True
        self.coverage_mode = False  # 与覆盖规划模式互斥
        self.temp_waypoints = []
        self.manual_waypoint_path = []
        self._remove_manual_waypoint_items()
    #确认打点航线 右键确认
    def _confirm_manual_waypoints(self):
        """右键确认：保存打点航线、下发给所有激活USV，并退出采集模式"""
        self.manual_waypoint_path = self.temp_waypoints.copy()
        self.temp_waypoints = []
        self.waypoint_edit_mode = False
        # 将手动航线下发给所有激活USV（set_path内部会按0.2m/s、0.1s插值稠密化）
        for usv_id in self.active_usvs:
            self.set_path(usv_id, self.manual_waypoint_path)
        self._draw_manual_waypoint_items(self.manual_waypoint_path)
    #清除打点航线  ESC键清除
    def clear_manual_waypoints(self):
        """清除打点航线（图元、数据和已下发路径），并退出采集模式"""
        self.waypoint_edit_mode = False
        self.temp_waypoints = []
        self.manual_waypoint_path = []
        self._remove_manual_waypoint_items()
        self.current_paths.clear()
        self.current_waypoint_indices.clear()
    #移除手动航线曲线和航点标记
    def _remove_manual_waypoint_items(self):
        """从画布移除手动航线曲线和航点标记"""
        if self.manual_waypoint_curve is not None:
            self.plot_widget.removeItem(self.manual_waypoint_curve)
            self.manual_waypoint_curve = None
        if self.manual_waypoint_markers is not None:
            self.plot_widget.removeItem(self.manual_waypoint_markers)
            self.manual_waypoint_markers = None
    #重绘手动航线：洋红色折线 + 航点圆点
    def _draw_manual_waypoint_items(self, points):
        """重绘手动航线：洋红色折线 + 航点圆点"""
        self._remove_manual_waypoint_items()
        if not points:
            return
        x, y = zip(*points)
        self.manual_waypoint_curve = self.plot_widget.plot(
            list(x), list(y), pen=pg.mkPen('magenta', width=2)
        )
        self.manual_waypoint_markers = pg.ScatterPlotItem(
            x=list(x), y=list(y), size=8, symbol='o',
            brush=pg.mkBrush('magenta'), pen=pg.mkPen('black', width=1)
        )
        self.plot_widget.addItem(self.manual_waypoint_markers)

    # ===== 障碍物（避障）模式 =====
    def set_obstacle_placement_mode(self, enabled):
        """开关画布放置障碍物模式（与打点航点/覆盖规划模式互斥）。"""
        if enabled and self.is_drawing:
            return
        if enabled:
            self.waypoint_edit_mode = False
            self.coverage_mode = False
        if self.obstacle_placement_mode == enabled:
            return
        self.obstacle_placement_mode = enabled
        if enabled:
            self.plot_widget.viewport().setFocus()
            self.plot_widget.viewport().setCursor(Qt.CrossCursor)
        else:
            self.plot_widget.viewport().unsetCursor()
        self.obstacle_placement_mode_changed.emit(enabled)

    def add_obstacle(self, shape, x, y, radius=None, width=None, height=None):
        """添加障碍物并绘制，返回 obs_id。shape: 'circle' 或 'rectangle'。"""
        if self.is_drawing:
            return None
        self._obstacle_seq += 1
        obs_id = f"obs{self._obstacle_seq}"
        while obs_id in self.obstacles:
            self._obstacle_seq+=1;obs_id=f'obs{self._obstacle_seq}'
        if shape == 'circle':
            obs = CircleObstacle(obs_id, radius=radius if radius else 0.15, position=(x, y))
        else:
            obs = RectangleObstacle(obs_id, width=width if width else 0.15,
                                    height=height if height else 0.15, angle=0.0, position=(x, y))
        self.obstacles[obs_id] = obs
        self._draw_obstacle_item(obs_id, obs)
        self._obstacle_layout_changed()
        return obs_id

    def set_mocap_obstacle(self, obs_id, sample, physical_radius=.046, position_tolerance=.01):
        """Freeze fixed-bottle center for planning; enclose allowed XY jitter."""
        if self.is_drawing:raise ValueError('实验中不能重新绑定动捕障碍')
        if obs_id in self.obstacles and not hasattr(self.obstacles[obs_id],'mocap_source'):
            raise ValueError(f'{obs_id}已被手动障碍占用，请先删除同名手动障碍')
        xyz=np.asarray(sample['position'],dtype=float)
        if xyz.shape!=(3,) or not np.isfinite(np.r_[xyz,physical_radius,position_tolerance]).all() or physical_radius<=0 or position_tolerance<=0:
            raise ValueError('动捕障碍尺寸或坐标无效')
        xmin,xmax,ymin,ymax=POOL_BOUNDS;radius=physical_radius+position_tolerance
        if not xmin+radius<=xyz[0]<=xmax-radius or not ymin+radius<=xyz[1]<=ymax-radius:
            raise ValueError('动捕障碍不在当前水池范围内')
        obstacle=CircleObstacle(obs_id,radius=radius,position=tuple(xyz[:2]))
        obstacle.mocap_source=dict(body_id=sample['body_id'],physical_radius_m=physical_radius,
            position_tolerance_m=position_tolerance,measurement_time_s=sample['timestamp'],
            marker_position_m=xyz.tolist(),center_convention='upright bottle; marker centered on cap')
        self.obstacles[obs_id]=obstacle
        old=self.obstacle_plot_items.pop(obs_id,None)
        if old is not None:self.plot_widget.removeItem(old)
        self._draw_obstacle_item(obs_id,obstacle)
        self.obstacle_plot_items[obs_id].setToolTip(f'{obs_id} / Body_{sample["body_id"]}；物理半径{physical_radius:.3f}m；定位包络{position_tolerance:.3f}m')
        self._obstacle_layout_changed()
        return obstacle

    def get_obstacle_count(self):
        return len(self.obstacles)+len(self.dynamic_contacts)

    def get_obstacles(self):
        """返回当前障碍物对象列表（供控制循环传给USVController避障）。"""
        return list(self.obstacles.values())

    def configure_dynamic_obstacles(self, contacts=None, count=0, seed=0,
                                    radius=.06, speed_range=(.04,.12)):
        """Set simulation contacts before starting; static obstacle list is untouched."""
        if self.is_drawing:raise ValueError('请先停止实验再更改动态场景')
        from Avoidance import MovingContact, random_contacts
        self.dynamic_contacts=(list(contacts) if contacts is not None else
            random_contacts(count,seed,radius,speed_range))
        if not all(isinstance(c,MovingContact) for c in self.dynamic_contacts):
            raise TypeError('动态障碍必须为MovingContact')
        self.dynamic_elapsed_s=0.
        self._refresh_dynamic_obstacle_plot()

    def add_dynamic_obstacle(self,x,y,radius=.06):
        """Manual center and radius; random constant velocity and heading per click."""
        if self.is_drawing:raise ValueError('运行中不可放置动态障碍')
        from Avoidance import MovingContact
        if not np.isfinite([x,y,radius]).all() or radius<=0:
            raise ValueError('动态圆的位置或半径无效')
        xmin,xmax,ymin,ymax=self.POOL_BOUNDS
        if not (xmin+radius<=x<=xmax-radius and ymin+radius<=y<=ymax-radius):
            raise ValueError('动态圆必须完整放在水池范围内')
        for key in self.usv_offsets:
            state=np.asarray(self.usv_manager.get_control_system(key).get_state())
            if state.shape==(6,) and np.isfinite(state[3:5]).all():
                if np.linalg.norm(state[3:5]-np.array([x,y]))<HULL_RADIUS+radius+.15:
                    raise ValueError('动态圆离无人艇初始位置太近，请放远一些以留出避障反应距离')
        obs_id=f'moving{len(self.dynamic_contacts)+1}'
        while any(c.obs_id==obs_id for c in self.dynamic_contacts):
            obs_id=f'moving{int(obs_id[6:])+1}'
        contact=MovingContact(obs_id,(float(x),float(y)),float(radius),
            float(self._dynamic_rng.uniform(.04,.12)),
            float(self._dynamic_rng.uniform(-np.pi,np.pi)))
        self.dynamic_contacts.append(contact)
        self.dynamic_elapsed_s=0.
        self._refresh_dynamic_obstacle_plot()
        self.obstacles_changed.emit(self.get_obstacle_count())
        return contact

    def remove_dynamic_obstacle(self,obs_id):
        if self.is_drawing:return False
        old=len(self.dynamic_contacts)
        self.dynamic_contacts=[c for c in self.dynamic_contacts if c.obs_id!=obs_id]
        self._refresh_dynamic_obstacle_plot()
        self.obstacles_changed.emit(self.get_obstacle_count())
        return len(self.dynamic_contacts)<old

    def set_dynamic_avoidance(self, enabled):
        if self.is_drawing:raise ValueError('请先停止实验再切换动态避障')
        self.dynamic_avoidance_enabled=bool(enabled)
        self.dynamic_elapsed_s=0.
        self._refresh_dynamic_obstacle_plot()

    def _refresh_dynamic_obstacle_plot(self):
        if not hasattr(self,'plot_widget'):return
        active={c.obs_id for c in self.dynamic_contacts} if self.dynamic_avoidance_enabled else set()
        for key in set(self.dynamic_plot_items)-active:
            for item in self.dynamic_plot_items.pop(key):self.plot_widget.removeItem(item)
        theta=np.linspace(0.,2*np.pi,49)
        for contact in self.dynamic_contacts if self.dynamic_avoidance_enabled else ():
            if contact.obs_id not in self.dynamic_plot_items:
                self.dynamic_plot_items[contact.obs_id]=(
                    self.plot_widget.plot(pen=pg.mkPen((180,0,180),width=2)),
                    self.plot_widget.plot(pen=pg.mkPen((180,0,180),width=2)))
            x,y=contact.position_at(self.dynamic_elapsed_s)
            circle,direction=self.dynamic_plot_items[contact.obs_id]
            circle.setData(x+contact.radius*np.cos(theta),y+contact.radius*np.sin(theta))
            heading=float(contact.heading_at(self.dynamic_elapsed_s))
            direction.setData([x,x+contact.radius*1.5*np.cos(heading)],
                              [y,y+contact.radius*1.5*np.sin(heading)])

    def dynamic_obstacle_states(self):
        """Current moving positions for display/logging, never frozen planning centers."""
        return {c.obs_id:tuple(c.position_at(self.dynamic_elapsed_s))
                for c in self.dynamic_contacts}

    def _obstacle_layout_changed(self):
        self._prepared_tracking_signature = None
        self._formation_route = None
        self.obstacles_changed.emit(self.get_obstacle_count())

    def remove_obstacle(self, obs_id):
        """只删除命中的障碍物；运行中保持当前实验布局。"""
        if self.is_drawing or obs_id not in self.obstacles:
            return False
        self.obstacles.pop(obs_id)
        item = self.obstacle_plot_items.pop(obs_id, None)
        if item is not None:
            self.plot_widget.removeItem(item)
        self._obstacle_layout_changed()
        self.obstacle_removed.emit(obs_id)
        return True

    def clear_obstacles(self):
        if self.is_drawing:
            return False
        for obs_id in list(self.obstacle_plot_items.keys()):
            item = self.obstacle_plot_items.pop(obs_id)
            self.plot_widget.removeItem(item)
        self.obstacles.clear()
        self.dynamic_contacts.clear()
        self._refresh_dynamic_obstacle_plot()
        self._obstacle_layout_changed()
        return True

    def _draw_obstacle_item(self, obs_id, obs):
        """在画布上绘制障碍物轮廓（橙色虚线）。"""
        if isinstance(obs, CircleObstacle):
            theta = np.linspace(0, 2 * np.pi, 64)
            xs = obs.position[0] + obs.radius * np.cos(theta)
            ys = obs.position[1] + obs.radius * np.sin(theta)
        else:  # RectangleObstacle
            hw, hh = obs.width / 2.0, obs.height / 2.0
            ca, sa = np.cos(obs.angle), np.sin(obs.angle)
            corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh), (-hw, -hh)]
            xs, ys = [], []
            for lx, ly in corners:
                xs.append(obs.position[0] + lx * ca - ly * sa)
                ys.append(obs.position[1] + lx * sa + ly * ca)
        pen = pg.mkPen(color='#ff5500', width=2, style=Qt.PenStyle.DashLine)
        item = self.plot_widget.plot(xs, ys, pen=pen)
        self.obstacle_plot_items[obs_id] = item
    #生成覆盖路径
    def generate_coverage_path(self):
        """
        生成覆盖路径
        """
        if not self.coverage_area or len(self.coverage_area) < 3:
            return
        
        # 使用覆盖路径规划器生成路径
        self.coverage_planner.set_coverage_area(self.coverage_area)
        self.coverage_planner.set_parameters(spacing=self.coverage_spacing, angle=self.coverage_angle)

        path, waypoints = self.coverage_planner.generate_coverage_path()
        
        # 对路径点进行拟合插值，生成稠密路径点序列
        dense_path = self.interpolate_path(path, speed=self.coverage_speed, time_step=0.1)
        
        self.coverage_path = path
        self.coverage_waypoints = waypoints
        self.dense_coverage_path = dense_path  # 存储稠密路径点
        # 将生成的路径赋值给所有USV
        for usv_id in [f'USV{i}' for i in range(1, 6)]:
            self.set_path(usv_id, dense_path)
        
    #对路径点进行拟合插值，生成稠密路径点序列
    def interpolate_path(self, path, speed=0.2, time_step=0.1):
        """
        对路径点进行拟合插值，生成稠密路径点序列
        
        参数:
            path: 原始路径点列表，每个点为(x, y)元组
            speed: 行驶速度（米/秒）
            time_step: 时间步长（秒） 
            
        返回:
            dense_path: 稠密路径点列表
        """
        if not path or len(path) < 2:
            return path
        
        dense_path = []
        step_distance = speed * time_step  # 每步的距离
        
        for i in range(len(path) - 1):
            start = path[i]
            end = path[i + 1]
            
            # 计算两点之间的距离
            distance = math.sqrt((end[0] - start[0])**2 + (end[1] - start[1])**2)
            
            # 计算需要的插值点数量
            num_points = max(1, int(distance / step_distance))
            
            # 线性插值
            for j in range(num_points + 1):
                t = j / num_points
                x = start[0] + t * (end[0] - start[0])
                y = start[1] + t * (end[1] - start[1])
                dense_path.append((x, y))
        
        # 添加最后一个点
        dense_path.append(path[-1])
        
        return dense_path
    #绘制覆盖区域
    def draw_coverage_area(self):
        """
        绘制覆盖区域
        """
        if self.coverage_area_curve:
            self.plot_widget.removeItem(self.coverage_area_curve)
        
        if self.temp_coverage_points:
            # 绘制临时顶点和连线
            x, y = zip(*self.temp_coverage_points)
            self.coverage_area_curve = self.plot_widget.plot(
                x, y, pen=pg.mkPen('orange', width=2), symbol='o', symbolSize=5, symbolBrush='orange'
            )
        elif self.coverage_area:
            # 绘制完整的覆盖区域
            x, y = zip(*self.coverage_area)
            # 闭合多边形
            x = list(x) + [x[0]]
            y = list(y) + [y[0]]
            self.coverage_area_curve = self.plot_widget.plot(
                x, y, pen=pg.mkPen('blue', width=2), fill=True, fillLevel=0, fillBrush=pg.mkBrush('cyan', alpha=80)
            )
    #绘制覆盖路径
    def draw_coverage_path(self):
        """
        绘制覆盖路径
        """
        # 清除旧的路径和航点
        if self.coverage_path_curve:
            self.plot_widget.removeItem(self.coverage_path_curve)
        if self.coverage_waypoint_markers:
            self.plot_widget.removeItem(self.coverage_waypoint_markers)
        if self.dense_coverage_markers:
            self.plot_widget.removeItem(self.dense_coverage_markers)
        
        # 绘制路径
        if self.coverage_path:
            x, y = zip(*self.coverage_path)
            self.coverage_path_curve = self.plot_widget.plot(
                x, y, pen=pg.mkPen('green', width=2)
            )
        
        # 绘制稠密路径点
        if self.dense_coverage_path:
            x, y = zip(*self.dense_coverage_path)
            self.dense_coverage_markers = pg.ScatterPlotItem(
                x=x, y=y, size=3, brush='blue', symbol='+'
            )
            self.plot_widget.addItem(self.dense_coverage_markers)
        
        # 绘制航点
        if self.coverage_waypoints:
            pos = [wp['pos'] for wp in self.coverage_waypoints]
            x, y = zip(*pos)
            sizes = [6 if wp['turn'] else 4 for wp in self.coverage_waypoints]
            colors = ['yellow' if wp['turn'] else 'green' for wp in self.coverage_waypoints]
            self.coverage_waypoint_markers = pg.ScatterPlotItem(
                x=x, y=y, size=sizes, brush=colors, pen=pg.mkPen('black', width=1)
            )
            self.plot_widget.addItem(self.coverage_waypoint_markers)
    #清除覆盖路径显示
    def clear_coverage_display(self):
        """
        清除覆盖路径显示
        """
        if self.coverage_area_curve:
            self.plot_widget.removeItem(self.coverage_area_curve)
            self.coverage_area_curve = None
        if self.coverage_path_curve:
            self.plot_widget.removeItem(self.coverage_path_curve)
            self.coverage_path_curve = None
        if self.coverage_waypoint_markers:
            self.plot_widget.removeItem(self.coverage_waypoint_markers)
            self.coverage_waypoint_markers = None
        if self.dense_coverage_markers:
            self.plot_widget.removeItem(self.dense_coverage_markers)
            self.dense_coverage_markers = None
    #设置USV路径点
    def set_path(self, usv_id, waypoints):
        """
        设置USV的路径点
        
        参数:
            usv_id: USV ID
            waypoints: 路径点列表，每个点为(x, y)元组
        """
        # 对路径点进行拟合插值，生成稠密路径点序列
        dense_waypoints = self.interpolate_path(waypoints, speed=0.2, time_step=0.1)
        self.current_paths[usv_id] = dense_waypoints
        self.current_waypoint_indices[usv_id] = 0
    #设置路径跟踪模式
    def set_tracking_mode(self, Type):
        """
        设置路径跟踪模式
        
        参数:
            Type: 路径跟踪模式类型
        """
        self.tracking_mode = Type
    #设置返航点位置
    def set_return_point(self, x, y):
        """
        设置返航点位置并更新五角星标记
        
        参数:
            x: 返航点X坐标
            y: 返航点Y坐标
        """
        self.return_point_x = x
        self.return_point_y = y
        self.return_point_star.setData([x], [y])
        self.return_point_star.show()



    def clover_geometry(self, x_coeff=None, y_coeff=None, extra_reserve=0.):
        """Fit the entire rose and rotating formation envelope, without clipping points."""
        a = max(abs(self.x_coeff if x_coeff is None else x_coeff), .05)
        b = max(abs(self.y_coeff if y_coeff is None else y_coeff)*.5, .05)
        offsets = list(self.usv_offsets.values())
        if self.exchange_control_enabled:
            offsets += list(self.exchange_biases.values())+list(self.exchange_biases_from.values())
        reserve = max([float(extra_reserve)]+[math.hypot(*v[:2]) for v in offsets])
        xmin, xmax, ymin, ymax = self.POOL_BOUNDS
        margin = self.CLOVER_MARGIN
        scale = min(1., ((xmax-xmin)/2-margin)/(a+reserve),
                    ((ymax-ymin)/2-margin)/(b+reserve))
        ax, by = scale*a, scale*b
        pad = margin+scale*reserve
        cx = float(np.clip(self.x_offset, xmin+pad+ax, xmax-pad-ax))
        cy = float(np.clip(self.y_offset, ymin+pad+by, ymax-pad-by))
        return ax, by, cx, cy, scale

    def trajectory_bias(self, x_bias, y_bias):
        """Apply the same uniform fit to formation offsets as to the clover itself."""
        scale = self.clover_geometry()[4] if self.traj_type in self.CLOVER_TYPES else 1.
        return x_bias*scale, y_bias*scale

    def _clover_calculate_point(self, t, x_coeff=None, y_coeff=None, x_offset=None, y_offset=None, omega=None, interval=0.0):
        # 如果没有提供参数，使用实例变量
        if x_coeff is None:
            x_coeff = self.x_coeff
        if y_coeff is None:
            y_coeff = self.y_coeff
        if x_offset is None:
            x_offset = self.x_offset
        if y_offset is None:
            y_offset = self.y_offset
        if omega is None:
            omega = self.omega_val

        traj_type = self.traj_type

        if traj_type in self.CLOVER_TYPES:
            dx, dy = x_offset-self.x_offset, y_offset-self.y_offset
            a, b, cx, cy, scale = self.clover_geometry(x_coeff, y_coeff, math.hypot(dx, dy))
            theta = (omega*t+interval)*(.5 if traj_type == '三叶草' else 1.)
            petals = 3 if traj_type == '三叶草' else 2
            radius = np.cos(petals*theta)
            return cx+a*radius*np.cos(theta)+scale*dx, cy+b*radius*np.sin(theta)+scale*dy
        elif traj_type == '圆形':
            x = y_coeff * 0.6 * np.sin(omega * t + interval) + x_offset
            y = y_coeff * 0.6 * np.cos(omega * t + interval) + y_offset
        elif traj_type == '椭圆':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * 0.5 * np.cos(omega * t + interval) + y_offset
        elif traj_type == '8字形':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * np.sin(omega * t + interval) * np.cos(omega * t + interval) + y_offset
        elif traj_type == 'SIN':
            y = x_coeff/10.0 * np.sin(4*omega * t + interval) + x_offset
            x = y_coeff * 0.015 * t + y_offset-1.5
        elif traj_type == 'COS':
            y = x_coeff/10.0 * np.cos(4*omega * t + interval) + x_offset
            x = y_coeff * 0.015 * t + y_offset-1.5
        elif traj_type == '螺旋线':
            x = x_coeff * 0.1 * t * np.cos(omega * t + interval) + x_offset
            y = y_coeff * 0.1 * t * np.sin(omega * t + interval) + y_offset
        elif traj_type == '自定义':
            x = x_coeff * np.sin(omega * t + interval) + x_offset
            y = y_coeff * np.cos(omega * t + interval) + y_offset
        else:
            x = np.sin(omega * t + interval) + x_offset
            y = np.cos(omega * t + interval) + y_offset

        return x, y

    def _clover_calculate_leader_direction(self, t):
        """计算领航者在指定时间点的方向（轨迹的切线方向）"""
        # 使用中心差分法计算方向
        delta_t = 0.01
        x1, y1 = self.calculate_point(t - delta_t)
        x2, y2 = self.calculate_point(t + delta_t)

        # 计算方向向量
        dx = x2 - x1
        dy = y2 - y1

        # 计算方向角（弧度）
        angle = np.arctan2(dy, dx)

        return angle

    def _clover__compute_t_step(self):
        """根据轨迹参数和期望跟踪速度自适应计算时间步长 t_step。

        原理：参考点沿轨迹推进的世界速度应匹配实物船能达到的速度。
        参考点世界速度 = (弧长速率 m/单位t) * (t_step / 控制周期s)
        令其等于 desired_tracking_speed，反解 t_step。
        """
        # dt = 0.01
        dt = 1e-4  # 更小的数值微步长，降低微分误差
        # x1, y1 = self.calculate_point(0)
        t_now = self.t
        x1, y1 = self.calculate_point(t_now)
        x2, y2 = self.calculate_point(t_now + dt)

        # x2, y2 = self.calculate_point(dt)
        # 参数 t 的弧长速率（m / 单位t），取 t=0 附近的局部值
        arc_rate = math.hypot(x2 - x1, y2 - y1) / dt #t每增1，参考点沿轨迹移动的距离为arc_rate * dt
        if arc_rate < 1e-6:  #轨迹几乎不动
            self.t_step = 1.0
            return
        control_period = self.animation_interval / 1000.0  # 100/1000=0.1秒
        # V_ref = arc_rate * t_step / control_period = desired_tracking_speed
        self.t_step = self.desired_tracking_speed * control_period / arc_rate
        # 限制范围，防止参数异常导致 t_step 过大或过小
        self.t_step = float(np.clip(self.t_step, 0.001, 2.0))


if __name__ == "__main__":

    
    app = QApplication(sys.argv)
    
    widget = TrajectoryPlotWidget()
    widget.show()
    
    sys.exit(app.exec())
