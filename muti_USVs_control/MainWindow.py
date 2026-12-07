# This Python file uses the following encoding: utf-8
import os # 导入os模块，用于操作操作系统
import time
import json  # 导入json模块，用于解析JSON数据
import configparser
import threading
import traceback
import numpy as np
from pathlib import Path  # 导入Path模块，用于操作文件路径
import sys
from PySide6.QtWidgets import QMainWindow, QApplication, QMessageBox, QLineEdit, QVBoxLayout, QFileDialog, QLabel, QGraphicsProxyWidget, QScrollArea, QFormLayout, QPushButton
from PySide6.QtGui import QFont
from PySide6.QtCore import QFile, QObject, Qt, Signal, QTimer
from PySide6.QtUiTools import QUiLoader
import pyqtgraph as pg
from UDPComm import UDPComm
from USVManager import USVManager
from CommandManager import CommandManager
from DataProcessor import DataProcessor
from MotionCapture import MotionCapture
from JoystickManager import JoystickManager
from TrajectoryPlotWidget import TrajectoryPlotWidget
from ADRCPanel import ADRCPanelMixin
from OriginalBehavior import OriginalMainMixin
from Avoidance import ALGORITHMS
from ModelIdentification import run_identification
from ExcitationProtocol import ExcitationProtocol, PWM_MID, PWM_DEAD_POS, PWM_DEAD_NEG
from PoolSafety import LIVE_POSE_MAX_AGE_S, hull_wall_clearance, NUMERICAL_CLEARANCE, PWM_NEUTRAL, PWM_MAX, input_from_pwm
from PySide6.QtWidgets import QWidget, QComboBox, QButtonGroup, QSpinBox, QHBoxLayout, QCheckBox, QLayout


class IdentificationWorker(QObject):
    """模型辨识后台工作器：避免优化计算阻塞UI线程"""
    finished = Signal(object)   # 辨识成功，携带结果字典
    failed = Signal(str)        # 辨识失败，携带错误信息

    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg

    def run(self):
        try:
            result = run_identification(**self.cfg)
            self.finished.emit(result)
        except Exception as e:
            self.failed.emit(f"{e}")

# import  collect_global.common.commonTools as tools
# from collect_global.common.logManager import buildLogHelper, stopLog
# from collect_global.common.logManager import output, outputMode,enum_Error
# from navigation_global.zmqlib.zmq_client import *
# from navigation_global.zmqlib.zmq_define import *
# from navigation_global.common.topic_define import topic_define
# 注册pyqtgraph的PlotWidget控件，以便QFormBuilder能够识别它
# QUiLoader.registerCustomWidget(pg.PlotWidget)


class MainWindow(OriginalMainMixin, ADRCPanelMixin, QMainWindow):
    """主界面类，整合所有模块"""
    
    def __init__(self):
        super(MainWindow, self).__init__()
        self.load_ui()
        # 设置最小窗口大小，防止界面缩成一团
        self.setMinimumSize(1289, 746)
        
        # 配置文件路径
        self.config_file = Path(__file__).parent / "config.ini"
        # 在模块初始化后再加载配置，确保UI控件已准备就绪
        self.setup_modules()
        self._setup_adrc_controls()
        self.load_config()
        self.connect_signals_slots()
        self.trajectory_plot.set_control_law(self.ui.ControlLaw_Sel.currentText())
        self.start_udp_server()
        self._live_pulse_active=False
        # Passive display reads mocap only; it must never enter a control/send path.
        self._passive_pose_status = None
        self.passive_pose_timer = QTimer(self)
        self.passive_pose_timer.setInterval(200)
        self.passive_pose_timer.timeout.connect(self.refresh_passive_pose_display)
        if self.trajectory_plot.avoidance_enabled:
            self.passive_pose_timer.start()

        #主线程消息zeromq
        # self.sub = ZMQClient("sub",None,zmqMember('192.168.0.104',5555),[topic_define.senson_radar.value[0]],zmqMember('192.168.0.104',5556))  #定义主管理类
        # #服务管理
        # output(f'[主程序]:[启动总线发布]',outputMode.saveLog,enum_Error.localInfo)
        # self.sub._run()
        time.sleep(2)                   #等待2秒，确保服务启动完成
            # 添加舟山东福山原点坐标
        self.origin_lat = 30.317  # 北纬30.317度
        self.origin_lon = 122.375  # 东经122.375度
        if getattr(self, 'enable_standard_encounters', True):
            from StandardEncounterPanel import StandardEncounterPanel
            self.standard_encounter_panel = StandardEncounterPanel(self)
        self._update_avoidance_controls()


    def closeEvent(self, event):
        """窗口关闭事件，自动保存配置并停止动捕系统"""
        self.stop_live_pulse('关闭软件')
        if hasattr(self, 'passive_pose_timer'):self.passive_pose_timer.stop()
        if hasattr(self,'trajectory_plot'):self.trajectory_plot.stop_drawing()
        # 停止动捕系统
        if hasattr(self, 'motion_capture'):
            self.motion_capture.stop()
        
        # 停止摇杆控制
        if hasattr(self, 'joystick_manager'):
            self.joystick_manager.shutdown()
        
        self.save_config()
        super().closeEvent(event)
    
    def load_config(self):
        """加载配置文件，参考C#反射机制自动遍历所有相关控件"""
        try:
            if self.config_file.exists():
                config = configparser.ConfigParser()
                config.read(self.config_file, encoding='utf-8')
                
                # 加载UI控件配置
                if 'UI_CONFIG' in config:
                    ui_config = config['UI_CONFIG']
                    
                    # 获取所有UI控件
                    ui_widgets = vars(self.ui)
                    
                    # 需要排除的控件名称
                    excluded_widgets = {
                        'statusBar', 'menuBar', 'centralWidget', 'toolBar',
                        'dockWidgetArea', 'statusBar', 'menubar'
                    }
                    
                    loaded_count = 0
                    
                    for widget_name, widget in ui_widgets.items():
                        # 跳过排除的控件
                        if widget_name in excluded_widgets:
                            continue
                        
                        # 跳过私有和内部控件
                        if widget_name.startswith('_') or widget_name.startswith('metaObject'):
                            continue
                        
                        # 如果配置中存在这个控件
                        if widget_name in ui_config:
                            config_value = ui_config[widget_name]
                            
                            try:
                                # 获取控件类型名称
                                widget_type = type(widget).__name__
                                
                                if widget_type == 'QLineEdit':
                                    # 文本输入框 - 设置text()
                                    widget.setText(config_value)
                                    loaded_count += 1
                                
                                elif widget_type in ['QCheckBox', 'QRadioButton']:
                                    # 复选框和单选按钮 - 设置checked状态
                                    checked = config_value.lower() == 'true'
                                    widget.setChecked(checked)
                                    loaded_count += 1
                                
                                elif widget_type == 'QComboBox':
                                    # 下拉选择框 - 设置当前选中项
                                    index = widget.findText(config_value)
                                    if index >= 0:
                                        widget.setCurrentIndex(index)
                                        loaded_count += 1
                                
                                elif widget_type == 'QSpinBox':
                                    # 数字输入框 - 设置value()
                                    value = int(config_value)
                                    widget.setValue(value)
                                    loaded_count += 1
                                
                                elif widget_type == 'QDoubleSpinBox':
                                    # 浮点数输入框 - 设置value()
                                    value = float(config_value)
                                    widget.setValue(value)
                                    loaded_count += 1
                                
                                elif widget_type == 'QSlider':
                                    # 滑块 - 设置value()
                                    value = int(config_value)
                                    widget.setValue(value)
                                    loaded_count += 1
                                
                                elif widget_type == 'QTextEdit':
                                    # 多行文本框 - 设置plainText()
                                    widget.setPlainText(config_value)
                                    loaded_count += 1
                                
                                # 其他控件类型可以在这里扩展
                                
                            except Exception as e:
                                print(f"加载控件 {widget_name} ({widget_type}) 失败: {e}")
                                continue
                    
                    print(f"UI控件配置加载完成: {loaded_count} 个控件")                
                # 更新轨迹绘制组件参数（UI控件已经通过反射机制加载完成）
                if hasattr(self, 'trajectory_plot'):
                    self.update_trajectory_params()
                    if config.has_section("NMPC_TERMINAL"):
                        self.trajectory_plot.restore_terminal_controls(dict(config["NMPC_TERMINAL"]))
                
                # 加载窗口配置
                if 'WINDOW_CONFIG' in config:
                    window_config = config['WINDOW_CONFIG']
                    try:
                        # 恢复窗口大小和位置
                        width = int(window_config.get('width', 1289))
                        height = int(window_config.get('height', 746))

                        # 高缩放/多显示器下，保存的尺寸位置可能超出当前屏幕可用区域
                        # （缩放比改变后逻辑坐标系变化）——先钳制到目标屏幕内，防止窗口部分不可见
                        x = int(window_config['x']) if 'x' in window_config else None
                        y = int(window_config['y']) if 'y' in window_config else None
                        from PySide6.QtCore import QPoint, QRect
                        anchor = QPoint(x, y) if x is not None else self.frameGeometry().center()
                        screen = QApplication.screenAt(anchor) or QApplication.primaryScreen()
                        ag = screen.availableGeometry()
                        width = min(width, ag.width())
                        height = min(height, ag.height())
                        self.resize(width, height)

                        # 如果配置了位置，恢复位置（保证窗口完整落在屏幕内）
                        if x is not None and y is not None:
                            if not ag.intersects(QRect(x, y, width, height)):
                                x, y = ag.x() + 50, ag.y() + 50
                            x = max(ag.left(), min(x, ag.right() - width))
                            y = max(ag.top(), min(y, ag.bottom() - height))
                            self.move(x, y)
                    except (ValueError, TypeError):
                        # 如果配置无效，使用默认值
                        self.resize(1289, 746)
                
                print(f"配置加载成功: {self.config_file}")
            else:
                print("配置文件不存在，使用默认配置")
        except Exception as e:
            print(f"加载配置文件失败: {e}")
    
    def save_config(self):
        """保存配置文件，参考C#反射机制自动遍历所有相关控件"""
        try:
            config = configparser.ConfigParser()

            # 获取所有UI控件
            ui_widgets = vars(self.ui)
            
            # 需要排除的控件名称（类似C#中的TB_Recv、TB_Send、TB_Status）
            excluded_widgets = {
                'statusBar', 'menuBar', 'centralWidget', 'toolBar',
                'dockWidgetArea', 'statusBar', 'menubar'
            }
            
            # 保存UI控件配置
            config['UI_CONFIG'] = {}
            
            for widget_name, widget in ui_widgets.items():
                # 跳过排除的控件
                if widget_name in excluded_widgets:
                    continue
                
                # 跳过私有和内部控件
                if widget_name.startswith('_') or widget_name.startswith('metaObject'):
                    continue
                
                # 获取控件类型名称
                widget_type = type(widget).__name__
                
                try:
                    if widget_type == 'QLineEdit':
                        # 文本输入框 - 保存text()
                        text = widget.text()
                        if text:  # 只保存非空值
                            config['UI_CONFIG'][widget_name] = text
                    
                    elif widget_type in ['QCheckBox', 'QRadioButton']:
                        # 复选框和单选按钮 - 保存checked状态
                        checked = "true" if widget.isChecked() else "false"
                        config['UI_CONFIG'][widget_name] = checked
                    
                    elif widget_type == 'QComboBox':
                        # 下拉选择框 - 保存当前选中的文本
                        text = widget.currentText()
                        if text:  # 只保存非空值
                            config['UI_CONFIG'][widget_name] = text
                    
                    elif widget_type == 'QSpinBox':
                        # 数字输入框 - 保存value()
                        config['UI_CONFIG'][widget_name] = str(widget.value())
                    
                    elif widget_type == 'QDoubleSpinBox':
                        # 浮点数输入框 - 保存value()
                        config['UI_CONFIG'][widget_name] = str(widget.value())
                    
                    elif widget_type == 'QSlider':
                        # 滑块 - 保存value()
                        config['UI_CONFIG'][widget_name] = str(widget.value())
                    
                    elif widget_type == 'QTextEdit':
                        # 多行文本框 - 保存plainText()
                        text = widget.toPlainText()
                        if text:  # 只保存非空值
                            config['UI_CONFIG'][widget_name] = text
                    
                    # 其他控件类型可以在这里扩展
                    
                except Exception as e:
                    print(f"保存控件 {widget_name} ({widget_type}) 失败: {e}")
                    continue
            
            # 固定会遇是临时仿真配置，不覆盖进入前的原有设置。
            panel = getattr(self, 'standard_encounter_panel', None)
            if panel is not None:
                config['UI_CONFIG'].update(panel.original_config_values())

            # 保存窗口配置
            config['WINDOW_CONFIG'] = {
                'width': str(self.width()),
                'height': str(self.height()),
                'x': str(self.x()),
                'y': str(self.y())
            }
            
            # 保存到文件
            config["NMPC_TERMINAL"] = self.trajectory_plot.terminal_controls_config()
            with open(self.config_file, 'w', encoding='utf-8') as f:
                config.write(f)
            
            print(f"配置保存成功: {self.config_file}，保存了 {len(config['UI_CONFIG'])} 个UI控件配置")
        except Exception as e:
            print(f"保存配置文件失败: {e}")
        
    def load_ui(self):
        """加载UI界面"""
        loader = QUiLoader()
        path = os.fspath(Path(__file__).resolve().parent / "form.ui")
        ui_file = QFile(path)
        ui_file.open(QFile.ReadOnly)
        
        # 加载UI到central widget
        self.central_widget = loader.load(ui_file, self)
        self.setCentralWidget(self.central_widget)
        
        ui_file.close()
        
        # 设置窗口标题3
        self.setWindowTitle("室内无人船集群开发软件")
        
        # 设置初始窗口大小
        self.resize(1289, 746)
        
        # 保存原始字体大小
        self.original_font_size = self.font().pointSize()
        self.original_width = 1289
        self.original_height = 746
        
        # 将UI组件引用赋值给self.ui，保持向后兼容
        self.ui = self.central_widget

        # 避障面板预处理
        self._prepare_obstacle_panel()
        controls=self.ui.SendCommand
        self.controls_scroll=QScrollArea(controls.parentWidget())
        self.controls_scroll.setWidgetResizable(True)
        self.controls_scroll.setFrameShape(QScrollArea.NoFrame)
        controls.parentWidget().layout().replaceWidget(controls,self.controls_scroll)
        controls.layout().setSizeConstraint(QLayout.SetMinimumSize)
        self.controls_scroll.setWidget(controls)

        # 模型辨识页：动态创建 S0-S11 激励采集按钮
        self._setup_excitation_controls()


    def _prepare_obstacle_panel(self):
        """障碍物位置通过画布点击获取，隐藏中心X/Y输入行（仅保留形状与尺寸）。"""
        form = self.ui.findChild(QFormLayout, "formLayout_obstacle")
        if form is None:
            return
        try:
            # 仅当布局中存在“中心X/Y”标签行时才隐藏（当前form.ui的避障页签不含这两行）
            for row in range(form.rowCount()):
                label_item = form.itemAt(row, QFormLayout.LabelRole)
                widget = label_item.widget() if label_item is not None else None
                if widget is not None and ('中心X' in widget.text() or '中心Y' in widget.text()):
                    form.setRowVisible(row, False)
        except AttributeError:
            pass  # 旧版Qt无setRowVisible则保持可见

        # [静态三算法接口 2026-11-02] One page, mutually exclusive strategies.
        self.avoidance_checkbox = QCheckBox('启用避障')
        self.avoidance_checkbox.setObjectName('cb_avoidance_enabled')
        self.avoidance_checkbox.setChecked(False)
        self.avoidance_checkbox.setToolTip('独立于控制律。取消勾选时仅运行普通循迹，不进行避障规划和池界/障碍净空检查。')
        self.ui.cb_avoidance_enabled = self.avoidance_checkbox
        form.insertRow(0, self.avoidance_checkbox)
        self.static_algorithm_combo=QComboBox()
        self.static_algorithm_combo.setObjectName('cb_static_algorithm')
        descriptions = {
            'apf': '在线局部人工势场：吸引力与径向斥力；生成避障参考，由所选控制律跟踪。',
            'dwa': '在线局部动态窗口：采样线速度与角速度，预测并评价安全轨迹；由所选控制律跟踪。',
            'corridor': '在线局部走廊约束优化：构建原轨迹附近的安全走廊，优化平滑绕行参考并接续回轨；由所选控制律跟踪。',
        }
        for key,label in ALGORITHMS.items():
            self.static_algorithm_combo.addItem(label,key)
            self.static_algorithm_combo.setItemData(self.static_algorithm_combo.count()-1,descriptions[key],Qt.ToolTipRole)
        self.static_algorithm_combo.setCurrentIndex(2)
        form.insertRow(1,'避障算法',self.static_algorithm_combo)
        dynamic_row=QWidget();dynamic_layout=QHBoxLayout(dynamic_row)
        dynamic_layout.setContentsMargins(0,0,0,0)
        self.dynamic_mode_checkbox=QCheckBox('动态避障（仿真）')
        self.dynamic_mode_checkbox.setToolTip('勾选后点击画布放置动态圆；位置由你指定，速度与航向随机生成。仅仿真。')
        dynamic_layout.addWidget(self.dynamic_mode_checkbox)
        form.insertRow(2,dynamic_row)
        # Keep the original experiment-boat row visible as the page grows.
        selection_grid=self.ui.SendCommand.layout()
        selection_grid.setRowMinimumHeight(1,34)
        self.ui.label_3.setMinimumHeight(24)
        for i in range(1,6):getattr(self.ui,f'cb_USV_{i}').setMinimumHeight(24)
        self.single_vessel_group=QButtonGroup(self)
        self.single_vessel_group.setExclusive(False)
        for i in range(1,6):
            self.single_vessel_group.addButton(getattr(self.ui,f'cb_USV_{i}'),i)
            for name in (f'sb_X_bias_{i}',f'sb_Y_bias_{i}',f'sb_Interval_Data_{i}'):
                getattr(self.ui,name).setEnabled(True)
                getattr(self.ui,name).setToolTip('单船对比不使用编队偏置；原配置数值保留。')
        self.ui.cb_exchange_control.setEnabled(True)
        self.single_vessel_mode_checkbox=QCheckBox('单船模式（取消可恢复多船选择及偏置）')
        self.single_vessel_mode_checkbox.setChecked(False)
        self.single_vessel_mode_checkbox.toggled.connect(self.change_vessel_selection_mode)
        form.addRow(self.single_vessel_mode_checkbox)
        self.static_log_button=QPushButton('导出静态实验日志')
        form.addRow(self.static_log_button)
        self.mocap_obstacle_checkbox=QCheckBox('动捕障碍 obs1（Body_5，直径92mm）')
        self.ui.cb_obs0.setText('obs1')
        self.mocap_obstacle_checkbox.setToolTip('停桨时更新位置；实验中固定规划中心，定位丢失或移出1cm包络时停桨。球须位于瓶盖中心，瓶子竖直固定。')
        self.mocap_obstacle_checkbox.toggled.connect(lambda _:self.refresh_mocap_obstacle())
        form.addRow(self.mocap_obstacle_checkbox)
        pulse_row=QWidget();pulse_layout=QHBoxLayout(pulse_row);pulse_layout.setContentsMargins(0,0,0,0)
        self.live_pulse_pwm=QSpinBox();self.live_pulse_pwm.setObjectName('live_pulse_pwm')
        self.live_pulse_pwm.setRange(PWM_NEUTRAL,PWM_DEAD_POS+20);self.live_pulse_pwm.setValue(PWM_NEUTRAL)
        self.live_pulse_pwm.setToolTip('双桨同一PWM；默认1500停桨。本轮仅开放低档短测，不是硬件额定范围。')
        self.live_pulse_duration=QComboBox()
        self.live_pulse_duration.setObjectName('live_pulse_duration')
        self.live_pulse_duration.addItem('0.3秒',.3);self.live_pulse_duration.addItem('0.5秒',.5)
        self.live_pulse_duration.setToolTip('短推名义时长；默认0.3秒，操作员可选择0.5秒。Qt时序并非硬实时。')
        self.live_pulse_button=QPushButton('短时采样')
        self.live_pulse_button.setToolTip('先记录1秒中位基线，按所选时长点动，再回中位记录2秒；默认1500全程请求停桨。')
        self.live_pulse_button.clicked.connect(self.toggle_live_pulse)
        self.live_pulse_stop=QPushButton('停桨');self.live_pulse_stop.setEnabled(False)
        self.live_pulse_stop.clicked.connect(lambda:self.stop_live_pulse('手动停止'))
        pulse_layout.addWidget(self.live_pulse_pwm);pulse_layout.addWidget(self.live_pulse_duration);pulse_layout.addWidget(self.live_pulse_button);pulse_layout.addWidget(self.live_pulse_stop)
        form.addRow('实船点动PWM',pulse_row)

    def toggle_live_pulse(self):
        if not self.trajectory_plot.avoidance_enabled:
            return
        """Explicit operator-triggered low-range test, independent of APF/NMPC."""
        if getattr(self,'_live_pulse_active',False):
            self.stop_live_pulse('手动停止');return
        try:
            if not self.ui.rb_Real_ship.isChecked():raise ValueError('点动采样请先选择实船模式')
            if self.trajectory_plot.is_drawing or getattr(self,'joystick_active',False) or getattr(self,'excitation_running',False):
                raise ValueError('请先停止自动实验、遥控和激励采集，再进行点动采样')
            keys=[f'USV{i}' for i in range(1,6) if getattr(self.ui,f'cb_USV_{i}').isChecked()]
            if len(keys)!=1:raise ValueError('点动采样需要且只选择一条船')
            key=keys[0]
            if not self.usv_manager.is_usv_connected(key):raise ValueError(f'{key}未连接')
            pwm=self.live_pulse_pwm.value();base=self.trajectory_plot.base_positive
            if not PWM_NEUTRAL<=pwm<=min(PWM_MAX,base+20):raise ValueError('本轮点动PWM超过低档测试范围')
            duration=self.live_pulse_duration.currentData()
            if duration not in (.3,.5):raise ValueError('点动时长仅支持0.3或0.5秒')
            sample=self.motion_capture.get_live_sample(key,LIVE_POSE_MAX_AGE_S)
            if pwm!=PWM_NEUTRAL:self.trajectory_plot._check_live_path(np.asarray(sample['state'])[None,3:5])
            self._live_pulse_key=key;self._live_pulse_rows=[]
            self._live_pulse_scene=dict(kind='live_low_range_pulse',usv_id=key,pwm=[pwm,pwm],
                neutral_check=pwm==PWM_NEUTRAL,
                baseline_s=1.,pulse_s=duration,coast_s=2.,input_convention='deadzone_offset',
                deadzone_positive=base,deadzone_negative=self.trajectory_plot.base_nagitive,
                note='commanded PWM is not measured thrust; telemetry is not an execution acknowledgement')
            self._live_pulse_disabled=[]
            for widget in (self.ui.StartExpButton,self.ui.USV_Send,self.ui.bt_USV_Remote,
                    self.ui.rb_Real_ship,self.ui.rb_Simulated_ship,getattr(self,'bt_excitation',None),
                    *(getattr(self.ui,f'cb_USV_{i}') for i in range(1,6))):
                if widget is not None:
                    self._live_pulse_disabled.append((widget,widget.isEnabled()));widget.setEnabled(False)
            self.command_manager.arm_live([key])
            self._live_pulse_session=self.command_manager._live_stop
            self._live_pulse_started=time.monotonic();self._live_pulse_active=True
            self.live_pulse_pwm.setEnabled(False);self.live_pulse_button.setEnabled(False);self.live_pulse_stop.setEnabled(True)
            self.live_pulse_duration.setEnabled(False)
            self._live_pulse_timer=QTimer(self);self._live_pulse_timer.setInterval(100)
            self._live_pulse_timer.timeout.connect(self._live_pulse_tick)
            self._live_pulse_tick()
            if self._live_pulse_active:self._live_pulse_timer.start()
        except (ValueError,RuntimeError,KeyError) as error:
            self.stop_live_pulse(str(error))
            self.statusBar().showMessage(str(error));self.ui.USVsConnectState.appendPlainText(str(error))

    def _live_pulse_tick(self):
        if not getattr(self,'_live_pulse_active',False):return
        try:
            key=self._live_pulse_key;elapsed=time.monotonic()-self._live_pulse_started
            if (self.command_manager._live_stop is not self._live_pulse_session
                    or self.command_manager._live_stop.is_set() or self.command_manager.live_fault):
                raise ValueError('点动控制会话已停止或超时')
            if self.trajectory_plot.is_drawing or getattr(self,'joystick_active',False) or getattr(self,'excitation_running',False):
                raise ValueError('其他控制入口已启用，点动采样结束')
            if not self.usv_manager.is_usv_connected(key):raise ValueError('点动船连接已断开')
            pulse_end=self._live_pulse_scene['baseline_s']+self._live_pulse_scene['pulse_s']
            if elapsed>=pulse_end+self._live_pulse_scene['coast_s']:self.stop_live_pulse('完成',completed=True);return
            sample=self.motion_capture.get_live_sample(key,LIVE_POSE_MAX_AGE_S)
            if not self._live_pulse_scene['neutral_check']:
                self.trajectory_plot._check_live_path(np.asarray(sample['state'])[None,3:5])
            phase='baseline' if elapsed<self._live_pulse_scene['baseline_s'] else 'pulse' if elapsed<pulse_end else 'coast'
            pwm=self._live_pulse_scene['pwm'][0] if phase=='pulse' else PWM_NEUTRAL
            offset=input_from_pwm(pwm,self._live_pulse_scene['deadzone_positive'],self._live_pulse_scene['deadzone_negative'])
            # Reuse only the short safety predictor; never integrate actual boat position.
            control=self.usv_manager.get_control_system(key)
            if control is None:raise ValueError('点动船控制器不可用')
            import copy
            prediction=copy.deepcopy(control.dynamics);prediction.set_state(sample['state'])
            prediction.previous_arx_derivatives=np.zeros(3)
            points=[prediction.get_state()[3:5].copy()]
            for _ in range(2):prediction.update_state(offset,offset);points.append(prediction.get_state()[3:5].copy())
            if not self._live_pulse_scene['neutral_check']:self.trajectory_plot._check_live_path(points)
            if not self.command_manager.send_control_command(key,pwm,pwm):raise ValueError('点动命令发送失败')
            reported=self.usv_battery_data.get(key,{})
            self._live_pulse_rows.append(dict(elapsed_s=elapsed,phase=phase,measurement=sample,
                hull_wall_clearance_m=float(hull_wall_clearance(np.asarray(sample['state'])[3:5])),
                commanded_pwm=[pwm,pwm],model_inputs=[offset,offset],reported_pwm=reported.get('reported_pwm'),
                telemetry_age_s=time.time()-reported['received_at'] if reported.get('received_at') is not None else None))
            self.statusBar().showMessage(f'{key}点动采样：{phase}，PWM={pwm}，{elapsed:.1f}s')
        except (ValueError,RuntimeError,KeyError) as error:self.stop_live_pulse(str(error))

    def stop_live_pulse(self, reason='停止', completed=False):
        if not getattr(self,'_live_pulse_active',False):return
        self._live_pulse_active=False
        self._live_pulse_timer.stop()
        self._live_pulse_timer.deleteLater()
        self.command_manager.disarm_live()
        for widget,enabled in self._live_pulse_disabled:widget.setEnabled(enabled)
        self.live_pulse_pwm.setEnabled(True);self.live_pulse_button.setEnabled(True);self.live_pulse_stop.setEnabled(False)
        self.live_pulse_duration.setEnabled(True)
        try:
            folder=Path(getattr(self,'live_pulse_directory',Path(__file__).resolve().parent/'artifacts'/'live_pulses'))
            folder.mkdir(parents=True,exist_ok=True)
            from datetime import datetime
            target=folder/('pulse_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
            target.write_text(json.dumps(dict(scene=self._live_pulse_scene,completed=completed,reason=reason,
                rows=self._live_pulse_rows,stop_requested_pwm=[1500,1500],watchdog_fault=self.command_manager.live_fault),
                ensure_ascii=False,indent=2),encoding='utf8')
            self._last_live_pulse_path=str(target)
            message=f'点动采样已停桨：{reason}；日志：{target}'
        except OSError as error:message=f'点动采样已停桨，日志保存失败：{error}'
        self.statusBar().showMessage(message);self.ui.USVsConnectState.appendPlainText(message)

    def setup_modules(self):
        """初始化各个模块"""
        # 创建UDP通讯模块
        self.udp_comm = UDPComm(local_port=7020)
        self.adc_resolution = 4095.0
        self.adc_reference_voltage = 3.3
        self.battery_divider_ratio = 3.0  # R1=200k, R2=100k: Vbat = Vadc * (R1 + R2) / R2
        self.usv_battery_data = {}
        
        # 创建无人船管理模块
        self.usv_manager = USVManager()
        
        # 创建命令管理模块
        self.command_manager = CommandManager(self.udp_comm, self.usv_manager)
        
        # 创建数据处理模块
        self.data_processor = DataProcessor()
        
        # 创建动捕数据管理模块
        self.motion_capture = MotionCapture()
        
        # 连接动捕数据信号
        self.motion_capture.connection_status_changed.connect(self.handle_motion_capture_status)
        
        # 自动启动动捕数据采集
        self.start_motion_capture()
        
        # 创建摇杆管理模块
        self.joystick_manager = JoystickManager()
        
        # 连接摇杆信号
        self.joystick_manager.rc_data_updated.connect(self.handle_rc_data)
        self.joystick_manager.rc_connected.connect(self.handle_rc_connection)
        self.joystick_manager.control_command.connect(self.handle_joystick_command)

        # 创建轨迹绘制组件，直接传递USVManager实例
        self.trajectory_plot = TrajectoryPlotWidget(self.usv_manager, self.command_manager, self.motion_capture)
        # Archive cached boat status with its reception time; not an actuator acknowledgement.
        self.trajectory_plot.live_status_provider=lambda key:dict(self.usv_battery_data.get(key,{}))
        self.trajectory_plot.set_single_vessel_mode(False)
        self.dynamic_mode_checkbox.toggled.connect(self.trajectory_plot.set_dynamic_avoidance)
        self.trajectory_plot.safety_fault.connect(self.show_experiment_error)
        self.trajectory_plot.navigation_status.connect(self.statusBar().showMessage)
        self.trajectory_plot.navigation_status.connect(self.ui.USVsConnectState.appendPlainText)
        
        # 连接TrajectoryPlotWidget的usv_state_updated信号到update_usv_state方法
        self.trajectory_plot.usv_state_updated.connect(self.update_usv_state)
        self.trajectory_plot.terminal_control_failed.connect(self._on_terminal_control_failed)
        # 将轨迹绘制组件添加到graphicsView
        if hasattr(self.ui, 'graphicsView'):
            layout = self.ui.graphicsView.layout()
            if layout is None:                
                layout = QVBoxLayout(self.ui.graphicsView)
                self.ui.graphicsView.setLayout(layout)
            layout.addWidget(self.trajectory_plot)

        # 初始化模型辨识页绘图区
        self._setup_identification_view()

    # ===================== 模型辨识页 =====================
    def _setup_identification_view(self):
        """初始化模型辨识页右侧的绘图区域（轨迹对比 + u,v,r,psi 对比 + 模型方程）"""
        self.ident_data_path = ''
        self.ident_running = False
        self.ident_worker = None
        self.ident_thread = None
        if not hasattr(self.ui, 'graphicsView_2'):
            return
        if self.ui.graphicsView_2.layout() is None:
            layout = QVBoxLayout(self.ui.graphicsView_2)
            layout.setContentsMargins(0, 0, 0, 0)
        self.ident_plot = pg.GraphicsLayoutWidget()
        self.ident_plot.setBackground('w')
        self.ui.graphicsView_2.layout().addWidget(self.ident_plot)

    # ===================== S0-S11 开环激励采集 =====================
    def _setup_excitation_controls(self):
        """在模型辨识页动态创建“激励采集”按钮并初始化状态。

        该按钮不经过任何控制率/制导率，也不追踪虚拟领航点：点击后按 S0-S11 协议
        直接给选中 USV 下发原始 PWM，同时开始记录数据，结束后自动保存到 data/。
        （form.ui 中无此按钮；模型辨识页为绝对坐标布局，故运行时按 geometry
        放到“输出位置”按钮下方。）
        """
        self.excitation_running = False
        self.excitation_protocol = None
        self.excitation_usv_id = None
        self.excitation_timer = None
        self.excitation_start_time = None
        self._exc_last_seg = None
        self.bt_excitation = None
        try:
            anchor = self.ui.findChild(QPushButton, 'bt_Output_path')
            if anchor is None:
                self._exc_log('未找到模型辨识页锚点按钮 bt_Output_path，激励采集按钮创建失败')
                return
            parent = anchor.parentWidget()
            if parent is None:
                return
            btn = QPushButton('激励采集(S0-S11)', parent)
            btn.setObjectName('bt_excitation')
            btn.clicked.connect(self.toggle_excitation_protocol)
            layout = parent.layout()
            if layout is not None:
                # 页面有布局：直接追加（会随布局自动排布）
                layout.addWidget(btn)
            else:
                # 模型辨识页为绝对坐标布局（无 layout），按 geometry 放到“输出位置”按钮下方
                btn.setGeometry(anchor.x(), anchor.y() + anchor.height() + 8,
                                140, max(anchor.height(), 28))
                btn.show()
                btn.raise_()
            self.bt_excitation = btn
        except Exception as e:
            self._exc_log(f'创建激励采集按钮失败: {e}')

    @staticmethod
    def _pwm_to_offset(pwm, base_positive, base_nagitive):
        """把绝对 PWM 换算成与 NMPC 数据同口径的推力偏置（0 为中心、死区基准对齐）

        NMPC 路径下发的物理 PWM = 死区基准 + 偏置，而 DataProcessor 存表时会再 +1500，
        因此辨识管线解出的 Tp = 存储值 - 1500 = 偏置。激励数据必须做同样换算，
        否则会比同一物理工况的 NMPC 数据多出约 130 的常偏移，导致增益/常数项失真。
        """
        if pwm >= base_positive:
            return pwm - base_positive
        if pwm <= base_nagitive:
            return pwm - base_nagitive
        return 0

    def toggle_excitation_protocol(self):
        """激励采集按钮：未运行则开始 S0-S11；运行中再点即急停"""
        if getattr(self,'_live_pulse_active',False):
            self.stop_live_pulse('切换激励入口，点动已取消');return
        if self.excitation_running:
            self._stop_excitation(aborted=True)
        else:
            self._start_excitation()

    def _start_excitation(self):
        if getattr(self, 'is_recording', False):
            QMessageBox.warning(self, '提示', '当前正在记录数据，请先停止记录再启动激励采集')
            return
        usv_id = self.get_selected_usv()
        if not usv_id:
            QMessageBox.warning(self, '提示', '请先在「系统配置」页的「船舶测试」分组中选中要激励的 USV')
            return
        if not self.usv_manager.get_usv_info(usv_id):
            QMessageBox.warning(self, '提示', f'{usv_id} 尚未注册/连接，无法下发激励命令')
            return
        # 读取当前生效的电机死区基准（与 NMPC 下发路径 TrajectoryPlotWidget 保持一致）
        tp = getattr(self, 'trajectory_plot', None)
        base_pos = getattr(tp, 'base_positive', PWM_DEAD_POS)
        base_neg = getattr(tp, 'base_nagitive', PWM_DEAD_NEG)
        proto = ExcitationProtocol(base_positive=base_pos, base_nagitive=base_neg)
        bad = proto.validate()
        if bad:
            self._exc_log(f'警告：协议有 {len(bad)} 个采样点落入电机死区 {base_neg}~{base_pos}'
                          f'（首例 {bad[0]}），这些段电机不会响应，会污染辨识数据')
        reply = QMessageBox.question(
            self, '确认激励采集',
            f'将对 {usv_id} 执行 S0-S11 开环激励（共约 {proto.total_duration:.0f}s）。\n'
            f'期间直接下发原始 PWM，不使用控制率/制导率、不追踪领航点。\n'
            f'请确保水域空旷、人员远离；运行中再次点击按钮即可急停。\n\n是否开始？',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply != QMessageBox.Yes:
            return
        self.excitation_protocol = proto
        self.excitation_usv_id = usv_id
        self.excitation_start_time = time.monotonic()
        self.excitation_base_pos = base_pos
        self.excitation_base_neg = base_neg
        proto.start(self.excitation_start_time)
        self._exc_last_seg = None
        # 开始记录（数据在 _excitation_tick 中直接读动捕状态入库）
        self.is_recording = True
        self.data_processor.start_experiment('excitation')
        if hasattr(self.ui, 'bt_Record'):
            self.ui.bt_Record.setText('停止记录')
            self.ui.bt_Record.setStyleSheet('background-color: rgb(255, 0, 0);')
        self.excitation_running = True
        self.bt_excitation.setText('停止激励')
        self.excitation_timer = QTimer(self)
        self.excitation_timer.setInterval(100)   # 10Hz，与摇杆更新频率一致
        self.excitation_timer.timeout.connect(self._excitation_tick)
        self.excitation_timer.start()
        self._exc_log(f'{usv_id} S0-S11 激励开始，数据记录中...')

    def _excitation_tick(self):
        if not self.excitation_running:
            return
        now = time.monotonic()
        name, pwm_l, pwm_r, finished = self.excitation_protocol.tick(now)
        self.command_manager.send_control_command(self.excitation_usv_id, pwm_l, pwm_r)
        # 激励不走轨迹跟踪，usv_state_updated 回调不会触发，故在此直接读动捕状态入库
        try:
            st = self.motion_capture.get_usv_state(self.excitation_usv_id)   # [u, v, r, x, y, heading]
            bpos = getattr(self, 'excitation_base_pos', PWM_DEAD_POS)
            bneg = getattr(self, 'excitation_base_neg', PWM_DEAD_NEG)
            self.data_processor.collect_data(self.excitation_usv_id, {
                'x': st[3], 'y': st[4], 'heading': st[5],
                'u': st[0], 'v': st[1],
                'pwml': self._pwm_to_offset(pwm_l, bpos, bneg),
                'pwmr': self._pwm_to_offset(pwm_r, bpos, bneg),
            })
        except Exception:
            pass
        if name != self._exc_last_seg:
            self._exc_last_seg = name
            self._exc_log(f'[激励] {name}  L={pwm_l} R={pwm_r}  t={now - self.excitation_start_time:.1f}s')
        if finished:
            self._stop_excitation(aborted=self.excitation_protocol.aborted)

    def _stop_excitation(self, aborted):
        if self.excitation_timer is not None:
            self.excitation_timer.stop()
            self.excitation_timer = None
        usv_id = self.excitation_usv_id
        if usv_id:
            # 冗余下发停桨，防止丢包导致电机保持上一拍输出
            for _ in range(3):
                self.command_manager.send_control_command(usv_id, PWM_MID, PWM_MID)
        if self.excitation_protocol is not None:
            self.excitation_protocol.abort()
        rows = len(self.data_processor.get_data_buffer().get(usv_id, [])) if usv_id else 0
        if rows == 0:
            self._exc_log(f'{usv_id} 未采集到状态数据（动捕无数据或船未连接），本次不会生成文件')
        self.excitation_running = False
        self.excitation_usv_id = None
        self.excitation_start_time = None
        if getattr(self, 'bt_excitation', None) is not None:
            self.bt_excitation.setText('激励采集(S0-S11)')
        if getattr(self, 'is_recording', False):
            self.is_recording = False
            self.data_processor.stop_experiment()   # 自动保存到 data/data_时间戳.xlsx
            if hasattr(self.ui, 'bt_Record'):
                self.ui.bt_Record.setText('开始记录')
                self.ui.bt_Record.setStyleSheet('')
        self._exc_log('激励已' + ('急停' if aborted else '结束') +
                      (f'，共 {rows} 帧，已保存到 data/' if rows else '，无数据可保存'))

    def _exc_log(self, text):
        if hasattr(self.ui, 'USVsConnectState'):
            self.ui.USVsConnectState.appendPlainText(text)

    def select_identification_data(self):
        """选择数据按钮：从data目录选择Excel数据文件"""
        data_dir = Path(__file__).resolve().parent / 'data'
        path, _ = QFileDialog.getOpenFileName(
            self, '选择数据文件', str(data_dir), 'Excel 文件 (*.xlsx *.xls)')
        if path:
            self.ident_data_path = path
            self.ui.ql_CSV_path.setText(os.path.basename(path))
            self.ui.ql_CSV_path.setToolTip(path)

    def start_identification(self):
        """输出按钮：读取所选Excel并执行模型辨识，完成后在右侧绘图区显示结果"""
        if self.ident_running:
            return
        if not self.ident_data_path:
            QMessageBox.warning(self, '提示', '请先点击"选择数据"选择Excel数据文件')
            return
        try:
            start_row = int(self.ui.ql_Start_row.text().strip())
            n_rows = int(self.ui.ql_Row_count.text().strip())
            h_multi = int(self.ui.ql_H_multi.text().strip())
        except ValueError:
            QMessageBox.warning(self, '提示', '开始行/数据行/H_multi 必须为整数')
            return
        if start_row < 0 or n_rows < 10:
            QMessageBox.warning(self, '提示', '开始行需≥0，数据行需≥10')
            return
        if h_multi < 10:
            h_multi = 10

        cfg = {
            'path': self.ident_data_path,
            'start_row': start_row,
            'n_rows': n_rows,
            'filter_name': self.ui.Filter_Sel.currentText(),
            'optimizer_name': self.ui.ControlLaw_Sel_2.currentText(),
            'h_multi': h_multi,
        }
        self.ident_running = True
        self.ui.bt_Select_path.setEnabled(False)
        self.ui.bt_Output_path.setEnabled(False)
        self.ui.ql_Output_path.setText('辨识中...')
        self.ident_worker = IdentificationWorker(cfg)
        self.ident_worker.finished.connect(self._on_identification_finished)
        self.ident_worker.failed.connect(self._on_identification_failed)
        self.ident_thread = threading.Thread(target=self.ident_worker.run, daemon=True)
        self.ident_thread.start()

    def _set_identification_ui_enabled(self, enabled):
        self.ui.bt_Select_path.setEnabled(enabled)
        self.ui.bt_Output_path.setEnabled(enabled)

    def _on_identification_finished(self, result):
        self.ident_running = False
        self._set_identification_ui_enabled(True)
        try:
            self._draw_identification_result(result)
        except Exception as e:
            traceback.print_exc()   # 完整堆栈输出到控制台便于定位
            QMessageBox.warning(self, '绘图失败', f'辨识完成但绘图出错: {e}')
            return
        rmse = result['rmse']
        self.ui.ql_Output_path.setText(
            f"完成 loss={result['loss']:.3f} 轨迹RMSE={rmse['traj']:.3f}m")
        self.ui.ql_Output_path.setToolTip('\n'.join(result['equations']))
        self._show_identification_status(result)

    def _show_identification_status(self, result):
        """在模型辨识页左侧空白区显示辨识状态信息（对应 demo2 的 print 输出）"""
        if not hasattr(self, '_ident_status_label'):
            lbl = QLabel(self.ui.tb_Model_identification)
            lbl.setGeometry(20, 230, 300, 430)
            lbl.setFont(QFont('Microsoft YaHei', 11))
            lbl.setStyleSheet('color: black;')
            lbl.setAlignment(Qt.AlignLeft | Qt.AlignTop)
            lbl.setWordWrap(True)
            lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self._ident_status_label = lbl
        lines = list(result.get('status_lines', []))
        rmse = result['rmse']
        lines.append(f"RMSE: u={rmse['u']:.4f} v={rmse['v']:.4f} r={rmse['r']:.4f}\n"
                     f"      psi={rmse['psi']:.4f} 轨迹={rmse['traj']:.4f}m")
        self._ident_status_label.setText('\n\n'.join(lines))
        self._ident_status_label.show()

    def _on_identification_failed(self, msg):
        self.ident_running = False
        self._set_identification_ui_enabled(True)
        self.ui.ql_Output_path.setText('辨识失败')
        QMessageBox.critical(self, '辨识失败', msg)

    def _draw_identification_result(self, res):
        """在右侧绘图区绘制轨迹对比、u/v/r/psi对比，方程显示在底部QLabel"""
        gw = self.ident_plot
        gw.clear()
        # 紧凑布局：减小边距与间距，让图占更大空间
        gw.ci.layout.setContentsMargins(2, 2, 8, 2)
        gw.ci.layout.setHorizontalSpacing(8)
        gw.ci.layout.setVerticalSpacing(4)
        tick_font = QFont('Arial', 7)

        def _style(p):
            """缩小刻度与轴标签字体，给曲线留更多空间"""
            p.getAxis('bottom').setStyle(tickFont=tick_font)
            p.getAxis('left').setStyle(tickFont=tick_font)

        pen_meas = pg.mkPen(color='#1f77b4', width=2)
        pen_sim = pg.mkPen(color='#d62728', width=2, style=Qt.PenStyle.DashLine)

        # 轨迹对比
        p_traj = gw.addPlot(row=0, col=0, colspan=2, title='轨迹对比 (实际 vs 辨识模型)')
        p_traj.plot(res['x'], res['y'], pen=pen_meas, name='实际轨迹')
        p_traj.plot(res['x_sim'], res['y_sim'], pen=pen_sim, name='辨识模型')
        p_traj.setLabel('bottom', 'x', units='m', **{'font-size': '8pt'})
        p_traj.setLabel('left', 'y', units='m', **{'font-size': '8pt'})
        p_traj.setAspectLocked(True)
        p_traj.addLegend()
        p_traj.showGrid(x=True, y=True, alpha=0.3)
        _style(p_traj)

        # u v r psi du dv dr 时间对比 (2列布局)
        t = res['t']
        channels = [
            ('u (m/s)', res['u'], res['u_sim'], '实际', '开环仿真'),
            ('v (m/s)', res['v'], res['v_sim'], '实际', '开环仿真'),
            ('r (rad/s)', res['r'], res['r_sim'], '实际', '开环仿真'),
            ('psi (rad)', np.unwrap(res['psi']), np.unwrap(res['psi_sim']), '实际', '开环仿真'),
            ('du (m/s²)', res['du'], res['du_model'], '实际(差分)', '模型预测'),
            ('dv (m/s²)', res['dv'], res['dv_model'], '实际(差分)', '模型预测'),
            ('dr (rad/s²)', res['dr'], res['dr_model'], '实际(差分)', '模型预测'),
        ]
        for i, (label, meas, sim, name_m, name_s) in enumerate(channels):
            p = gw.addPlot(row=1 + i // 2, col=i % 2, title=label)
            p.plot(t, meas, pen=pen_meas, name=name_m)
            p.plot(t, sim, pen=pen_sim, name=name_s)
            p.setLabel('bottom', '时间', units='s', **{'font-size': '8pt'})
            p.addLegend()
            p.showGrid(x=True, y=True, alpha=0.3)
            _style(p)

        gw.ci.layout.setRowStretchFactor(0, 2)   # 降低轨迹图占比，放大各小图

        # 辨识的模型方程显示在dr图右侧的空白格
        eq_label = QLabel('\n'.join(res['equations']))
        eq_label.setFont(QFont('Consolas', 8))
        eq_label.setStyleSheet('color: black; padding: 4px;')
        eq_label.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        eq_label.setWordWrap(True)
        eq_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        eq_proxy = QGraphicsProxyWidget()
        eq_proxy.setWidget(eq_label)
        gw.addItem(eq_proxy, row=4, col=1)

    def connect_signals_slots(self):
        
        """连接信号和槽函数"""
        # 连接UDP模块的消息接收信号
        self.udp_comm.message_received.connect(self.handle_udp_message)
        
        # 连接UDP模块的心跳检测信号
        self.udp_comm.connection_status_changed.connect(self.handle_udp_heartbeat_status)
        
        # 连接无人船管理模块的信号
        self.usv_manager.usv_connected.connect(self.handle_usv_connected)
        self.usv_manager.usv_disconnected.connect(self.handle_usv_disconnected)
        
        # 连接命令管理模块的信号
        self.command_manager.command_sent.connect(self.handle_command_sent)
        
        # 连接数据处理模块的信号
        self.data_processor.data_collected.connect(self.handle_data_collected)
        
        # 连接数据记录按钮信号
        self.ui.bt_Record.clicked.connect(self.handle_record)

        # 连接模型辨识页按钮信号
        if hasattr(self.ui, 'bt_Select_path'):
            self.ui.bt_Select_path.clicked.connect(self.select_identification_data)
        if hasattr(self.ui, 'bt_Output_path'):
            self.ui.bt_Output_path.clicked.connect(self.start_identification)
        
        # 连接UI按钮信号
        self.ui.StartConnect.clicked.connect(self.start_udp_server)
        
        self.ui.StopConnect.clicked.connect(self.stop_udp_server)
        
        # 连接USV控制按钮信号
        self.ui.USV_Up.clicked.connect(lambda: self.send_control_command(1900, 1900))
        self.ui.USV_Down.clicked.connect(lambda: self.send_control_command(1100, 1100))
        self.ui.USV_Left.clicked.connect(lambda: self.send_control_command(1100, 1900))
        self.ui.USV_Right.clicked.connect(lambda: self.send_control_command(1900, 1100))
        self.ui.USV_Stop.clicked.connect(lambda: self.send_control_command(1500, 1500))
        self.ui.USV_Send.clicked.connect(lambda: self.send_control_command(self.ui.sb_PWML.value(), self.ui.sb_PWMR.value()))
        self.ui.bt_Set_Dead.clicked.connect(lambda: self.trajectory_plot.set_dead_zone(self.ui.sb_PWML.value(), self.ui.sb_PWMR.value()))
        # 连接OTA相关按钮信号
        self.ui.bt_USV_OTA.clicked.connect(self.send_ota_command)
        self.ui.bt_USV_Restart.clicked.connect(self.send_restart_command)
        self.ui.bt_USV_camera.clicked.connect(self.send_camera_command)
        self.ui.bt_Emergency_Stop.clicked.connect(self.send_emergency_stop_command)
        
        # 连接遥控按钮信号
        self.ui.bt_USV_Remote.clicked.connect(self.toggle_joystick_control)
        
        # 连接轨迹参数控件信号
        self.ui.cb_Trajectory_type.currentTextChanged.connect(self.update_trajectory_params)
        self.ui.sb_param_a.valueChanged.connect(self.update_trajectory_params)
        self.ui.sb_param_b.valueChanged.connect(self.update_trajectory_params)
        self.ui.sb_param_c.valueChanged.connect(self.update_trajectory_params)
        self.ui.sb_param_d.valueChanged.connect(self.update_trajectory_params)
        self.ui.sb_param_w.valueChanged.connect(self.update_trajectory_params)
        # form.ui中没有sb_param_speed控件时跳过连接，否则启动会报AttributeError
        if hasattr(self.ui, 'sb_param_speed'):
            self.ui.sb_param_speed.valueChanged.connect(self.update_trajectory_params)

        # 连接轨迹周期控制单选按钮信号
        self.ui.rb_Single_turn.toggled.connect(lambda checked: self.trajectory_plot.set_loop_type("single") if checked else None)
        self.ui.rb_Infinite_loop.toggled.connect(lambda checked: self.trajectory_plot.set_loop_type("infinite") if checked else None)
        
                
        # 连接轨迹绘制按钮信号
        self.ui.StartExpButton.clicked.connect(self.start_trajectory_drawing)
        self.ui.ResetCurveButton.clicked.connect(self.reset_trajectory_drawing)
        
        # 连接 trajectory_started 信号，自动处理按钮状态
        self.trajectory_plot.trajectory_started.connect(self.on_trajectory_status_changed)
        
        # 连接覆盖路径规划按钮信号
        self.ui.bt_set_coverage.clicked.connect(self.start_coverage_planning)
        self.ui.bt_clear_coverage.clicked.connect(self.clear_coverage_planning)

        # 连接打点航点（WTracking）按钮信号
        if hasattr(self.ui, 'bt_set_waypoints'):
            self.ui.bt_set_waypoints.clicked.connect(self.start_waypoint_picking)
        if hasattr(self.ui, 'bt_clear_waypoints'):
            self.ui.bt_clear_waypoints.clicked.connect(self.clear_waypoint_picking)

        # 连接避障障碍物按钮信号
        self.ui.bt_add_obstacle.clicked.connect(self.toggle_obstacle_placement)
        self.trajectory_plot.obstacle_position_selected.connect(self.add_obstacle_at)
        self.trajectory_plot.obstacle_placement_mode_changed.connect(
            self.update_obstacle_placement_button)
        self.ui.bt_clear_obstacles.clicked.connect(self.clear_obstacles)
        self.trajectory_plot.obstacles_changed.connect(self.update_obstacle_count)
        self.trajectory_plot.obstacle_removed.connect(
            lambda obs_id: self.ui.USVsConnectState.appendPlainText(f"已删除障碍物: {obs_id}"))
        self.trajectory_plot.obstacle_removed.connect(
            lambda obs_id:self.mocap_obstacle_checkbox.setChecked(False) if obs_id=='obs1' else None)
        self.ui.bt_add_obstacle.setToolTip("放置模式下左键添加；右键点击障碍物逐个删除；Esc结束放置")
        self.trajectory_plot.plot_widget.setToolTip("放置模式下左键添加障碍物；右键点击已有障碍物可单独删除（实验停止后）")
        self.static_algorithm_combo.currentIndexChanged.connect(self.change_static_algorithm)
        self.avoidance_checkbox.toggled.connect(self.change_avoidance_mode)
        self.trajectory_plot.trajectory_started.connect(self.on_static_run_status)
        self.static_log_button.clicked.connect(self.export_static_experiment)
        self.trajectory_plot.navigation_status.connect(self.show_static_algorithm_status)
        self.change_static_algorithm(self.static_algorithm_combo.currentIndex())
        self.change_avoidance_mode(self.avoidance_checkbox.isChecked())

        
        # 连接USV复选框与偏移量控件信号
        for i in range(1, 6):
            # 连接USV复选框信号
            cb_name = f'cb_USV_{i}'
            if hasattr(self.ui, cb_name):
                self.ui.__getattribute__(cb_name).toggled.connect(self.update_trajectory_params)
            
            # 连接USV偏移量输入框信号
            x_bias_name = f'sb_X_bias_{i}'
            y_bias_name = f'sb_Y_bias_{i}'
            interval_name = f'sb_Interval_Data_{i}'
            if hasattr(self.ui, x_bias_name):
                self.ui.__getattribute__(x_bias_name).valueChanged.connect(self.update_trajectory_params)
            if hasattr(self.ui, y_bias_name):
                self.ui.__getattribute__(y_bias_name).valueChanged.connect(self.update_trajectory_params)
            if hasattr(self.ui, interval_name):
                self.ui.__getattribute__(interval_name).valueChanged.connect(self.update_trajectory_params)
        
        # 连接切换控制控件信号
        if hasattr(self.ui, 'cb_exchange_control'):
            self.ui.cb_exchange_control.toggled.connect(self.update_trajectory_params)
        if hasattr(self.ui, 'sb_exchange_time'):
            self.ui.sb_exchange_time.valueChanged.connect(self.update_trajectory_params)
        if hasattr(self.ui, 'sb_trainsition_time'):
            self.ui.sb_trainsition_time.valueChanged.connect(self.update_trajectory_params)
        # 连接第二组偏置输入框信号（USV1~3切换）
        exchange_bias_names = ['sb_X_bias_11', 'sb_Y_bias_11', 'sb_X_bias_22', 'sb_Y_bias_22', 'sb_X_bias_33', 'sb_Y_bias_33']
        for bias_name in exchange_bias_names:
            if hasattr(self.ui, bias_name):
                self.ui.__getattribute__(bias_name).valueChanged.connect(self.update_trajectory_params)
        
        # 连接动力学仿真参数控件信号 - USV1~USV5的PID和MPC参数
        self.param_types = ['AngleKp', 'AngleKi', 'AngleKd', 'SpeedKp', 'SpeedKi', 'SpeedKd', 
                      'MpcQ', 'MpcR', 'MpcT', 'Mpca', 'BpkP', 'BpkV', 'BpkH', 'BpkR', 'BpkX', 'BpkY']
        
        # 加载USV控制参数的公共方法
        def load_control_params(usv_index, param_type=None):
            if hasattr(self, 'usv_manager'):
                usv_id = f'USV{usv_index}'
                
                # 构建参数字典
                param_dict = {}
                
                # 如果指定了参数类型，只加载该参数
                if param_type:
                    param_name = f'ql_{param_type}_Data_{usv_index}'
                    if hasattr(self.ui, param_name):
                        try:
                            # 获取参数值
                            param_value = float(getattr(self.ui, param_name).text() or '1.0')
                            
                            # 构建参数字典
                            if param_type.startswith('Angle'):
                                # PID角度参数
                                param_key = f'angle_{param_type[5:].lower()}'  # AngleKp -> angle_kp
                                param_dict[param_key] = param_value
                            elif param_type.startswith('Speed'):
                                # PID速度参数
                                param_key = f'speed_{param_type[5:].lower()}'  # SpeedKp -> speed_kp
                                param_dict[param_key] = param_value
                            elif param_type.startswith('Mpc'):
                                # MPC参数
                                param_key = f'mpc_{param_type[3:].lower()}'  # MpcQ -> mpc_q
                                param_dict[param_key] = param_value
                            elif param_type.startswith('Bp'):
                                # 反步法参数
                                param_key = f'bp_{param_type[2:].lower()}'  # BpkP -> bp_kp
                                param_dict[param_key] = param_value
                            
                            # 更新参数
                            self.usv_manager.update_control_params(usv_id, **param_dict)
                        except Exception as e:
                            print(f"Error updating parameter {param_type} for USV{usv_index}: {e}")
                else:
                    # 加载所有参数
                    for param_type in self.param_types:
                        param_name = f'ql_{param_type}_Data_{usv_index}'
                        if hasattr(self.ui, param_name):
                            try:
                                # 获取参数值
                                param_value = float(getattr(self.ui, param_name).text() or '1.0')
                                
                                # 构建参数字典
                                if param_type.startswith('Angle'):
                                    # PID角度参数
                                    param_key = f'angle_{param_type[5:].lower()}'
                                    param_dict[param_key] = param_value
                                elif param_type.startswith('Speed'):
                                    # PID速度参数
                                    param_key = f'speed_{param_type[5:].lower()}'
                                    param_dict[param_key] = param_value
                                elif param_type.startswith('Mpc'):
                                    # MPC参数
                                    param_key = f'mpc_{param_type[3:].lower()}'
                                    param_dict[param_key] = param_value
                                elif param_type.startswith('Bp'):
                                    # 反步法参数
                                    param_key = f'bp_{param_type[2:].lower()}'
                                    param_dict[param_key] = param_value
                            except Exception as e:
                                print(f"Error reloading parameter {param_type} for {usv_id}: {e}")
                    
                    # 更新所有参数
                    if param_dict:
                        self.usv_manager.update_control_params(usv_id, **param_dict)
        
        # 保存为实例方法，以便其他地方调用
        self.load_control_params = load_control_params
        
        # 创建一个参数更新的辅助函数
        def on_param_changed(usv_index, param_type):
            load_control_params(usv_index, param_type)
        
        # 为每个参数连接信号并初始化参数
        for usv_index in range(1, 6):
            for param_type in self.param_types:
                param_name = f'ql_{param_type}_Data_{usv_index}'
                if hasattr(self.ui, param_name):
                    # 使用lambda函数捕获usv_index和param_type
                    self.ui.__getattribute__(param_name).textChanged.connect(
                        lambda text, ui=usv_index, pt=param_type: on_param_changed(ui, pt)
                    )
                    # 初始化时加载参数
                    on_param_changed(usv_index, param_type)
        
        # 连接制导率和控制率选择信号
        self.ui.GuidenceLaw_Sel.currentTextChanged.connect(self.handle_guidance_law_changed)
        self.ui.ControlLaw_Sel.currentTextChanged.connect(self.handle_control_law_changed)
        self.usv_manager.set_law(self.ui.GuidenceLaw_Sel.currentText(), self.ui.ControlLaw_Sel.currentText())
        # 初始化实验类型
        self.ui.TestProject_Sel.currentTextChanged.connect(self.trajectory_plot.set_tracking_mode)
        # 初始化USV ID映射
        self.update_usv_mapping()
    
    def handle_guidance_law_changed(self, guidance_law):
        """
        处理制导率选择变化
        
        参数:
            guidance_law: 选择的制导率名称
        """
        print(f"选择的制导率: {guidance_law}")
        # 确保trajectory_plot已初始化并设置了制导率
        if hasattr(self, 'trajectory_plot') and hasattr(self.trajectory_plot, 'set_guidance_law'):
            self.trajectory_plot.set_guidance_law(guidance_law)
    
    def handle_control_law_changed(self, control_law):
        """
        处理控制率选择变化
        
        参数:
            control_law: 选择的控制率名称
        """
        print(f"选择的控制率: {control_law}")
        # 确保trajectory_plot已初始化并设置了控制率
        if hasattr(self, 'trajectory_plot') and hasattr(self.trajectory_plot, 'set_control_law'):
            self.trajectory_plot.set_control_law(control_law)
    
    def start_motion_capture(self):
        """启动动捕数据采集"""
        try:
            success = self.motion_capture.start()
            if success:
                self.ui.USVsConnectState.appendPlainText("动捕数据采集已启动")
            else:
                self.ui.USVsConnectState.appendPlainText("动捕数据采集启动失败")
        except Exception as e:
            self.ui.USVsConnectState.appendPlainText(f"启动动捕系统时出错: {e}")
    
    def stop_motion_capture(self):
        """停止动捕数据采集"""
        try:
            self.motion_capture.stop()
            self.ui.USVsConnectState.appendPlainText("动捕数据采集已停止")
        except Exception as e:
            self.ui.USVsConnectState.appendPlainText(f"停止动捕系统时出错: {e}")
    
    def toggle_joystick_control(self):
        """切换摇杆控制开关"""
        if getattr(self,'_live_pulse_active',False):
            self.stop_live_pulse('切换遥控入口，点动已取消');return
        if hasattr(self, 'joystick_active') and self.joystick_active:
            # 关闭摇杆控制
            self.joystick_manager.stop()
            self.joystick_active = False
            self.ui.bt_USV_Remote.setText("启动遥控")
            self.ui.USVsConnectState.appendPlainText("摇杆控制已关闭")
        else:
            # 启动摇杆控制
            if self.joystick_manager.start():
                self.joystick_active = True
                self.ui.bt_USV_Remote.setText("关闭遥控")
                self.ui.USVsConnectState.appendPlainText("摇杆控制已启动")
            else:
                # 检查是否是油门未归位导致的启动失败
                # 弹窗提示用户
                QMessageBox.warning(
                    self,
                    "遥控启动失败",
                    "油门未归位！请将油门杆拉至最低位置后再启动遥控。\n\n这是为了防止无人船意外飞车。",
                    QMessageBox.Ok
                )
                self.ui.USVsConnectState.appendPlainText("摇杆控制启动失败：油门未归位")
    
    
    def handle_rc_data(self, rc_data):
        """处理摇杆数据更新
        
        Args:
            rc_data: 摇杆数据字典
        """
        # 更新UI显示的RC值（如果有对应的显示控件）
        try:
            # 获取归一化后的值 (0~1)
            self.joystick_manager.get_rc_values()
            
            # 更新UI标签显示
            # 可以在此添加QLabel更新代码
            
        except Exception as e:
            print(f"更新RC数据显示失败: {e}")
    
    def handle_rc_connection(self, connected):
        """处理摇杆连接状态变化
        
        Args:
            connected: 是否已连接
        """
        if connected:
            self.ui.USVsConnectState.appendPlainText("遥控器已连接")
        else:
            self.ui.USVsConnectState.appendPlainText("遥控器已断开连接")
            if hasattr(self, 'joystick_active') and self.joystick_active:
                self.joystick_active = False
                self.ui.bt_USV_Remote.setText("启动遥控")
    
    def handle_joystick_command(self, pwm1, pwm2):
        """处理摇杆控制命令
        
        Args:
            pwm1: 第一个PWM值 (油门)
            pwm2: 第二个PWM值 (方向)
        """
        # 发送控制命令
        self.send_control_command(pwm1, pwm2)
    
    def start_trajectory_drawing(self):
        if not self.trajectory_plot.avoidance_enabled:
            return self._original_start_trajectory_drawing()
        """单船在线局部避障直接初始化，不预跑整圈。"""
        self.stop_live_pulse('切换到自动实验')
        if self.trajectory_plot.is_drawing:
            self.trajectory_plot.stop_drawing()
            if not self.ui.rb_Simulated_ship.isChecked():self.send_emergency_stop_command()
            return
        self.ui.StartExpButton.setEnabled(False)
        self.ui.StartExpButton.setText('正在初始化…')
        self.statusBar().showMessage('正在初始化控制器…')
        try:
            self._configure_experiment_start()
            self._start_trajectory_checked(configured=True)
        except Exception as error:
            self.trajectory_plot.stop_drawing()
            self.show_experiment_error('实验未启动：'+str(error))
        finally:
            self.ui.StartExpButton.setEnabled(True)

    def _configure_experiment_start(self):
        self.trajectory_plot.set_avoidance_enabled(self.avoidance_checkbox.isChecked())
        panel = getattr(self, 'standard_encounter_panel', None)
        if self.avoidance_checkbox.isChecked() and panel is not None and panel.active:
            panel.prepare_start()
        if self.avoidance_checkbox.isChecked() and self.dynamic_mode_checkbox.isChecked():
            if not self.ui.rb_Simulated_ship.isChecked():
                raise ValueError('动态避障目前只支持仿真，请选择“仿真”')
            if not self.trajectory_plot.dynamic_contacts:
                raise ValueError('请先点击“点击画布放置”，手动添加至少一个动态圆障碍')
        self.trajectory_plot.set_dynamic_avoidance(self.avoidance_checkbox.isChecked() and self.dynamic_mode_checkbox.isChecked())
        if (self.avoidance_checkbox.isChecked() and self.ui.rb_Real_ship.isChecked() and self.static_algorithm_combo.currentData() in ('dwa','corridor')
                and ((self.static_algorithm_combo.currentData()=='dwa' and self.trajectory_plot.traj_type=='椭圆') or
                     (self.trajectory_plot.traj_type in ('椭圆','8字形') and self.trajectory_plot.get_obstacles()))
                and self.ui.sb_param_speed.value()>.10):
            previous=self.ui.sb_param_speed.blockSignals(True)
            try:self.ui.sb_param_speed.setValue(.10)
            finally:self.ui.sb_param_speed.blockSignals(previous)
            self.trajectory_plot.desired_tracking_speed=.10
            self.trajectory_plot._compute_t_step()
        if self.avoidance_checkbox.isChecked():
            self.refresh_mocap_obstacle(strict=True)
        self.usv_manager.set_law(self.ui.GuidenceLaw_Sel.currentText(), self.ui.ControlLaw_Sel.currentText())
        self.trajectory_plot.set_tracking_mode(self.ui.TestProject_Sel.currentText())
        self.trajectory_plot.enable_dynamics(self.ui.rb_Simulated_ship.isChecked())

    def show_experiment_error(self, message):
        """错误同时显示在日志、状态栏和非模态提示中，不能只藏在日志页。"""
        self.ui.USVsConnectState.appendPlainText(str(message))
        if not self.ui.rb_Simulated_ship.isChecked():self.send_emergency_stop_command()
        self.statusBar().showMessage(str(message))
        self.ui.StartExpButton.setText('开始实验')
        if getattr(self,'_experiment_error_box',None) is not None:self._experiment_error_box.close()
        self._experiment_error_box=QMessageBox(QMessageBox.Critical,'实验未启动或已停止',str(message),QMessageBox.Ok,self)
        self._experiment_error_box.setAttribute(Qt.WA_DeleteOnClose)
        self._experiment_error_box.finished.connect(lambda *_:setattr(self,'_experiment_error_box',None))
        self._experiment_error_box.show()

    def _start_trajectory_checked(self, prepared_signature=None, configured=False):
        """完成初始化和几何检查后才显示开始成功。"""
        if not configured:
            self._configure_experiment_start()
        tracking_mode = self.ui.TestProject_Sel.currentText()
        
        # RTracking模式：设置返航点，且只用选中的测试USV
        if tracking_mode == 'RTracking':
            return_x = self.ui.sb_X_Return.value()
            return_y = self.ui.sb_Y_Return.value()
            self.trajectory_plot.set_return_point(return_x, return_y)
            # # 使用选中的测试USV进行返航
            # test_usv = self.get_selected_usv()
            # if test_usv:
            #     self.trajectory_plot.set_usvs({test_usv: (0.0, 0.0, 0.0)})
        
        self.trajectory_plot.start_drawing(prepared_signature=prepared_signature)
        self.ui.StartExpButton.setText("停止实验")
        self.ui.StartExpButton.setStyleSheet("background-color: rgb(255, 0, 0);")
        self.ui.USVsConnectState.appendPlainText("开始实验")
        runtime_note=''
        plot=self.trajectory_plot
        if plot.avoidance_enabled and plot.static_algorithm in ('dwa','corridor') and not plot.dynamics_enabled and plot.get_obstacles():
            source=plot._online_controller()
            build=getattr(source,'live_execution_parameters',{}).get('runtime_build')
            if build:runtime_note=(' | DWA紧凑绕障版：' if plot.static_algorithm=='dwa' else ' | LCCO实船版：')+build
        self.statusBar().showMessage(('避障运行中：'+self.static_algorithm_combo.currentText()+runtime_note)
                                     if plot.avoidance_enabled else '普通循迹运行中（避障未启用）')
        panel = getattr(self, 'standard_encounter_panel', None)
        if panel is not None and panel.active:
            panel.after_start()
    

    def reset_trajectory_drawing(self):
        """重置轨迹（连接ResetCurveButton）"""
        if hasattr(self, 'trajectory_plot'):
            self.trajectory_plot.clear_trajectory()
            self.ui.USVsConnectState.appendPlainText("轨迹已清除")
    
    def on_trajectory_status_changed(self, status):
        """轨迹状态变化回调"""
        if status == "stopped":
            self.ui.StartExpButton.setText("开始实验")
            self.ui.StartExpButton.setStyleSheet("background-color: rgb(255, 255, 255);")
            self.ui.USVsConnectState.appendPlainText("实验已停止")
    
    def start_coverage_planning(self):
        """开始覆盖路径规划（连接bt_set_coverage）"""
        if hasattr(self, 'trajectory_plot'):
            self.trajectory_plot.start_coverage_planning(self.ui.sb_Coverage_Interval.value(), self.ui.sb_Coverage_Angle.value(), self.ui.sb_Coverage_Speed.value())
            self.ui.USVsConnectState.appendPlainText("进入覆盖路径规划模式，请在地图上点击鼠标左键设置多边形顶点，点击鼠标右键结束并生成路径")
        
    def clear_coverage_planning(self):
        """清除覆盖路径规划（连接bt_clear_coverage）"""
        if hasattr(self, 'trajectory_plot'):
            self.trajectory_plot.clear_coverage_display()
            self.ui.USVsConnectState.appendPlainText("覆盖路径规划已清除")

    def start_waypoint_picking(self):
        """进入打点航点采集模式（连接bt_set_waypoints）"""
        if hasattr(self, 'trajectory_plot'):
            self.trajectory_plot.start_waypoint_picking()
            self.ui.USVsConnectState.appendPlainText(
                "进入打点航点模式：在地图上左键添加航点（至少2个），右键确认生成航线，Esc取消；实验类型选择WTracking后开始实验"
            )

    def clear_waypoint_picking(self):
        """清除打点航线（连接bt_clear_waypoints）"""
        if hasattr(self, 'trajectory_plot'):
            self.trajectory_plot.clear_manual_waypoints()
            self.ui.USVsConnectState.appendPlainText("打点航线已清除")

    def toggle_obstacle_placement(self):
        """打开或结束画布放置障碍物模式。"""
        if not hasattr(self, 'trajectory_plot'):
            return
        if self.trajectory_plot.is_drawing:
            return
        enabled = not self.trajectory_plot.obstacle_placement_mode
        self.trajectory_plot.set_obstacle_placement_mode(enabled)
        if enabled:
            self.ui.USVsConnectState.appendPlainText(
                "障碍物放置模式：左键添加，右键点击障碍物单独删除；按 Esc 或再次点击按钮退出")
        else:
            self.ui.USVsConnectState.appendPlainText("已结束障碍物放置")

    def update_obstacle_placement_button(self, enabled):
        """根据画布放置状态更新按钮提示。"""
        if enabled:
            self.ui.bt_add_obstacle.setText("完成放置")
            self.ui.bt_add_obstacle.setStyleSheet("background-color: #ffe08a;")
        else:
            self.ui.bt_add_obstacle.setText("点击画布放置")
            self.ui.bt_add_obstacle.setStyleSheet("")

    def add_obstacle_at(self, x, y):
        """按用户在轨迹画布上点击的位置添加障碍物。"""
        if not hasattr(self, 'trajectory_plot'):
            return
        if self.trajectory_plot.is_drawing:
            return
        shape_text = self.ui.cb_obs_shape.currentText()
        shape = 'circle' if shape_text == '圆形' else 'rectangle'
        radius = self.ui.sb_obs_radius.value()
        height = self.ui.sb_obs_height.value()
        if self.dynamic_mode_checkbox.isChecked():
            if not self.ui.rb_Simulated_ship.isChecked():
                self.show_experiment_error('动态圆障碍仅用于仿真，请先选择“仿真”')
                return
            if shape!='circle':
                self.show_experiment_error('动态障碍只支持圆形，请先将形状改为“圆形”')
                return
            try:contact=self.trajectory_plot.add_dynamic_obstacle(x,y,radius)
            except ValueError as error:
                self.show_experiment_error(str(error));return
            self.ui.USVsConnectState.appendPlainText(
                f'添加动态圆 {contact.obs_id}: 中心({x:.2f},{y:.2f}) 半径{radius:.2f}m，'
                f'速度{contact.speed:.3f}m/s，航向{contact.heading:.2f}rad')
            return
        if shape == 'circle':
            obs_id = self.trajectory_plot.add_obstacle('circle', x, y, radius=radius)
            self.ui.USVsConnectState.appendPlainText(
                f"添加圆形障碍物: 中心({x:.2f}, {y:.2f}) 半径={radius:.2f}m  ID={obs_id}")
        else:
            obs_id = self.trajectory_plot.add_obstacle(
                'rectangle', x, y, width=radius, height=height)
            self.ui.USVsConnectState.appendPlainText(
                f"添加矩形障碍物: 中心({x:.2f}, {y:.2f}) 宽={radius:.2f} 高={height:.2f}m  ID={obs_id}")

    def update_obstacle_count(self, count):
        self.ui.ql_obs_count.setText(f"当前障碍物: {count} 个")

    def clear_obstacles(self):
        """清除所有障碍物（连接bt_clear_obstacles）"""
        if hasattr(self, 'trajectory_plot'):
            if self.trajectory_plot.is_drawing:
                return
            self.mocap_obstacle_checkbox.setChecked(False)
            self.trajectory_plot.set_obstacle_placement_mode(False)
            self.trajectory_plot.clear_obstacles()
            self.ui.USVsConnectState.appendPlainText("已清除所有静态与动态障碍物")

    def change_vessel_selection_mode(self, enabled):
        enabled = bool(enabled and self.trajectory_plot.avoidance_enabled)
        if self.trajectory_plot.is_drawing:return
        buttons=self.single_vessel_group.buttons()
        chosen=self.single_vessel_group.checkedButton() or buttons[0]
        self.single_vessel_group.setExclusive(False)
        if enabled:
            for button in buttons:button.setChecked(button is chosen)
        self.single_vessel_group.setExclusive(enabled)
        self.trajectory_plot.set_single_vessel_mode(enabled)
        for i in range(1,6):
            for name in (f'sb_X_bias_{i}',f'sb_Y_bias_{i}',f'sb_Interval_Data_{i}'):
                getattr(self.ui,name).setEnabled(not enabled)
        self.ui.cb_exchange_control.setEnabled(not enabled)
        self.update_trajectory_params()

    def change_static_algorithm(self,index):
        """[静态三算法接口 2026-11-02] Never change an algorithm during a run."""
        key=self.static_algorithm_combo.itemData(index)
        try:
            self.trajectory_plot.set_static_algorithm(key)
        except ValueError as error:
            self.static_algorithm_combo.blockSignals(True)
            self.static_algorithm_combo.setCurrentIndex(self.static_algorithm_combo.findData(self.trajectory_plot.static_algorithm))
            self.static_algorithm_combo.blockSignals(False)
            self.statusBar().showMessage(str(error))

    def change_avoidance_mode(self, enabled):
        previous = self.trajectory_plot.avoidance_enabled
        if enabled and not previous:
            self._plain_selection_state = ([getattr(self.ui,f'cb_USV_{i}').isChecked() for i in range(1,6)],
                                           self.ui.cb_exchange_control.isChecked())
        try:
            panel = getattr(self, 'standard_encounter_panel', None)
            if not enabled and panel is not None and panel.active:
                panel.restore()
            self.trajectory_plot.set_avoidance_enabled(enabled)
        except ValueError as error:
            blocked = self.avoidance_checkbox.blockSignals(True)
            self.avoidance_checkbox.setChecked(self.trajectory_plot.avoidance_enabled)
            self.avoidance_checkbox.blockSignals(blocked)
            self.statusBar().showMessage(str(error))
            return
        self.command_manager.set_avoidance_enabled(enabled)
        self.motion_capture.avoidance_enabled = bool(enabled)
        self.usv_manager.avoidance_enabled = bool(enabled)
        self.single_vessel_mode_checkbox.setChecked(bool(enabled))
        self.change_vessel_selection_mode(bool(enabled))
        if not enabled and previous and hasattr(self, '_plain_selection_state'):
            boats, exchange = self._plain_selection_state
            for i, checked in enumerate(boats,1):
                button=getattr(self.ui,f'cb_USV_{i}')
                blocked=button.blockSignals(True);button.setChecked(checked);button.blockSignals(blocked)
            self.ui.cb_exchange_control.setChecked(exchange)
            self.update_trajectory_params()
        if hasattr(self, 'passive_pose_timer'):
            if enabled:self.passive_pose_timer.start()
            else:self.passive_pose_timer.stop()
        if not enabled:
            self.dynamic_mode_checkbox.setChecked(False)
            self.mocap_obstacle_checkbox.setChecked(False)
        self._update_avoidance_controls()
        self._passive_pose_status = None
        self.statusBar().showMessage('避障已启用，控制律保持独立选择' if enabled else '普通循迹模式：避障未启用')

    def _update_avoidance_controls(self):
        available = self.avoidance_checkbox.isChecked() and not self.trajectory_plot.is_drawing
        for widget in (self.static_algorithm_combo, self.dynamic_mode_checkbox, self.mocap_obstacle_checkbox,
                       self.static_log_button, self.ui.bt_add_obstacle, self.ui.bt_clear_obstacles,
                       self.ui.cb_obs_shape, self.ui.sb_obs_radius, self.ui.sb_obs_height,
                       self.single_vessel_mode_checkbox, self.live_pulse_button,
                       self.live_pulse_pwm, self.live_pulse_duration):
            widget.setEnabled(available)
        panel = getattr(self, 'standard_encounter_panel', None)
        if panel is not None:
            panel.encounter.setEnabled(available)
            panel.load_button.setEnabled(available)
            panel.curve.setEnabled(available and panel.encounter.currentData() != 'manual')

    def show_static_algorithm_status(self,message):
        """运行告警与导出结果保留在状态栏和日志，不在算法栏常驻说明。"""
        message=str(message)
        self.statusBar().showMessage(message)
        if message:self.ui.USVsConnectState.appendPlainText(message)

    def on_static_run_status(self,status):
        running=status=='started'
        self.avoidance_checkbox.setEnabled(not running)
        if not self.trajectory_plot.avoidance_enabled:
            self._update_avoidance_controls()
            return
        self.static_algorithm_combo.setEnabled(not running)
        self.dynamic_mode_checkbox.setEnabled(not running)
        self.static_log_button.setEnabled(not running)
        self.single_vessel_mode_checkbox.setEnabled(not running)
        self.mocap_obstacle_checkbox.setEnabled(not running)
        for button in self.single_vessel_group.buttons():button.setEnabled(not running)
        for widget in (self.ui.bt_add_obstacle, self.ui.bt_clear_obstacles,
                       self.ui.cb_obs_shape, self.ui.sb_obs_radius, self.ui.sb_obs_height):
            widget.setEnabled(not running)
        if running:
            self.trajectory_plot.set_obstacle_placement_mode(False)
        self._update_avoidance_controls()

    def export_static_experiment(self):
        if self.trajectory_plot.is_drawing:return
        path,_=QFileDialog.getSaveFileName(self,'导出静态实验日志','static_experiment.json','JSON (*.json)')
        if path:
            try:self.trajectory_plot.export_static_log(path);self.show_static_algorithm_status('已导出：'+path)
            except (OSError,ValueError,TypeError) as error:self.show_static_algorithm_status('导出失败：'+str(error))

    def _parse_usv_id(self, content):
        """解析USV ID消息"""
        if content.startswith("id:"):
            return content.split(":")[1]  # 格式：id:6789
        elif content in self.usv_mapping:
            return content  # 格式：6789
        return None
    
    def update_usv_mapping(self):
        """从界面动态读取USV ID配置"""
        usv_configs = {}
        try:
            # 简化的配置读取
            for i in range(1, 6):  # USV1-USV5  
                for j in range(1, 3):  # UUID1, UUID2
                    widget_name = f"USV{i}_UUID{j}"
                    if hasattr(self.ui, widget_name):
                        usv_id = getattr(self.ui, widget_name).text().strip()
                        if usv_id:
                            usv_configs[usv_id] = f"USV{i}"
            
            self.usv_mapping = usv_configs
            # 打印当前映射表用于调试
            if usv_configs:
                print(f"USV映射表已更新: {usv_configs}")
            
        except Exception as e:
            print(f"读取USV映射配置失败，使用默认配置: {e}")
            # 使用默认配置
            self.usv_mapping = {
                "7000": "USV1", "4373": "USV1",
                "9836": "USV2", "6463": "USV2", 
                "9839": "USV3", "9704": "USV3",
                "7589": "USV4", "7989": "USV4",
                "8000": "USV5", "8001": "USV5"
            }
                
    def handle_udp_message(self, message, ip, port):
        """处理接收到的UDP消息"""        
        if 'type' not in message or 'content' not in message:
            return False
        # 更新UI显示接收到的消息
        self.ui.USVsConnectState.appendPlainText(f"接收到来自 {ip}:{port} 的消息: {message}")
        type = message['type']
        content = message['content']
        if type == 0:
            self._handle_register_message(content, ip, port)
            return True
        elif type == 1:
            self._handle_status_message(content, ip, port)
            return True
        elif type == 2:
            # self._handle_control_message(content, ip)
            return True
        else:
            return False
    
    def _handle_register_message(self, content, ip, port):
        """处理注册消息"""
        # 动态更新USV映射配置（确保使用最新的UI配置）
        if not self._find_usv_id_by_ip(ip):
            self.update_usv_mapping()            
            # 处理无效端口，统一使用7020
            if port is None or port == 0 or port == '':
                port = 7020
            
            # 解析并注册USV ID
            id = content['id']
            esp_id = self._parse_usv_id(id)
            if esp_id:
                usv_id = self.usv_mapping.get(esp_id, esp_id)
                result = self.usv_manager.register_usv(usv_id, ip, port)
                return result

    def _handle_status_message(self, content, ip, port):
        """解析下位机回传的状态数据，并换算为实际电池电压。"""
        usv_id = self._find_usv_id_by_ip(ip)
        if not usv_id:
            self.ui.USVsConnectState.appendPlainText(f"收到 {ip} 的状态数据，但未找到对应USV")
            self._handle_register_message(content, ip, port)
            return True

        adc0 = int(content.get('adc0', 0))        
        adc_voltage = adc0 / self.adc_resolution * self.adc_reference_voltage
        battery_voltage = adc_voltage * self.battery_divider_ratio
        temperature = float(content.get('temperature', 0.0))
        led_left = int(content.get('led_left', 0))
        led_right = int(content.get('led_right', 0))
        led_text = f"({led_left}/{led_right})"

        self.usv_battery_data[usv_id] = {
            'adc0': adc0,
            'adc_voltage': adc_voltage,
            'battery': battery_voltage,
            'battery_voltage': battery_voltage,
            'temperature': temperature,
            'led_left': led_left,
            'led_right': led_right,
            'led': led_text
        }
        self.usv_battery_data[usv_id]['received_at']=time.time()
        try:
            reported=[float(content['pwml']),float(content['pwmr'])]
            if np.isfinite(reported).all():self.usv_battery_data[usv_id]['reported_pwm']=reported
        except (KeyError,ValueError,TypeError):pass

        self._update_battery_label(usv_id, battery_voltage)
        self._update_led_label(usv_id, led_text)
        self.ui.USVsConnectState.appendPlainText(
            f"{usv_id} ADC0={adc0:.0f}, ADC电压={adc_voltage:.2f}V, 电池电压={battery_voltage:.2f}V, 灯={led_text}"
        )
        return True


    def _find_usv_id_by_ip(self, ip):
        """根据下位机IP查找已经注册的USV编号。"""
        for usv_id, usv_info in self.usv_manager.get_all_usvs().items():
            if usv_info.get('ip') == ip:
                return usv_id
        return None

    def _update_battery_label(self, usv_id, battery_voltage):
        """直接刷新电池电压显示，避免等待下一帧动捕状态。"""
        usv_num = usv_id.replace("USV", "")
        label_name = f"ql_Battery_Data_{usv_num}"
        if hasattr(self.ui, label_name):
            getattr(self.ui, label_name).setText(f"{battery_voltage:.2f}")

    def _update_led_label(self, usv_id, led_text):
        """直接刷新左右灯状态显示。"""
        usv_num = usv_id.replace("USV", "")
        label_name = f"ql_LED_Data_{usv_num}"
        if hasattr(self.ui, label_name):
            getattr(self.ui, label_name).setText(led_text)
        
        
    def handle_usv_connected(self, usv_id, ip, port):
        """处理无人船连接事件"""
        # 更新UI显示无人船连接信息
        self.ui.USVsConnectState.appendPlainText(f"无人船 {usv_id} 已连接，IP: {ip}, 端口: {port}")
        
        # 更新无人船连接状态显示
        self.update_usv_connection_status(usv_id, True)
        
    def handle_usv_disconnected(self, usv_id):
        """处理无人船断开连接事件"""
        # 更新UI显示无人船断开连接信息
        self.ui.USVsConnectState.appendPlainText(f"无人船 {usv_id} 已断开连接")
        
        # 更新无人船连接状态显示
        self.update_usv_connection_status(usv_id, False)
        
    def handle_command_sent(self, usv_id, command, success):
        """处理命令发送事件"""
        if success:
            self.ui.USVsConnectState.appendPlainText(f"向无人船 {usv_id} 发送命令成功: {command}")
        else:
            self.ui.USVsConnectState.appendPlainText(f"向无人船 {usv_id} 发送命令失败: {command}")
    
    def handle_data_collected(self, usv_id, data):
        """处理数据采集事件"""
        # 更新UI显示采集到的数据
        self.ui.USVsConnectState.appendPlainText(f"采集到无人船 {usv_id} 的数据: {data}")
    
        
    def handle_motion_capture_status(self, usv_id, connected):
        """处理动捕连接状态变化，设置USV checkbox勾选状态"""
        if usv_id=='obs1':
            self.ui.cb_obs0.setChecked(connected)
            self.ui.cb_obs0.setToolTip('obs1 / Body_5；矿泉水瓶障碍定位')
            return
        # 获取对应的checkbox控件名称
        usv_num = usv_id.replace("USV", "")
        checkbox_name = f"cb_body{usv_num}"
        
        if hasattr(self.ui, checkbox_name):
            checkbox = getattr(self.ui, checkbox_name)
            checkbox.setChecked(connected)
        
        
    def handle_udp_heartbeat_status(self, usv_id, connected):
        """处理UDP心跳检测连接状态变化"""
        """处理动捕连接状态变化，设置USV checkbox勾选状态"""
        # usv_id现在传过来的是IP地址，需要根据IP地址找到对应的USV编号
        all_usvs = self.usv_manager.get_all_usvs()
        target_usv_id = None
        
        # 根据IP地址查找对应的USV
        for usv_key, usv_info in all_usvs.items():
            if usv_info.get('ip') == usv_id:
                target_usv_id = usv_key
                break
        
        if target_usv_id:
            # 获取对应的checkbox控件名称
            usv_num = target_usv_id.replace("USV", "")
            checkbox_name = f"cb_Status_USV{usv_num}"
            
            if hasattr(self.ui, checkbox_name):
                checkbox = getattr(self.ui, checkbox_name)
                checkbox.setChecked(connected)
                
            print(f"USV {target_usv_id} ({usv_id}) 连接状态: {'连接' if connected else '断开'}")
        else:
            print(f"未找到IP地址 {usv_id} 对应的USV记录")
        
    def generate_equation(self, traj_type, x_coeff, y_coeff, x_offset, y_offset, omega):
        if not self.trajectory_plot.avoidance_enabled:
            return self._clover_generate_equation(traj_type, x_coeff, y_coeff, x_offset, y_offset, omega)
        """根据轨迹类型和参数生成方程文本"""
        if traj_type in self.trajectory_plot.CLOVER_TYPES:
            return self._clover_generate_equation(traj_type, x_coeff, y_coeff, x_offset, y_offset, omega)
        a = round(x_coeff, 2)
        b = round(y_coeff, 2)
        c = round(x_offset, 2)
        d = round(y_offset, 2)
        w = round(omega, 3)# 保留3位小数
        
        if traj_type == '圆形':
            radius=round(y_coeff*.6,3)
            return f"x = {radius}·sin({w}t) + {c}, y = {radius}·cos({w}t) + {d}"
        elif traj_type == '椭圆':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·cos({w}t)/2 + {d}"
        elif traj_type == '8字形':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·sin({w}t)·cos({w}t) + {d}"
        elif traj_type == '螺旋线':
            return f"x = {a}·0.1t·cos({w}t) + {c}, y = {b}·0.1t·sin({w}t) + {d}"
        elif traj_type == 'SIN':
            return f"x = {b}·0.015t + {c}-1.5, y = {a}/10·sin(4·{w}·t) + {d}（池内终点停车）"
        elif traj_type == 'COS':
            return f"x = {b}·0.015t + {c}-1.5, y = {a}/10·cos(4·{w}·t) + {d}（池内终点停车）"
        elif traj_type == '自定义':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·cos({w}t) + {d}"
        else:
            return f"x = sin({w}t) + {c}, y = cos({w}t) + {d}"
    
    def update_trajectory_params(self):
        if not self.trajectory_plot.avoidance_enabled:
            return self._original_update_trajectory_params()
        """更新轨迹参数并传递给TrajectoryPlotWidget"""
        if hasattr(self, 'trajectory_plot'):
            traj_type = self.ui.cb_Trajectory_type.currentText() if hasattr(self.ui, 'cb_Trajectory_type') else '圆形'
            x_coeff = self.ui.sb_param_a.value() if hasattr(self.ui, 'sb_param_a') else 1.0
            y_coeff = self.ui.sb_param_b.value() if hasattr(self.ui, 'sb_param_b') else 1.0
            x_offset = self.ui.sb_param_c.value() if hasattr(self.ui, 'sb_param_c') else 0.0
            y_offset = self.ui.sb_param_d.value() if hasattr(self.ui, 'sb_param_d') else 0.0
            omega = self.ui.sb_param_w.value() if hasattr(self.ui, 'sb_param_w') else 1.0
            desired_speed = self.ui.sb_param_speed.value() if hasattr(self.ui, 'sb_param_speed') else 0.5
            
            # 获取当前选中的轨迹周期类型
            loop_type = "infinite"  # 默认无限圈
            if hasattr(self.ui, 'rb_Single_turn') and self.ui.rb_Single_turn.isChecked():
                loop_type = "single"
            elif hasattr(self.ui, 'rb_Infinite_loop') and self.ui.rb_Infinite_loop.isChecked():
                loop_type = "infinite"
            
            experiment_type = "simulated_ship" 
            if hasattr(self.ui, 'rb_Simulated_ship') and self.ui.rb_Simulated_ship.isChecked():
                experiment_type = "simulated_ship"
            elif hasattr(self.ui, 'rb_Real_ship') and self.ui.rb_Real_ship.isChecked():
                experiment_type = "real_ship"
            # 更新轨迹参数
            self.trajectory_plot.update_params(traj_type, x_coeff, y_coeff, x_offset, y_offset, omega, loop_type, experiment_type, desired_speed)
            
            # 检测USV复选框状态和偏移量
            usvs_config = {}
            for i in range(1, 6):
                # 检查复选框是否存在且被勾选
                cb_name = f'cb_USV_{i}'
                if hasattr(self.ui, cb_name) and self.ui.__getattribute__(cb_name).isChecked():
                    # 获取偏移量
                    x_bias_name = f'sb_X_bias_{i}'
                    y_bias_name = f'sb_Y_bias_{i}'
                    interval_name = f'sb_Interval_Data_{i}'
                    x_bias = self.ui.__getattribute__(x_bias_name).value() if hasattr(self.ui, x_bias_name) else 0.0
                    y_bias = self.ui.__getattribute__(y_bias_name).value() if hasattr(self.ui, y_bias_name) else 0.0
                    interval = self.ui.__getattribute__(interval_name).value() if hasattr(self.ui, interval_name) else 0.0
                    
                    # 添加到USV配置
                    usv_id = f'USV{i}'
                    usvs_config[usv_id] = (0.,0.,0.) if self.trajectory_plot.single_vessel_mode else (x_bias,y_bias,interval)
            
            # 设置USV配置
            # [启动/平滑 2026-10-27] 全部取消勾选也必须清空旧船队。
            self.trajectory_plot.set_usvs(usvs_config)
            
            # 传递切换控制参数
            exchange_enabled = (not self.trajectory_plot.single_vessel_mode and hasattr(self.ui, 'cb_exchange_control') and self.ui.cb_exchange_control.isChecked())
            exchange_time = self.ui.sb_exchange_time.value() if hasattr(self.ui, 'sb_exchange_time') else 0
            exchange_duration = self.ui.sb_trainsition_time.value() if hasattr(self.ui, 'sb_trainsition_time') else 0
            exchange_biases = {}
            exchange_biases_from = {}
            if exchange_enabled:
                exchange_mapping = {
                    'USV1': ('sb_X_bias_11', 'sb_Y_bias_11'),
                    'USV2': ('sb_X_bias_22', 'sb_Y_bias_22'),
                    'USV3': ('sb_X_bias_33', 'sb_Y_bias_33'),
                }
                original_mapping = {
                    'USV1': ('sb_X_bias_1', 'sb_Y_bias_1'),
                    'USV2': ('sb_X_bias_2', 'sb_Y_bias_2'),
                    'USV3': ('sb_X_bias_3', 'sb_Y_bias_3'),
                }
                for usv_id, (x_name, y_name) in exchange_mapping.items():
                    if hasattr(self.ui, x_name) and hasattr(self.ui, y_name):
                        x_bias = self.ui.__getattribute__(x_name).value()
                        y_bias = self.ui.__getattribute__(y_name).value()
                        exchange_biases[usv_id] = (x_bias, y_bias)
                for usv_id, (x_name, y_name) in original_mapping.items():
                    if hasattr(self.ui, x_name) and hasattr(self.ui, y_name):
                        x_bias = self.ui.__getattribute__(x_name).value()
                        y_bias = self.ui.__getattribute__(y_name).value()
                        exchange_biases_from[usv_id] = (x_bias, y_bias)
            self.trajectory_plot.set_exchange_control_params(exchange_enabled, exchange_time, exchange_biases, exchange_duration, exchange_biases_from)
            
            # 更新参数方程显示
            if hasattr(self.ui, 'ql_Equation'):
                equation_text = self.generate_equation(traj_type, x_coeff, y_coeff, x_offset, y_offset, omega)
                self.ui.ql_Equation.setText(equation_text)
    
    def start_udp_server(self):
        """启动UDP服务器"""
        if self.udp_comm.start_server():
            self.ui.USVsConnectState.appendPlainText("UDP服务器已启动，开始监听端口 7020")
            self.ui.StartConnect.setEnabled(False)
            self.ui.StopConnect.setEnabled(True)
        else:
            QMessageBox.critical(self, "错误", "启动UDP服务器失败")
            
    def stop_udp_server(self):
        """停止UDP服务器"""
        if self.udp_comm.stop_server():
            self.ui.USVsConnectState.appendPlainText("UDP服务器已停止")
            self.ui.StartConnect.setEnabled(True)
            self.ui.StopConnect.setEnabled(False)
        else:
            QMessageBox.critical(self, "错误", "停止UDP服务器失败")
            
    def send_control_command(self, pwm1, pwm2):
        if not self.trajectory_plot.avoidance_enabled:
            return self._original_send_control_command(pwm1, pwm2)
        """发送控制命令"""
        if getattr(self,'_live_pulse_active',False):
            self.stop_live_pulse('收到其他控制请求，点动已取消');return
        # 获取当前选中的无人船
        usv_id = self.get_selected_usv()
        if usv_id:
            self.command_manager.send_control_command(usv_id, pwm1, pwm2)
        else:
            QMessageBox.warning(self, "警告", "请先选择要控制的无人船")
            
    def send_ota_command(self):
        """发送OTA命令"""
        # 获取当前选中的无人船
        usv_id = self.get_selected_ota_usv()
        if usv_id:
            self.command_manager.send_ota_command(usv_id)
        else:
            QMessageBox.warning(self, "警告", "请先选择要OTA的无人船")
            
    def send_restart_command(self):
        """发送重启命令"""
        # 获取当前选中的无人船
        usv_id = self.get_selected_ota_usv()
        if usv_id:
            self.command_manager.send_restart_command(usv_id)
        else:
            QMessageBox.warning(self, "警告", "请先选择要重启的无人船")
            
    def send_camera_command(self):
        """发送相机命令"""
        # 获取当前选中的无人船
        usv_id = self.get_selected_ota_usv()
        if usv_id:
            self.command_manager.send_camera_command(usv_id)
        else:
            QMessageBox.warning(self, "警告", "请先选择要相机的无人船")
            
    def send_emergency_stop_command(self):
        if not self.trajectory_plot.avoidance_enabled:
            return self._original_send_emergency_stop_command()
        """发送紧急停止命令"""
        self.stop_live_pulse('紧急停止')
        if hasattr(self,'trajectory_plot'):self.trajectory_plot.stop_drawing()
        self.command_manager.disarm_live()
        self.command_manager.send_command_to_all("1500,1500")
        
            
    def get_selected_usv(self):
        """获取当前选中的测试无人船"""
        for i in range(1, 6):
            if getattr(self.ui, f'rb_Test_USV{i}').isChecked():
                return f"USV{i}"
        return None
        
    def get_selected_ota_usv(self):
        """获取当前选中的 OTA 无人船"""
        for i in range(1, 6):
            if getattr(self.ui, f'rb_OTA_USV{i}').isChecked():
                return f"USV{i}"
        return None
        
    def update_usv_connection_status(self, usv_id, connected):
        """更新无人船连接状态显示（使用颜色标记）"""
        # 提取USV编号（如"USV1" -> "1"）
        usv_num = usv_id.replace("USV", "")
        
        # 设置对应的 LineEdit 颜色样式
        for j in range(1, 3):
            widget_name = f"USV{usv_num}_UUID{j}"
            widget = getattr(self.ui, widget_name, None)
            if connected:
                # 连接状态：绿色背景
                widget.setStyleSheet("background-color: #90EE90; border: 2px solid #228B22;")
            else:
                # 断开状态：恢复默认样式
                widget.setStyleSheet("")

    def refresh_passive_pose_display(self):
        if not self.trajectory_plot.avoidance_enabled:
            return
        """Show measured pose while idle, without commands, fake PWM or experiment rows."""
        if self.trajectory_plot.is_drawing or getattr(self, 'excitation_running', False):return
        self.refresh_mocap_obstacle()
        mapping = self.motion_capture.get_usv_body_mapping()
        for usv_id, body in mapping.items():
            number = usv_id.replace('USV', '')
            fields = ('X', 'Y', 'u', 'v', 'Heading', 'Speed')
            try:
                sample = self.motion_capture.get_live_sample(usv_id, LIVE_POSE_MAX_AGE_S)
                u, v, r, x, y, heading = sample['state']
                values = (x, y, u, v, heading, float(np.hypot(u, v)))
                gap = float(hull_wall_clearance([x, y]))
                tooltip = (f'{usv_id} / body{body}；本机缓存龄期{sample["age_s"]:.3f}s；'
                           f'艏向{np.degrees(heading):.1f}°；r={r:.3f}rad/s；船体池壁净空{gap:.3f}m')
                status = (usv_id, True, gap >= NUMERICAL_CLEARANCE)
                message = (f'{usv_id}停桨定位监视：body{body}，'
                           + ('船位在池内' if status[2] else '当前船位不在池内安全范围；请勿启动'))
                if not self.trajectory_plot.avoidance_enabled:
                    tooltip = f'{usv_id} / body{body}；定位龄期{sample["age_s"]:.3f}s；避障未启用'
                    status = (usv_id, True, None)
                    message = f'{usv_id}定位正常；普通循迹模式（避障未启用）'
            except (ValueError, KeyError):
                values = None
                tooltip = f'{usv_id} / body{body}：尚无有效动捕数据或数据已过期'
                status = (usv_id, False, False)
                message = tooltip
            for i, field in enumerate(fields):
                label = getattr(self.ui, f'ql_{field}_Data_{number}', None)
                if label is not None:
                    label.setText(f'{values[i]:.2f}' if values is not None else 'NaN')
                    label.setToolTip(tooltip)
            indicator = getattr(self.ui, f'cb_body{number}', None)
            if indicator is not None:indicator.setChecked(values is not None)
            selected = getattr(self.ui, f'cb_USV_{number}', None)
            if (selected is not None and selected.isChecked() and status != self._passive_pose_status
                    and getattr(self, '_experiment_error_box', None) is None):
                self.statusBar().showMessage(message)
                self._passive_pose_status = status

    def refresh_mocap_obstacle(self, strict=False):
        """Idle-only binding: refresh layout without any propulsion command."""
        if not hasattr(self,'trajectory_plot') or self.trajectory_plot.is_drawing:return
        plot=self.trajectory_plot
        if not self.mocap_obstacle_checkbox.isChecked():
            if 'obs1' in plot.obstacles and hasattr(plot.obstacles['obs1'],'mocap_source'):
                plot.remove_obstacle('obs1')
            return
        if not self.ui.rb_Real_ship.isChecked():return
        try:
            sample=self.motion_capture.get_obstacle_sample('obs1',LIVE_POSE_MAX_AGE_S)
            plot.set_mocap_obstacle('obs1',sample)
            self.mocap_obstacle_checkbox.setText(f'动捕障碍 obs1（Body_5）X={sample["position"][0]:.3f} Y={sample["position"][1]:.3f}')
            self.ui.cb_obs0.setChecked(True)
        except ValueError as error:
            self.mocap_obstacle_checkbox.setText('动捕障碍 obs1（Body_5，定位不可用）')
            self.ui.cb_obs0.setChecked(False)
            if strict:raise
                
    def update_usv_state(self, usv_id, state):
        """更新无人船状态显示"""
        # 根据usv_id更新对应的状态显示
        usv_num = usv_id.replace("USV", "")
        state = state.copy()
        state.update(self.usv_battery_data.get(usv_id, {}))
        # 将原点坐标添加到state字典中
        state_with_origin = state.copy()  # 创建副本避免修改原始state
        state_with_origin['origin_lat'] = self.origin_lat
        state_with_origin['origin_lon'] = self.origin_lon
        state_with_origin['id'] = usv_id
        # 构造控件名称并更新状态显示
        try:
            # 更新基本状态信息
            id_label = getattr(self.ui, f"ql_TP_Data_{usv_num}")
            x_label = getattr(self.ui, f"ql_X_Data_{usv_num}")
            y_label = getattr(self.ui, f"ql_Y_Data_{usv_num}")
            u_label = getattr(self.ui, f"ql_u_Data_{usv_num}")
            v_label = getattr(self.ui, f"ql_v_Data_{usv_num}")
            heading_label = getattr(self.ui, f"ql_Heading_Data_{usv_num}")
            speed_label = getattr(self.ui, f"ql_Speed_Data_{usv_num}")
            battery_label = getattr(self.ui, f"ql_Battery_Data_{usv_num}")
            led_label = getattr(self.ui, f"ql_LED_Data_{usv_num}")
            pwml_label = getattr(self.ui, f"ql_PWML_Data_{usv_num}")
            pwmr_label = getattr(self.ui, f"ql_PWMR_Data_{usv_num}")
            desired_heading_label = getattr(self.ui, f"ql_Set_Angle_{usv_num}")
            desired_speed_label = getattr(self.ui, f"ql_Set_Speed_{usv_num}")

            # 更新显示
            id_label.setText(f"{state.get('temperature', 0.0):.2f}")  # 使用temperature作为温度显示
            x_label.setText(f"{state.get('x', 0.0):.2f}")
            y_label.setText(f"{state.get('y', 0.0):.2f}")
            u_label.setText(f"{state.get('u', 0.0):.2f}")
            v_label.setText(f"{state.get('v', 0.0):.2f}")
            heading_label.setText(f"{state.get('heading', 0.0):.2f}")
            speed_label.setText(f"{state.get('V', 0.0):.2f}")  # 使用V作为总速度显示
            battery_label.setText(f"{state.get('battery', 0.0):.2f}")  # 使用battery作为电池电量显示
            led_label.setText(state.get('led', '(0/0)'))
            pwml_label.setText(f"{state.get('pwml', 0.0):.2f}")  # 使用pwml作为左电机PWM显示
            pwmr_label.setText(f"{state.get('pwmr', 0.0):.2f}")  # 使用pwmr作为右电机PWM显示
            desired_heading_label.setText(f"{state.get('desired_heading', 0.0):.2f}")  # 使用desired_heading作为期望航向显示
            desired_speed_label.setText(f"{state.get('desired_speed', 0.0):.2f}")  # 使用desired_speed作为期望速度显示
            
            # 发布总线数据
            # self.sub.pubInfo("sense/boat", json.dumps(state_with_origin, ensure_ascii=False))
            
            # 当正在记录数据时，采集当前状态
            if hasattr(self, 'is_recording') and self.is_recording:
                self.data_processor.collect_data(usv_id, state)
                    
        except AttributeError as e:
            print(f"更新USV{usv_num}状态显示失败，控件不存在: {e}")
        except Exception as e:
            print(f"更新USV{usv_num}状态显示失败: {e}")
    
    def handle_record(self):
        """处理数据记录的开始和停止"""
        # 检查是否正在记录
        if not hasattr(self, 'is_recording'):
            self.is_recording = False
        
        if not self.is_recording:
            # 开始记录
            self.is_recording = True
            self.ui.bt_Record.setText("停止记录")
            self.ui.bt_Record.setStyleSheet("background-color: rgb(255, 0, 0);")
            self.ui.USVsConnectState.appendPlainText("开始记录数据")
            
            # 开始实验数据采集
            self.data_processor.start_experiment("manual_record")
        else:
            # 停止记录
            self.is_recording = False
            self.ui.bt_Record.setText("开始记录")
            self.ui.bt_Record.setStyleSheet("")
            self.ui.USVsConnectState.appendPlainText("停止记录数据")
            
            # 停止实验数据采集
            self.data_processor.stop_experiment()
    
    def resizeEvent(self, event):
        """窗口大小变化时的事件处理"""
        # 调用父类的resizeEvent方法
        super(MainWindow, self).resizeEvent(event)
        
        # 获取当前窗口大小
        current_width = self.width()
        current_height = self.height()
        
        # 计算缩放比例
        scale_x = current_width / self.original_width
        scale_y = current_height / self.original_height
        # 只允许缩小字体、不允许放大：窗口放大时字体同比放大会撑破按钮/标签等控件，
        # 在高DPI缩放下保存的窗口尺寸恢复后scale>1，导致控件显示不全
        scale = min(scale_x, scale_y, 1.0)  # 使用最小的缩放比例，保持宽高比
        
        # 计算新的字体大小
        new_font_size = max(8, int(self.original_font_size * scale))  # 确保字体大小不小于8
        
        # 更新所有组件的字体大小
        self.set_font_size_recursive(self.central_widget, new_font_size)
    
    def set_font_size_recursive(self, widget, font_size):
        """递归地设置所有子组件的字体大小"""
        # 检查widget是否具有font属性
        if hasattr(widget, 'font') and hasattr(widget, 'setFont'):
            # 设置当前组件的字体大小
            font = widget.font()
            font.setPointSize(font_size)
            widget.setFont(font)
        
        # 递归设置所有子组件的字体大小
        for child in widget.children():
            try:
                # 尝试获取子组件的children方法
                child.children()
                # 如果有children方法，说明是容器组件，递归设置
                self.set_font_size_recursive(child, font_size)
            except AttributeError:
                # 如果没有children方法，检查是否具有font属性
                if hasattr(child, 'font') and hasattr(child, 'setFont'):
                    font = child.font()
                    font.setPointSize(font_size)
                    child.setFont(font)


    def _on_terminal_control_failed(self, reason):
        self.ui.USVsConnectState.appendPlainText('NMPC停止：'+reason)
        if not self.ui.rb_Simulated_ship.isChecked():
            self.send_emergency_stop_command()

    def _clover_generate_equation(self, traj_type, x_coeff, y_coeff, x_offset, y_offset, omega):
        """根据轨迹类型和参数生成方程文本"""
        a = round(x_coeff, 2)
        b = round(y_coeff, 2)
        c = round(x_offset, 2)
        d = round(y_offset, 2)
        w = round(omega, 3)# 保留3位小数

        if traj_type in self.trajectory_plot.CLOVER_TYPES:
            ax, by, cx, cy, scale = self.trajectory_plot.clover_geometry()
            theta = f'{omega:g}t/2' if traj_type == '三叶草' else f'{omega:g}t'
            petals = 3 if traj_type == '三叶草' else 2
            return (f'θ={theta}; x={cx:.3f}+{ax:.3f}·cos({petals}θ)·cos(θ), '
                    f'y={cy:.3f}+{by:.3f}·cos({petals}θ)·sin(θ) [边界适配×{scale:.3f}]')
        elif traj_type == '圆形':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·cos({w}t) + {d}"
        elif traj_type == '椭圆':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·cos({w}t)/2 + {d}"
        elif traj_type == '8字形':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·sin({w}t)·cos({w}t) + {d}"
        elif traj_type == '螺旋线':
            return f"x = {a}·0.1t·cos({w}t) + {c}, y = {b}·0.1t·sin({w}t) + {d}"
        elif traj_type == 'SIN':
            return f"y = {a}/10·sin(4·{w}·t) + {c}, x = {b}·{w}·t + {d}-1.5"
        elif traj_type == 'COS':
            return f"y = {a}/10·cos(4·{w}·t) + {c}, x = {b}·{w}·t + {d}-1.5"
        elif traj_type == '自定义':
            return f"x = {a}·sin({w}t) + {c}, y = {b}·cos({w}t) + {d}"
        else:
            return f"x = sin({w}t) + {c}, y = cos({w}t) + {d}"

if __name__ == "__main__":
    # 高DPI适配：缩放取整策略改为PassThrough（严格按系统缩放比例、不取整），
    # 避免在125%/150%/175%等档位下控件与字体缩放不一致导致显示不全。
    # 必须在创建QApplication之前设置（API与环境变量双保险）。
    os.environ.setdefault("QT_ENABLE_HIGHDPI_SCALING", "1")
    os.environ.setdefault("QT_SCALE_FACTOR_ROUNDING_POLICY", "PassThrough")
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QApplication([])
    window = MainWindow()
    window.show()
    # 高缩放下窗口最小尺寸可能超过屏幕可用区域：收缩最小尺寸并适配屏幕（UI为全布局，会自动重排）
    screen = window.screen().availableGeometry()
    if screen.width() < 1289 or screen.height() < 746:
        window.setMinimumSize(min(1289, screen.width()), min(746, screen.height()))
        window.resize(min(window.width(), screen.width()),
                      min(window.height(), screen.height()))
    sys.exit(app.exec())
