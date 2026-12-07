"""Pre-merge runtime paths, selected when the avoidance master switch is off."""
import math
import time
import numpy as np
from PySide6.QtWidgets import QMessageBox


def USVControlSystem(*args, **kwargs):
    from USVController import USVControlSystem as Implementation
    return Implementation(*args, **kwargs)



class OriginalMotionMixin:

    def _original_capture_loop(self):
        """动捕数据采集循环"""
        connection_states = {}  # 跟踪连接状态变化

        # 初始化连接状态
        for usv_id in self.usv_body_mapping.keys():
            connection_states[usv_id] = False

        while self.is_running and not self.avoidance_enabled:
            try:
                # 控制采集频率
                time.sleep(0.05)  # 10Hz采样率
                current_time = time.time()

                # 遍历所有USV对应的body
                for usv_id, body_id in self.usv_body_mapping.items():
                    try:
                        # 获取姿态数据
                        is_detected, x, y, z, heading = self.get_body_pose(body_id, self.frame_count)

                        if is_detected:
                            # 更新最后更新时间
                            self.last_update_time[usv_id] = current_time

                            # 缓存当前时刻数据
                            current_pose_data = {
                                'x': x, 'y': y, 'z': z, 'heading': heading,
                                'timestamp': current_time
                            }

                            # 计算速度分量
                            u, v, V, yaw_rate = 0.0, 0.0, 0.0, 0.0  # 首帧无速度

                            # 如果有前一时刻数据，计算速度
                            if usv_id in self.prev_pose_data:
                                prev_pose_data = self.prev_pose_data[usv_id]
                                dt = current_time - prev_pose_data['timestamp']

                                # 计算三方向速度分量
                                u, v, V = self.calculate_velocity(usv_id, current_pose_data, prev_pose_data, dt)

                                if 0.001 <= dt <= 0.5:
                                    delta_heading = math.atan2(
                                        math.sin(heading-prev_pose_data['heading']),
                                        math.cos(heading-prev_pose_data['heading']))
                                    yaw_rate = delta_heading / dt

                            self.velocity_data[usv_id] = {'u': u, 'v': v, 'V': V, 'r': yaw_rate}

                            # 缓存数据
                            self.latest_pose_data[usv_id] = current_pose_data

                            # 保存当前数据为下次计算使用
                            self.prev_pose_data[usv_id] = current_pose_data

                            # 只有在连接状态变化时才发射状态信号和打印
                            if not connection_states[usv_id]:
                                connection_states[usv_id] = True
                                self.connection_status_changed.emit(usv_id, True)
                                print(f"{usv_id}: pos({x:.3f}, {y:.3f}, {z:.3f}) heading({heading:.3f})")

                    except Exception as e:
                        pass  # 静默处理错误

                # 检查数据超时（超过2秒没更新数据）
                for usv_id in self.usv_body_mapping.keys():
                    last_update = self.last_update_time.get(usv_id, 0)
                    if current_time - last_update > 2.0:  # 超过2秒
                        if connection_states[usv_id]:
                            connection_states[usv_id] = False
                            self.connection_status_changed.emit(usv_id, False)

                self.frame_count += 1

                # 防止frame_count过大
                if self.frame_count > 1000000:
                    self.frame_count = 0

            except Exception as e:
                print(f"动捕采集循环错误: {e}")
                time.sleep(1)  # 出错时等待1秒再继续


    def _original_get_usv_state(self, usv_id):
        """获取指定USV的最新状态向量"""
        return [self.velocity_data[usv_id]['u'],
                self.velocity_data[usv_id]['v'],
                self.velocity_data[usv_id].get('r', 0.0),  # wrapped heading difference / measured dt
                self.latest_pose_data[usv_id]['x'],
                self.latest_pose_data[usv_id]['y'],
                self.latest_pose_data[usv_id]['heading'],
        ]



class OriginalManagerMixin:

    def _original_set_law(self, guidance_law='PP', control_law='NMPC'):#设置导航律（PP纯跟踪）和控制律（怎么算PWM）
        """设置无人船的导航律和控制律"""
        self.guidance_law = guidance_law
        self.control_law = control_law


    def _original_register_usv(self, usv_id, ip, port=7021):
        """注册无人船"""
        # 参数验证和端口处理
        if not all([usv_id, ip]):
            return False

        # 处理无效端口
        if port is None or port == 0 or port == '':
            port = 7021

        try:
            # 更新或添加无人船信息
            self.usvs[usv_id] = {'ip': ip, 'port': int(port)}

            # 创建或更新控制系统实例
            if usv_id not in self.control_systems:
                self.control_systems[usv_id] = USVControlSystem(usv_id, self.guidance_law, self.control_law)

            # 发射信号
            self.usv_connected.emit(usv_id, ip, port)
            return True

        except Exception:
            return False



class OriginalMainMixin:

    def _original_start_trajectory_drawing(self):
        """开始/停止绘制轨迹（连接StartExpButton）"""
        # 设置USV的制导率和控制率
        self.usv_manager.set_law(self.ui.GuidenceLaw_Sel.currentText(), self.ui.ControlLaw_Sel.currentText())
        tracking_mode = self.ui.TestProject_Sel.currentText()
        self.trajectory_plot.set_tracking_mode(tracking_mode)
        self.trajectory_plot.enable_dynamics(self.ui.rb_Simulated_ship.isChecked())

        # RTracking模式：设置返航点，且只用选中的测试USV
        if tracking_mode == 'RTracking':
            return_x = self.ui.sb_X_Return.value()
            return_y = self.ui.sb_Y_Return.value()
            self.trajectory_plot.set_return_point(return_x, return_y)
            # # 使用选中的测试USV进行返航
            # test_usv = self.get_selected_usv()
            # if test_usv:
            #     self.trajectory_plot.set_usvs({test_usv: (0.0, 0.0, 0.0)})

        if hasattr(self, 'trajectory_plot'):
            if self.trajectory_plot.is_drawing:
                # 如果正在绘制，则停止绘制
                self.trajectory_plot.stop_drawing()
                if not self.ui.rb_Simulated_ship.isChecked():
                    self.send_emergency_stop_command()
                self.ui.StartExpButton.setText("开始实验")
                self.ui.StartExpButton.setStyleSheet("background-color: rgb(255, 255, 255);")
                self.ui.USVsConnectState.appendPlainText("停止实验")
            else:
                self.trajectory_plot.start_drawing()
                self.ui.StartExpButton.setText("停止实验")
                self.ui.StartExpButton.setStyleSheet("background-color: rgb(255, 0, 0);")
                self.ui.USVsConnectState.appendPlainText("开始实验")


    def _original_update_trajectory_params(self):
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
                    usvs_config[usv_id] = (x_bias, y_bias, interval)

            # 设置USV配置
            if usvs_config:
                self.trajectory_plot.set_usvs(usvs_config)

            # 传递切换控制参数
            exchange_enabled = hasattr(self.ui, 'cb_exchange_control') and self.ui.cb_exchange_control.isChecked()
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

            if traj_type in self.trajectory_plot.CLOVER_TYPES:
                self.trajectory_plot._compute_t_step()
                self.trajectory_plot.draw_static_trajectory()
                if not self.trajectory_plot.is_drawing:
                    self.trajectory_plot.reset_trajectory()

            # 更新参数方程显示
            if hasattr(self.ui, 'ql_Equation'):
                equation_text = self.generate_equation(traj_type, x_coeff, y_coeff, x_offset, y_offset, omega)
                self.ui.ql_Equation.setText(equation_text)


    def _original_send_control_command(self, pwm1, pwm2):
        """发送控制命令"""
        # 获取当前选中的无人船
        usv_id = self.get_selected_usv()
        if usv_id:
            self.command_manager.send_control_command(usv_id, pwm1, pwm2)
        else:
            QMessageBox.warning(self, "警告", "请先选择要控制的无人船")


    def _original_send_emergency_stop_command(self):
        """发送紧急停止命令"""
        self.command_manager.send_command_to_all("1500,1500")
