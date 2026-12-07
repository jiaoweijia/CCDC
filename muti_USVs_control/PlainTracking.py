"""Pre-merge tracking, with no imported avoidance/runtime checks."""
import time
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QMessageBox, QApplication

class PlainTrackingMixin:

    def _start_plain_drawing(self):
        if self.is_drawing:
            return

        self._corner_states.clear()
        self.is_drawing = True
        self.current_t = 0.0

        # RTracking模式：返航模式，不需要轨迹曲线，只启动计时器
        if self.tracking_mode == 'RTracking':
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

            self.current_point_markers[usv_id].setData([x], [y])
            self.crosshair_markers[usv_id].setData([x], [y])

        self.animation_timer.start(self.animation_interval)  # 定时器间隔改为animation_interval毫秒

        self.experiment_start_time = time.time()

        self.trajectory_started.emit("started")


    def _plain_update_animation(self):
        if not self._terminal_is_active():
            return self._update_plain_animation()
        try:
            self._update_plain_animation()
        except (RuntimeError, ValueError) as exc:
            self.stop_drawing()
            self.terminal_status_label.setText('NMPC运行停止：'+str(exc))
            self.terminal_control_failed.emit(str(exc))


    def _update_plain_animation(self):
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
                self.update_path_tracking()
            else:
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
                self.update_waypoint_tracking()
            else:
                # 弹窗提示，还没有打点航线
                QMessageBox.warning(
                    self,
                    "打点航点启动失败",
                    "请先在“路径规划-打点航点”中打点并右键确认生成航线。",
                    QMessageBox.Ok
                )
                self.animation_timer.stop()
        elif self.tracking_mode == 'TTracking':
            self.update_trajevtory_tracking()
        elif self.tracking_mode == 'RTracking':
            self.update_return_tracking()


    def _update_plain_tracking(self):
        """
        更新轨迹跟踪状态
        """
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
            x_bias, y_bias = self.trajectory_bias(x_bias, y_bias)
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

            # 使用动力学仿真更新位置，传递预先计算的参考点和下一个参考点
            # 确保USV ID在激活列表中
            if usv_id in self.active_usvs and usv_id in self.usv_offsets:
                if self.dynamics_enabled is False:
                    usv_state = self.motion_capture.get_usv_state(usv_id)
                    # 直接传递参考点和下一个参考点，避免重复计算
                    result = self._control_with_terminal(usv_id, usv_reference_point, usv_next_reference_point, usv_state, obstacles=self.get_obstacles())
                    pwml = result['pwml']
                    pwmr = result['pwmr']
                    if pwml>0:
                        pwml = self.base_positive + pwml
                    elif pwml<0:
                        pwml = self.base_nagitive + pwml
                    if pwmr>0:
                        pwmr = self.base_positive + pwmr
                    elif pwmr<0:
                        pwmr = self.base_nagitive + pwmr
                    # self.command_manager.send_control_command(usv_id, pwmr, pwml)#原版du的Ts是正
                    self.command_manager.send_control_command(usv_id, pwml, pwmr)#后版du的Ts是负数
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

        # 增加时间步长
        self.current_t += self.t_step

        # 单圈模式下，当达到完整的2π周期时停止
        if self.loop_type == 'single' and self.omega_val != 0:
            # 计算当前累计角度
            current_angle = self.omega_val * self.current_t
            # 当累计角度达到或超过2π时停止
            if current_angle >= 2 * np.pi:
                self.stop_drawing()


    def _plain_update_path_tracking(self):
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
                current_state = self.motion_capture.get_usv_state(usv_id)
                result = self._control_with_terminal(usv_id, target_point, next_target_point, current_state, obstacles=self.get_obstacles())
                if result is not None:
                    pwml = result['pwml']
                    pwmr = result['pwmr']

                    # 应用死区
                    if pwml > 0:
                        pwml = self.base_positive + pwml
                    elif pwml < 0:
                        pwml = self.base_nagitive + pwml
                    if pwmr > 0:
                        pwmr = self.base_positive + pwmr
                    elif pwmr < 0:
                        pwmr = self.base_nagitive + pwmr

                    # 发送控制指令
                    self.command_manager.send_control_command(usv_id, pwml, pwmr)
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


    def _plain_update_return_tracking(self):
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
                current_state = self.motion_capture.get_usv_state(usv_id)
                result = self._control_with_terminal(usv_id, target_point, next_target, current_state, obstacles=self.get_obstacles())
                if result is not None:
                    pwml = result['pwml']
                    pwmr = result['pwmr']

                    # 应用死区
                    if pwml > 0:
                        pwml = self.base_positive + pwml  #正转中位加增量
                    elif pwml < 0:
                        pwml = self.base_nagitive + pwml
                    if pwmr > 0:
                        pwmr = self.base_positive + pwmr
                    elif pwmr < 0:
                        pwmr = self.base_nagitive + pwmr

                    # 发送控制指令
                    if self.command_manager is not None:
                        self.command_manager.send_control_command(usv_id, pwml, pwmr)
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


    def _plain_stop_drawing(self):
        self.is_drawing = False
        # self.current_paths = {}  # 存储每个USV的路径点
        self.current_waypoint_indices = {}  # 存储每个USV当前目标航迹点索引
        self.animation_timer.stop()

        self.trajectory_started.emit("stopped")

    def _plain_reset_trajectory(self):
        if self.is_drawing:
            self.stop_drawing()

        self.current_t = 0.0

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

    def _plain_set_usvs(self, usvs_config):
        """
        设置激活的USV及其偏移量
        参数:
            usvs_config: 字典，键为USV ID（如'USV1'），值为(x_bias, y_bias, interval)
        """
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

    def _plain_enable_dynamics(self, enabled):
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
                    if not self.usv_manager.is_usv_connected(usv_id):
                        # 使用默认IP和端口注册USV（仿真模式）
                        self.usv_manager.register_usv(usv_id, "127.0.0.1", 7020)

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

    def _plain_draw_static_trajectory(self):
        # 静态轨迹始终显示一个完整的2π周期，不受loop_type影响
        if self.omega_val != 0:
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
