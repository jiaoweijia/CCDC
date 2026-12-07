"""Fixed dynamic encounters in the main UI, with reversible original settings."""
from copy import deepcopy
import time

from PySide6.QtCore import QObject, QTimer
from PySide6.QtWidgets import QComboBox, QFormLayout, QHBoxLayout, QLabel, QPushButton, QWidget

from DynamicScenarios import ENCOUNTERS, SCENES, configure_window


class StandardEncounterPanel(QObject):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.saved = None
        self.loaded = None
        self.awaiting_plan = False
        self.clock = QTimer(self)
        self.clock.setSingleShot(True)
        self.clock.timeout.connect(self.tick)

        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        self.encounter = QComboBox()
        self.encounter.addItem('原有场景（手动）', 'manual')
        for key, label in ENCOUNTERS.items():
            self.encounter.addItem(label, key)
        self.curve = QComboBox()
        for key, scene in SCENES.items():
            self.curve.addItem(scene['type'], key)
        self.load_button = QPushButton('加载场景')
        for widget in (self.encounter, self.curve, self.load_button):
            layout.addWidget(widget)
        form = window.ui.findChild(QFormLayout, 'formLayout_obstacle')
        form.insertRow(2, '标准会遇', row)
        self.note = QLabel('当前：原有场景。固定会遇使用本地演示预设，尚未进行整段实验验收；切回原有场景可恢复设置。')
        self.note.setWordWrap(True)
        form.insertRow(3, self.note)
        self.curve.setEnabled(False)
        self.encounter.currentIndexChanged.connect(self.selection_changed)
        self.load_button.clicked.connect(self.load)
        window.trajectory_plot.trajectory_started.connect(self.run_status)

    @property
    def active(self):
        return self.loaded is not None

    def selection_changed(self):
        self.curve.setEnabled(self.encounter.currentData() != 'manual'
                              and not self.window.trajectory_plot.is_drawing)

    def widgets(self):
        w = self.window
        names = ['rb_Real_ship', 'rb_Simulated_ship', 'ControlLaw_Sel',
                 'GuidenceLaw_Sel', 'TestProject_Sel', 'rb_Single_turn',
                 'rb_Infinite_loop', 'cb_Trajectory_type', 'cb_exchange_control',
                 'cb_obs_shape', 'sb_obs_radius', 'sb_obs_height']
        names += [f'sb_param_{key}' for key in ('a', 'b', 'c', 'd', 'w', 'speed')]
        names += [f'cb_USV_{i}' for i in range(1, 6)]
        names += [f'ql_{key}_Data_3' for key in ('MpcQ', 'MpcR', 'MpcT', 'Mpca')]
        result = {name: getattr(w.ui, name) for name in names}
        result.update(dynamic_mode=w.dynamic_mode_checkbox,
                      single_vessel=w.single_vessel_mode_checkbox,
                      mocap_obstacle=w.mocap_obstacle_checkbox,
                      avoidance_algorithm=w.static_algorithm_combo)
        return result

    @staticmethod
    def value(widget):
        for getter, setter in (('isChecked', 'setChecked'), ('currentText', 'setCurrentText'),
                               ('value', 'setValue'), ('text', 'setText')):
            if hasattr(widget, getter):
                return setter, getattr(widget, getter)()
        raise TypeError(type(widget).__name__)

    def snapshot(self):
        w = self.window
        plot = w.trajectory_plot
        widgets = self.widgets()
        enabled_widgets = list(widgets.values()) + [w.ui.bt_add_obstacle, w.ui.bt_clear_obstacles]
        return dict(values={key: self.value(widget) for key, widget in widgets.items()},
                    enabled=[(widget, widget.isEnabled()) for widget in enabled_widgets],
                    obstacles=deepcopy(plot.obstacles), contacts=deepcopy(plot.dynamic_contacts),
                    elapsed=plot.dynamic_elapsed_s, rng=deepcopy(plot._dynamic_rng.bit_generator.state),
                    dynamics=plot.dynamics_enabled, interval=plot.animation_interval,
                    controllers={f'USV{i}': {key: deepcopy(getattr(w.usv_manager.get_control_system(f'USV{i}').mpc, key))
                                 for key in ('N', 'Q', 'R', 'kT', 'a', 'motor_power')}
                                 for i in range(1, 6)
                                 if w.usv_manager.get_control_system(f'USV{i}') is not None})

    def remember_new_controller(self, control):
        if 'USV3' not in self.saved['controllers']:
            self.saved['controllers']['USV3'] = {
                name: deepcopy(getattr(control.mpc, name))
                for name in ('N', 'Q', 'R', 'kT', 'a', 'motor_power')}

    def original_config_values(self):
        if self.saved is None:
            return {}
        # Runtime controls added in Python are not part of the original config.
        return {name: str(value).lower() if isinstance(value, bool) else str(value)
                for name, (_, value) in self.saved['values'].items()
                if name not in ('dynamic_mode', 'single_vessel', 'mocap_obstacle', 'avoidance_algorithm')}

    def lock_profile(self):
        # Fixed profiles stay fixed until explicitly returning to the original scene.
        for name, widget in self.widgets().items():
            if name != 'avoidance_algorithm':
                widget.setEnabled(False)
        self.window.ui.bt_add_obstacle.setEnabled(False)
        self.window.ui.bt_clear_obstacles.setEnabled(False)

    def load(self):
        w = self.window
        if not w.avoidance_checkbox.isChecked():
            w.statusBar().showMessage('请先勾选“启用避障”，再加载会遇场景')
            return
        if w.trajectory_plot.is_drawing:
            w.statusBar().showMessage('请先停止实验，再切换场景')
            return
        encounter, curve = self.encounter.currentData(), self.curve.currentData()
        if encounter == 'manual':
            self.restore()
            return
        if (getattr(w, '_live_pulse_active', False) or getattr(w, 'joystick_active', False)
                or getattr(w, 'excitation_running', False)):
            w.statusBar().showMessage('请先停止点动、遥控和激励采集，再加载仿真场景')
            return
        try:
            if self.saved is None:
                self.saved = self.snapshot()
            configure_window(w, encounter, curve, self.remember_new_controller)
        except (ValueError, RuntimeError, OSError, TypeError) as error:
            self.restore()
            w.show_experiment_error('固定场景加载失败：' + str(error))
            return
        self.loaded = (encounter, curve)
        self.lock_profile()
        self.note.setText(f'已加载：{ENCOUNTERS[encounter]} · {SCENES[curve]["type"]}。'
                          '位置、速度、方向及仿真参数固定；选择算法后开始实验。')
        w.statusBar().showMessage(self.note.text())

    def restore(self):
        w = self.window
        plot = w.trajectory_plot
        if plot.is_drawing:
            raise ValueError('请先停止实验，再恢复原有场景')
        self.clock.stop()
        if self.saved is not None:
            saved = self.saved
            widgets = self.widgets()
            blockers = [(widget, widget.blockSignals(True)) for widget in widgets.values()]
            w.single_vessel_group.setExclusive(False)
            try:
                for name, (setter, value) in saved['values'].items():
                    getattr(widgets[name], setter)(value)
            finally:
                for widget, blocked in blockers:
                    widget.blockSignals(blocked)
            plot.clear_obstacles()
            w.change_vessel_selection_mode(w.single_vessel_mode_checkbox.isChecked())
            w.update_trajectory_params()
            plot.set_static_algorithm(w.static_algorithm_combo.currentData())
            w.usv_manager.set_law(w.ui.GuidenceLaw_Sel.currentText(), w.ui.ControlLaw_Sel.currentText())
            plot.enable_dynamics(saved['dynamics'])
            for key, params in saved['controllers'].items():
                for name, value in params.items():
                    setattr(w.usv_manager.get_control_system(key).mpc, name, deepcopy(value))
            plot.obstacles = deepcopy(saved['obstacles'])
            for obs_id, obstacle in plot.obstacles.items():
                plot._draw_obstacle_item(obs_id, obstacle)
            plot.configure_dynamic_obstacles(contacts=deepcopy(saved['contacts']))
            plot.set_dynamic_avoidance(w.dynamic_mode_checkbox.isChecked())
            plot.dynamic_elapsed_s = saved['elapsed']
            plot._dynamic_rng.bit_generator.state = deepcopy(saved['rng'])
            plot.animation_interval = saved['interval']
            plot.animation_timer.setInterval(saved['interval'])
            plot._refresh_dynamic_obstacle_plot()
            plot._obstacle_layout_changed()
            plot.clear_trajectory()
            for widget, enabled in saved['enabled']:
                widget.setEnabled(enabled)
        self.loaded = None
        self.saved = None
        self.encounter.setCurrentIndex(0)
        self.note.setText('当前：原有场景。原障碍物、船选择和参数已恢复；手动放置方式保持原样。')
        w.statusBar().showMessage(self.note.text())

    def prepare_start(self):
        # Repeated starts always use the exact same initial contact state.
        configure_window(self.window, *self.loaded)
        self.lock_profile()

    def after_start(self):
        self.window.trajectory_plot.animation_timer.stop()
        self.awaiting_plan = False
        self.clock.start(100)
        encounter, curve = self.loaded
        self.window.statusBar().showMessage(f'动态固定会遇运行中：{ENCOUNTERS[encounter]} · '
            f'{SCENES[curve]["type"]} · {self.window.static_algorithm_combo.currentText()}')

    def run_status(self, status):
        running = status == 'started'
        for widget in (self.encounter, self.curve, self.load_button):
            widget.setEnabled(not running)
        if not running:
            self.clock.stop()
            self.selection_changed()
        if self.active:
            self.lock_profile()
        self.window._update_avoidance_controls()

    def tick(self):
        plot = self.window.trajectory_plot
        if not self.active or not plot.is_drawing:
            return
        try:
            if not self.awaiting_plan:
                plot.update_trajevtory_tracking()
                if plot.dynamic_avoidance_enabled:
                    plot._refresh_dynamic_obstacle_plot()
                self.awaiting_plan = True
            if not plot.is_drawing:
                return
            worker = getattr(getattr(plot._online_controller(), '_corridor_planner', None), '_worker', None)
            if worker is not None and worker.pending:
                if time.perf_counter() - worker.started_at > 15.:
                    raise ValueError('动态局部规划等待超时')
                self.clock.start(5)
                return
            if worker is not None and worker.error:
                raise ValueError(worker.error)
            self.awaiting_plan = False
            self.clock.start(100)
        except (ValueError, RuntimeError) as error:
            plot.stop_drawing()
            self.window.show_experiment_error(str(error))
