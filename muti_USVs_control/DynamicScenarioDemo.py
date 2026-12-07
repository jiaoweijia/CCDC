"""Isolated, visible three-encounter demo. Never connects hardware or saves config."""
import argparse
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication,QWidget,QHBoxLayout,QComboBox,QPushButton,QFormLayout,QLabel,QTabWidget
from PySide6.QtGui import QFont,QFontDatabase
from MainWindow import MainWindow
from DynamicScenarios import ENCOUNTERS,SCENES,configure_window

ROOT=Path(__file__).resolve().parent


class DynamicScenarioWindow(MainWindow):
    enable_standard_encounters = False
    def start_motion_capture(self):pass
    def start_udp_server(self):pass
    def load_config(self):pass
    def save_config(self):pass

    def __init__(self,encounter='head_on',curve='ellipse',algorithm='apf'):
        super().__init__()
        self.avoidance_checkbox.setChecked(True)
        self.setWindowTitle('无人船动态三场景演示（独立仿真，不保存原配置）')
        self.ui.rb_Real_ship.setEnabled(False)
        self.ui.rb_Real_ship.setToolTip('此独立窗口仅用于仿真')
        self.passive_pose_timer.stop()
        form=self.ui.findChild(QFormLayout,'formLayout_obstacle')
        row=QWidget();layout=QHBoxLayout(row);layout.setContentsMargins(0,0,0,0)
        self.encounter_combo=QComboBox()
        for key,label in ENCOUNTERS.items():self.encounter_combo.addItem(label,key)
        self.curve_combo=QComboBox()
        for key,scene in SCENES.items():self.curve_combo.addItem(scene['type'],key)
        self.load_scene_button=QPushButton('加载场景')
        self.load_scene_button.setToolTip('加载本地演示预设并清空画面；尚未完成整段实验验收；不会修改原程序配置')
        for widget in (self.encounter_combo,self.curve_combo,self.load_scene_button):layout.addWidget(widget)
        form.insertRow(2,'标准会遇',row)
        self.scene_note=QLabel('选择会遇和轨迹 → 加载场景 → 选择避障算法 → 开始实验。')
        self.scene_note.setWordWrap(True);form.insertRow(3,self.scene_note)
        self.load_scene_button.clicked.connect(self.load_selected_scene)
        self._demo_clock=QTimer(self);self._demo_clock.setSingleShot(True)
        self._demo_clock.timeout.connect(self._demo_tick);self._awaiting_plan=False
        self.encounter_combo.setCurrentIndex(self.encounter_combo.findData(encounter))
        self.curve_combo.setCurrentIndex(self.curve_combo.findData(curve))
        self.static_algorithm_combo.setCurrentIndex(self.static_algorithm_combo.findData(algorithm))
        self.ui.tabWidget.setCurrentIndex(2)
        for tab in self.findChildren(QTabWidget):
            for i in range(tab.count()):
                if tab.tabText(i) in ('避障','MPC','USV3'):tab.setCurrentIndex(i)
        self.load_selected_scene()

    def load_selected_scene(self):
        try:
            contacts=configure_window(self,self.encounter_combo.currentData(),self.curve_combo.currentData())
        except (ValueError,OSError,TypeError) as error:
            self.statusBar().showMessage(str(error));return
        contact=contacts[0]
        label=f'{self.encounter_combo.currentText()} · {self.curve_combo.currentText()}'
        self.scene_note.setText(f'已加载：{label}。位置、速度和方向已固定，点击“开始实验”；停止后可切换场景。')
        self.statusBar().showMessage(f'已加载{label}，USV3单船仿真，等待开始')
        self.ui.USVsConnectState.appendPlainText(f'{label}: 圆心{contact.initial_position}，半径{contact.radius}m，速度{contact.speed}m/s，航向{contact.heading:.6f}rad')

    def _configure_experiment_start(self):
        if not self.ui.rb_Simulated_ship.isChecked():raise ValueError('此窗口仅支持仿真')
        return super()._configure_experiment_start()

    def _start_trajectory_checked(self,*args,**kwargs):
        result=super()._start_trajectory_checked(*args,**kwargs)
        self.trajectory_plot.animation_timer.stop()
        self._awaiting_plan=False;self._demo_clock.start(100)
        self.statusBar().showMessage('动态仿真运行中：'+self.encounter_combo.currentText()+' · '+self.curve_combo.currentText()+' · '+self.static_algorithm_combo.currentText())
        return result

    def on_static_run_status(self,status):
        super().on_static_run_status(status)
        if hasattr(self,'load_scene_button'):
            for widget in (self.load_scene_button,self.encounter_combo,self.curve_combo):widget.setEnabled(status!='started')
        if status!='started' and hasattr(self,'_demo_clock'):self._demo_clock.stop()

    def _demo_tick(self):
        plot=self.trajectory_plot
        if not plot.is_drawing:return
        try:
            if not self._awaiting_plan:
                plot.update_trajevtory_tracking()
                if plot.dynamic_avoidance_enabled:plot._refresh_dynamic_obstacle_plot()
                self._awaiting_plan=True
            worker=getattr(getattr(plot._online_controller(),'_corridor_planner',None),'_worker',None)
            if worker is not None and worker.pending:
                if time.perf_counter()-worker.started_at>15.:raise ValueError('动态局部规划等待超时')
                self._demo_clock.start(5);return
            if worker is not None and worker.error:raise ValueError(worker.error)
            self._awaiting_plan=False;self._demo_clock.start(100)
        except (ValueError,RuntimeError) as error:
            plot.stop_drawing();self.show_experiment_error(str(error))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--encounter',choices=ENCOUNTERS,default='head_on')
    parser.add_argument('--curve',choices=SCENES,default='ellipse')
    parser.add_argument('--algorithm',choices=('apf','dwa','corridor'),default='apf')
    args=parser.parse_args();os.chdir(ROOT)
    with patch('socket.socket',side_effect=RuntimeError('独立演示窗口禁止硬件网络连接')):
        app=QApplication.instance() or QApplication(sys.argv[:1])
        QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc');app.setFont(QFont('Microsoft YaHei',9))
        window=DynamicScenarioWindow(args.encounter,args.curve,args.algorithm)
        window.resize(1680,1000);window.show()
        return app.exec()


if __name__=='__main__':sys.exit(main())
