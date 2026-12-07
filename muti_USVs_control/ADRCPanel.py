"""Per-vessel Qt tuning controls using the retained ADRC defaults."""
from PySide6.QtWidgets import QWidget, QTabWidget, QFormLayout, QDoubleSpinBox
from USVController import ADRCController


class ADRCPanelMixin:
    ADRC_FIELDS = (
        ('SPEED_INPUT_GAIN', '速度通道输入增益', .000001, 10., 6),
        ('HEADING_INPUT_GAIN', '航向通道输入增益', .000001, 10., 6),
        ('SPEED_BANDWIDTH', '速度控制带宽', .01, 50., 3),
        ('SPEED_OBSERVER_BANDWIDTH', '速度观测带宽', .01, 50., 3),
        ('HEADING_BANDWIDTH', '航向控制带宽', .01, 50., 3),
        ('HEADING_OBSERVER_BANDWIDTH', '航向观测带宽', .01, 50., 3),
        ('MAX_TRACKED_SPEED', '目标速度上限 / m·s⁻¹', .01, 2., 3),
    )

    def _setup_adrc_controls(self):
        self.adrc_controls = {}
        for number in range(1, 6):
            parent = getattr(self.ui, f'ql_MpcQ_Data_{number}').parentWidget()
            while parent is not None and not isinstance(parent, QTabWidget):
                parent = parent.parentWidget()
            if parent is None:
                raise RuntimeError(f'USV{number}缺少控制器参数页')
            page = QWidget()
            form = QFormLayout(page)
            fields = self.adrc_controls[f'USV{number}'] = {}
            for attribute, label, low, high, decimals in self.ADRC_FIELDS:
                spin = QDoubleSpinBox()
                spin.setRange(low, high)
                spin.setDecimals(decimals)
                spin.setValue(getattr(ADRCController, attribute))
                spin.setSingleStep(.0001 if 'GAIN' in attribute else .1)
                spin.setObjectName(f'adrc_{attribute.lower()}_{number}')
                # Reuse the existing widget-based config persistence.
                setattr(self.ui, spin.objectName(), spin)
                fields[attribute] = spin
                form.addRow(label, spin)
                spin.valueChanged.connect(lambda _value, n=number:
                    self._apply_adrc_controls(f'USV{n}'))
            parent.addTab(page, 'ADRC')
        self.usv_manager.usv_connected.connect(lambda key, *_: self._apply_adrc_controls(key))

    def _apply_adrc_controls(self, usv_id):
        system = self.usv_manager.get_control_system(usv_id)
        if system is not None:
            for attribute, spin in self.adrc_controls.get(usv_id, {}).items():
                setattr(system.adrc, attribute, spin.value())
