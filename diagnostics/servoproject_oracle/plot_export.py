"""Export the pinned original calibration plots without GTK or Matplotlib.

The original plotting methods build all series and reference lines. This sink
only records their plot calls; it never refits data, changes calibration status,
or replaces a device timestamp with a host timestamp.
"""
import ast
import copy
import math
from types import FunctionType, SimpleNamespace

import numpy as np

from . import calibration
from research.servoproject_sts.capture import SOURCES, source_tree


META = {
    'drive': {
        '6': ('Motor model response', 's', 'source position units/s'),
        '1': ('Inverse time constant over PWM', 'linearized source PWM', '1/s'),
        '2': ('PWM nonlinearity', 'source PWM', 'linearized source PWM'),
        '9': ('PWM fit diagnostics', 'source diagnostic coordinate', 'source diagnostic coordinate'),
        '7': ('Discrete speed decay', 'sample index', 'ratio'),
        '8': ('Discrete input gain', 'sample index', 'source velocity / source PWM'),
        '4': ('Cycle time error', 's', 's'),
        '5': ('Model error relative to source velocity scale', 's', '%'),
    },
    'rotor': {
        'primary': ('Rotor samples and compensation', 'source motor phase (2048/rev)', 'source drive units'),
        '1': ('Low-level error over motor phase', 'source motor phase (2048/rev)', 'source position units'),
        '2': ('Low-level error over time', 's', 'source position units'),
        '3': ('Recorded PWM control signal', 's', 'source PWM units'),
        '4': ('Rotor force branches', 'source motor phase (2048/rev)', 'source drive units'),
        '5': ('Rotor friction branches', 'source motor phase (2048/rev)', 'source drive units'),
    },
    'output_map': {
        'primary': ('Output encoder error and correction', 'output counts (4096/rev)', 'output counts (4096/rev)'),
    },
}

LABELS = {
    ('drive', '6'): ['Measured velocity', 'Predicted velocity', 'Measured velocity points', 'Zero error', 'Velocity error', 'Velocity error points'],
    ('drive', '1'): ['Fitted inverse time constant', 'Measured inverse time constant'],
    ('drive', '2'): ['Zero reference', 'Identity reference', 'PWM linearization curve', 'Measured linearization points', 'Friction reference'],
    ('drive', '4'): ['Cycle time error'],
    ('drive', '5'): ['Zero error', 'Normalized velocity error'],
    ('drive', '7'): ['Discrete speed decay'],
    ('drive', '8'): ['Discrete input gain'],
    ('drive', '9'): ['Source fit diagnostic 1', 'Source fit diagnostic 2', 'Source fit diagnostic 3'],
    ('rotor', '1'): ['Recorded low-level error'],
    ('rotor', '2'): ['Recorded low-level error'],
    ('rotor', '3'): ['Recorded source PWM'],
    ('output_map', 'primary'): ['Recorded encoder error', 'Calculated encoder correction'],
}


class _Canvas:
    def __init__(self, figure): self.figure = figure
    def set_size_request(self, *_): pass
    def mpl_connect(self, *_): pass
    def draw(self): pass


class _Figure:
    def __init__(self, identity):
        self.identity, self.title = str(identity), ''
        self.series, self.axes = [], []
        self.x_limits = self.y_limits = None

    def add_subplot(self):
        if not self.axes: self.axes.append(self)
        return self

    def get_axes(self): return self.axes
    def suptitle(self, title): self.title = title
    def set_xlim(self, low, high): self.x_limits = [float(low), float(high)]
    def set_ylim(self, low, high): self.y_limits = [float(low), float(high)]

    def plot(self, *args, **kwargs):
        self.add_subplot()
        if len(args) == 1 or len(args) == 2 and isinstance(args[1], str):
            y = np.asarray(args[0], dtype=float)
            x = np.arange(len(y), dtype=float)
            style = args[1] if len(args) == 2 else ''
        else:
            x, y = [np.asarray(values, dtype=float) for values in args[:2]]
            style = args[2] if len(args) == 3 else ''
        if x.ndim != 1 or y.ndim != 1 or len(x) != len(y):
            raise ValueError('The original plot produced unmatched one-dimensional series.')
        def numbers(values):
            return [float(n) if math.isfinite(n) else None for n in values]
        color = kwargs.get('color', None)
        # Color is only presentation. Leave named source formats intact, and
        # convert tuple RGBA to JSON-compatible arrays without changing values.
        series = dict(x=numbers(x), y=numbers(y), style=style,
                      color=list(color) if isinstance(color, tuple) else color,
                      alpha=kwargs.get('alpha', 1.0))
        self.series.append(series)
        return [SimpleNamespace(get_color=lambda: color or 'C0')]


class _Recorder:
    def __init__(self): self.figures = {}; self.current = None; self.anonymous = 0
    def figure(self, identity):
        self.current = self.figures.setdefault(str(identity), _Figure(identity))
        return self.current
    def Figure(self, **_):
        self.anonymous += 1
        return self.figure('primary' if self.anonymous == 1 else 'primary-'+str(self.anonymous))
    def plot(self, *args, **kwargs): return self.current.plot(*args, **kwargs)
    def xlim(self, *args): self.current.set_xlim(*args)
    def ylim(self, *args): self.current.set_ylim(*args)
    def show(self): pass


def _methods(kind, recorder):
    namespace = dict(np=np, plt=recorder, Figure=recorder.Figure, FigureCanvas=_Canvas)
    if kind == 'drive':
        source = calibration.load()  # Validates pinned source hashes.
        namespace = {**source.__dict__, **namespace}
        cls = source.SystemIdentificationObject
        methods = {}
        for name in ('plotServoSystemModel', 'showAdditionalDiagnosticPlots'):
            original = getattr(cls, name)
            methods[name] = FunctionType(original.__code__, namespace, name,
                                         original.__defaults__, original.__closure__)
        return methods, source.source
    filename, clsname = {
        'rotor': ('MotorCoggingTorque.py', 'CoggingTorqueCalibrationGenerator'),
        'output_map': ('OutputEncoder.py', 'OutputEncoderCalibrationGenerator'),
    }[kind]
    tree, path = source_tree(filename)  # Validates the unchanged source file.
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == clsname)
    names = ('plotGeneratedVector', 'showAdditionalDiagnosticPlots') if kind == 'rotor' else ('plotGeneratedVector',)
    selected = [node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name in names]
    exec(compile(ast.fix_missing_locations(ast.Module(body=copy.deepcopy(selected), type_ignores=[])), path, 'exec'), namespace)
    return {name: namespace[name] for name in names}, {filename: {'sha256': SOURCES[filename], 'methods': {
        node.name: [node.lineno, node.end_lineno] for node in selected}}}


def export_plots(kind, source_result):
    """Record original plot calls from an already fitted source result object.

    ``kind`` is drive, rotor or output_map. Every original point is retained,
    including duplicated marker/line layers, the output endpoint and zero/
    identity/friction references. Nonfinite chart points become JSON null gaps,
    never zero or invented interpolated measurements. This does not qualify a
    calibration or mean that a profile has been saved/applied.
    """
    if kind not in META: raise ValueError('Unsupported source plot stage.')
    recorder = _Recorder()
    methods, provenance = _methods(kind, recorder)
    if kind == 'drive':
        methods['plotServoSystemModel'](source_result, None)
        methods['showAdditionalDiagnosticPlots'](source_result, skipCallToShow=True)
    else:
        box = SimpleNamespace(add=lambda *_: None, show_all=lambda: None)
        methods['plotGeneratedVector'](source_result, box)
        if kind == 'rotor': methods['showAdditionalDiagnosticPlots'](source_result)
    plots = []
    for identity, fig in recorder.figures.items():
        if not fig.series: continue
        title, x_unit, y_unit = META[kind][identity]
        for i, series in enumerate(fig.series):
            labels = LABELS.get((kind, identity), [])
            series['label'] = labels[i] if i < len(labels) else 'Source series '+str(i+1)
            if kind == 'rotor' and identity in ('primary', '4', '5'):
                cloud_count = 2 * len(source_result.samplesList)
                if i < cloud_count:
                    series['label'] = 'Lower sample branch' if i % 2 == 0 else 'Upper sample branch'
                elif identity == 'primary':
                    # Source sorts samples by signal value, not a recorded
                    # rotation-direction flag. Do not invent direction labels.
                    curves = ['Previous lower curve', 'Previous upper curve'] if source_result.oldCogging is not None and source_result.oldFriction is not None else []
                    curves += ['Calculated lower curve', 'Calculated upper curve']
                    series['label'] = curves[i-cloud_count]
                elif identity == '4':
                    curves = ['Filtered lower branch', 'Filtered upper branch']
                    if source_result.oldCogging is not None: curves.append('Previous force map')
                    curves.append('Calculated force map')
                    series['label'] = curves[i-cloud_count]
                else:
                    curves = ['Previous friction map'] if source_result.oldFriction is not None else []
                    curves.append('Reduced friction map')
                    series['label'] = curves[i-cloud_count]
        plots.append(dict(id=f'servoproject-{kind}-{identity}', title=title,
                          source_title=fig.title, x_unit=x_unit, y_unit=y_unit,
                          x_limits=fig.x_limits, y_limits=fig.y_limits, series=fig.series))
    return dict(schema=1, upstream_revision=calibration.REVISION, stage=kind,
                source=provenance, plots=plots, accepted_for_hardware=False,
                time_axis=('Original analysis grid: sample index multiplied by the fitted dt. Individual device acquisition timestamps remain in the recording.'
                           if kind == 'drive' else 'Original recorded relative time is used for time-domain plots. Phase/angle plots retain source coordinates.'))
