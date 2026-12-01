"""Present original plot artifacts without refitting, scaling or interpolation."""
try:
    from .servoproject_profile import REVISION
except ImportError:
    from servoproject_profile import REVISION


def stage_plots(stage, bundle):
    if (not isinstance(bundle, dict) or bundle.get('schema') != 1
            or bundle.get('upstream_revision') != REVISION or bundle.get('stage') != stage):
        return []
    plots = []
    for plot in bundle.get('plots', []):
        grouped = {}
        for source in plot['series']:
            style = source.get('style', '')
            marker = any(c in style for c in '.ox+')
            points = marker and not any(c in style for c in '-:')
            dash = [5, 4] if '--' in style else [2, 3] if ':' in style else []
            key = (source['label'], points, tuple(dash))
            if key not in grouped:
                grouped[key] = dict(name=source['label'], x=[], y=[], points_only=points, dash=dash)
            series = grouped[key]
            if series['x']:
                series['x'].append(None); series['y'].append(None)
            series['x'].extend(source['x']); series['y'].extend(source['y'])
        plots.append(dict(title=plot['title'], x_unit=plot['x_unit'], y_unit=plot['y_unit'],
                          note=bundle.get('time_axis', ''), series=list(grouped.values())))
    return plots
