"""Keep simulation layout names separate from driving missions."""
TRACKDRIVE_LAYOUTS = ('trackdrive', 'mppi_track', 'trackdrive_difficult') + tuple(
    f'trackdrive_{i}' for i in range(1, 6))


def mission_for_layout(layout):
    if layout in TRACKDRIVE_LAYOUTS:
        return 'trackdrive'
    if layout in ('acceleration', 'autocross', 'skidpad'):
        return layout
    raise ValueError(f'Unknown track layout or mission: {layout}')
