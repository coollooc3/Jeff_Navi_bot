"""Build a task from stations that already exist in the simulation."""

from dataclasses import replace


def station_rows(stations):
    return [dict(name=item.waypoint.name, x=item.waypoint.x, y=item.waypoint.y,
                 yaw=item.waypoint.yaw, expected_id=item.expected_id, alternate_id=item.alternate_id)
            for item in stations]


def select_stations(catalog, route):
    """Accept ordered names and expected IDs while retaining the scene's poses."""
    if not isinstance(route, list) or not route:
        raise ValueError('请至少选择一个工位')
    stations = {station.waypoint.name: station for station in catalog}
    seen = set()
    task = []
    for row in route:
        if not isinstance(row, dict) or set(row) != {'name', 'expected_id'}:
            raise ValueError('任务单只接受工位名和预期编号')
        name, expected_id = row['name'], row['expected_id']
        if not isinstance(name, str) or name not in stations:
            raise ValueError('任务单有未配置的工位')
        if name in seen:
            raise ValueError(f'工位 {name} 重复出现')
        if type(expected_id) is not int or not 0 <= expected_id < 50:
            raise ValueError(f'工位 {name} 的预期编号须为 0 到 49 的整数')
        task.append(replace(stations[name], expected_id=expected_id))
        seen.add(name)
    return task
