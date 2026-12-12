import unittest
from dataclasses import dataclass
from types import SimpleNamespace

from task_route import select_stations


@dataclass(frozen=True)
class Station:
    waypoint: object
    expected_id: int


class TaskRouteTests(unittest.TestCase):
    def setUp(self):
        self.catalog = [Station(SimpleNamespace(name=name), marker) for name, marker in [('A', 5), ('B', 7), ('C', 11)]]

    def test_task_preserves_requested_order_without_modifying_scene(self):
        route = [{'name': 'C', 'expected_id': 11}, {'name': 'B', 'expected_id': 9}]
        task = select_stations(self.catalog, route)
        self.assertEqual([(item.waypoint.name, item.expected_id) for item in task], [('C', 11), ('B', 9)])
        self.assertIs(task[1].waypoint, self.catalog[1].waypoint)
        self.assertEqual(self.catalog[1].expected_id, 7)

    def test_rejects_invalid_routes(self):
        b = {'name': 'B', 'expected_id': 7}
        for route in (None, [], [b, b], [dict(b, x=99)], [dict(b, name='Z')],
                      [dict(b, expected_id=-1)], [dict(b, expected_id=50)], [dict(b, expected_id=True)]):
            with self.subTest(route=route), self.assertRaises(ValueError):
                select_stations(self.catalog, route)


if __name__ == '__main__':
    unittest.main()
