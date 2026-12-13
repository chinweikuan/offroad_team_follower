"""The teacher's terrain map must be computed as the map from point clouds is (ADR 0018):
the same cells, map size and slope and step parameters."""

from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parent.parent / 'config'
SHARED = ('resolution', 'map_length_x', 'map_length_y', 'neighbor_cells', 'step_cells',
          'slope_window_cells', 'map_frame', 'robot_frame')
# Defaults in terrain_mapper.hpp's TerrainMapperParams, for keys terrain_map.yaml leaves out.
DEFAULTS = {'neighbor_cells': 2, 'step_cells': 1, 'slope_window_cells': 0}


def parameters(name: str, node: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text())[node]['ros__parameters']


def test_the_teacher_map_is_computed_as_the_terrain_map():
    camera = parameters('terrain_map.yaml', 'terrain_map_node')
    teacher = parameters('teacher_terrain_map.yaml', 'teacher_terrain_map_node')
    for key in SHARED:
        assert teacher[key] == camera.get(key, DEFAULTS.get(key)), key
