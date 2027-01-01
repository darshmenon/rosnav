"""map_to_route_graph: PGM loading, GeoJSON output, component filtering, spacing (tiny synthetic maps)."""
import importlib.util
import os

import numpy as np
import pytest

pytest.importorskip('scipy')
pytest.importorskip('yaml')

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'map_to_route_graph.py')
_s = importlib.util.spec_from_file_location('map_to_route_graph', _p)
m = importlib.util.module_from_spec(_s)
_s.loader.exec_module(m)


def write_map(tmp_path, pixels, negate=0, comment=True, resolution=0.5, origin=(1.0, 2.0)):
    """pixels: 2-D uint8 array, top image row first (PGM order)."""
    h, w = pixels.shape
    header = b'P5\n' + (b'# made by test\n' if comment else b'') + f'{w} {h}\n255\n'.encode()
    (tmp_path / 'm.pgm').write_bytes(header + pixels.astype(np.uint8).tobytes())
    (tmp_path / 'm.yaml').write_text(
        f'image: m.pgm\nresolution: {resolution}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n'
        f'negate: {negate}\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'm.yaml')


def test_load_map_flips_rows_and_reads_metadata(tmp_path):
    px = np.full((3, 4), 254, dtype=np.uint8)   # all free
    px[0, 0] = 0                                # top-left pixel is a wall
    free, res, origin = m.load_map(write_map(tmp_path, px))
    assert free.shape == (3, 4)
    assert res == 0.5 and list(origin) == [1.0, 2.0]
    assert not free[2, 0]                       # row 0 is the bottom after the flip, so the wall is on the last row
    assert free[0, 0] and free.sum() == 11


def test_load_map_without_comment_line(tmp_path):
    free, _, _ = m.load_map(write_map(tmp_path, np.full((2, 2), 254, dtype=np.uint8), comment=False))
    assert free.all()


def test_load_map_negate_inverts_meaning(tmp_path):
    px = np.array([[0, 255]], dtype=np.uint8)
    normal, _, _ = m.load_map(write_map(tmp_path, px, negate=0))
    negated, _, _ = m.load_map(write_map(tmp_path, px, negate=1))
    assert list(normal[0]) == [False, True]
    assert list(negated[0]) == [True, False]


def test_load_map_rejects_non_binary_pgm(tmp_path):
    yaml_path = write_map(tmp_path, np.zeros((2, 2), dtype=np.uint8))
    (tmp_path / 'm.pgm').write_bytes(b'P2\n2 2\n255\n0 0 0 0\n')
    with pytest.raises(AssertionError):
        m.load_map(yaml_path)


def test_build_graph_node_positions_use_origin_and_resolution():
    free = np.ones((8, 8), dtype=bool)
    nodes, edges = m.build_graph(free, 0.5, (1.0, 2.0), clearance=0.5, spacing=2.0)
    # step = 4 cells; first candidate cell is (2, 2) -> x = 1.0 + 2.5*0.5
    assert nodes[0] == pytest.approx((2.25, 3.25))
    assert len(nodes) == 4 and len(edges) >= 3


def test_build_graph_large_clearance_gives_no_nodes():
    free = np.ones((4, 4), dtype=bool)
    nodes, edges = m.build_graph(free, 0.1, (0.0, 0.0), clearance=5.0, spacing=0.2)
    assert nodes == [] and edges == []


def test_largest_component_drops_isolated_nodes():
    nodes = [(0, 0), (1, 0), (2, 0), (9, 9)]
    edges = [(0, 1), (1, 2)]
    kept_nodes, kept_edges = m.largest_component(nodes, edges)
    assert kept_nodes == [(0, 0), (1, 0), (2, 0)]
    assert kept_edges == [(0, 1), (1, 2)]


def test_largest_component_picks_the_bigger_group_and_remaps():
    nodes = [(0, 0), (1, 0), (5, 5), (6, 5), (7, 5)]
    edges = [(0, 1), (2, 3), (3, 4)]
    kept_nodes, kept_edges = m.largest_component(nodes, edges)
    assert kept_nodes == [(5, 5), (6, 5), (7, 5)]
    assert kept_edges == [(0, 1), (1, 2)]


def test_to_geojson_points_and_bidirectional_lanes():
    nodes = [(0.0, 0.0), (1.0, 0.0)]
    g = m.to_geojson(nodes, [(0, 1)])
    assert g['type'] == 'FeatureCollection'
    feats = g['features']
    pts = [f for f in feats if f['geometry']['type'] == 'Point']
    lanes = [f for f in feats if f['geometry']['type'] == 'LineString']
    assert [f['properties']['id'] for f in pts] == [0, 1]
    assert len(lanes) == 2
    assert {(f['properties']['startid'], f['properties']['endid']) for f in lanes} == {(0, 1), (1, 0)}
    assert sorted(f['properties']['id'] for f in feats) == [0, 1, 2, 3]
