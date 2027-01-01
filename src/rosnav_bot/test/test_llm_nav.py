"""Pure helpers in llm_nav: JSON extraction, topic names, tool-call args, yaw."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs')
pytest.importorskip('rosnav_bot.action')
pytest.importorskip('rosnav_bot.srv')
pytest.importorskip('sounddevice')
pytest.importorskip('whisper')
import llm_nav  # noqa: E402


def test_extract_json_plain_object():
    assert llm_nav._extract_json('{"action": "dock"}') == {'action': 'dock'}


def test_extract_json_inside_chatty_text():
    text = 'Sure! Here you go:\n{"action": "goto", "x": 1.5}\nHope that helps.'
    assert llm_nav._extract_json(text) == {'action': 'goto', 'x': 1.5}


def test_extract_json_takes_first_block():
    assert llm_nav._extract_json('{"a": 1} then {"b": 2}') == {'a': 1}


def test_extract_json_none_when_missing_or_broken():
    assert llm_nav._extract_json('no braces here') is None
    assert llm_nav._extract_json('{not valid json}') is None
    assert llm_nav._extract_json('') is None


def test_topic_with_and_without_namespace():
    assert llm_nav._topic('', 'cmd_vel') == 'cmd_vel'
    assert llm_nav._topic(None, 'cmd_vel') == 'cmd_vel'
    assert llm_nav._topic('robot1', 'cmd_vel') == '/robot1/cmd_vel'


def test_topic_strips_slashes_and_spaces():
    assert llm_nav._topic(' /robot1/ ', 'odom') == '/robot1/odom'
    assert llm_nav._topic('/', 'odom') == 'odom'


def test_tool_args_dict_arguments():
    call = {'function': {'name': 'navigate', 'arguments': {'x': 1, 'y': 2}}}
    assert llm_nav._tool_args(call) == {'x': 1, 'y': 2}


def test_tool_args_json_string_arguments():
    call = {'function': {'arguments': '{"location": "kitchen"}'}}
    assert llm_nav._tool_args(call) == {'location': 'kitchen'}


def test_tool_args_flat_call_without_function_wrapper():
    assert llm_nav._tool_args({'arguments': {'a': 1}}) == {'a': 1}


@pytest.mark.parametrize('call', [
    {'function': {'arguments': '{broken'}},
    {'function': {'arguments': '[1, 2]'}},
    {'function': {'arguments': 5}},
    {'function': {}},
    {},
])
def test_tool_args_bad_input_gives_empty_dict(call):
    assert llm_nav._tool_args(call) == {}


def test_tool_args_empty_string_is_empty_dict():
    assert llm_nav._tool_args({'function': {'arguments': ''}}) == {}


def test_yaw_to_quat_degrees():
    z, w = llm_nav._yaw_to_quat(0.0)
    assert (z, w) == (0.0, 1.0)
    z, w = llm_nav._yaw_to_quat(180.0)
    assert z == pytest.approx(1.0) and w == pytest.approx(0.0, abs=1e-12)
    z, w = llm_nav._yaw_to_quat(90.0)
    assert z == pytest.approx(math.sqrt(0.5)) and w == pytest.approx(math.sqrt(0.5))
