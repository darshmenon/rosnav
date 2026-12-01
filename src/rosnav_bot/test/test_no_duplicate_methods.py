"""A method defined twice in one class silently shadows the first (frontier_explorer._robot_yaw was)."""
import ast
import glob
import os

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts')


def test_no_class_defines_a_method_twice():
    bad = []
    for f in sorted(glob.glob(os.path.join(_S, '*.py'))):
        tree = ast.parse(open(f, encoding='utf-8').read())
        for cls in (n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)):
            seen = {}
            for fn in (n for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))):
                decorated = bool(fn.decorator_list)       # property setters / overloads legitimately repeat a name
                if fn.name in seen and not decorated:
                    bad.append(f'{os.path.basename(f)}:{cls.name}.{fn.name} (line {seen[fn.name]} and {fn.lineno})')
                seen.setdefault(fn.name, fn.lineno)
    assert not bad, bad
