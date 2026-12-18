"""collision_spheres written back into a YAML file: that block replaced, the rest of the file kept.

cuRobo's robot configs are written by hand - comments, commented-out entries, flow-style lists,
their own indentation and number formats. A YAML dump would lose all of that, so only the
collision_spheres block is rewritten, and within it only what changed:

- the block is found with PyYAML's own parser (the positions of its nodes),
- a sphere that is still there unchanged keeps its lines as they were - with their comments,
  number formats and the blank lines after it; the same goes for each link's own line,
- a new or changed sphere is written in the style of its link's other spheres (indentation,
  quoted keys), a new link in the style of the first one,
- the new file is loaded again before it is written: it must read exactly as the old one, with
  only the new spheres in place of the old.
"""

import copy
import json
import math
import re
from typing import Any

import yaml

# {link: [{'center': [x, y, z], 'radius': r}, ...]} - cuRobo's collision_spheres, floats only.
Spheres = dict[str, list[dict[str, Any]]]

_PLAIN_KEY = re.compile(r'[A-Za-z_][A-Za-z0-9_.\-]*')
# Words YAML 1.1 (PyYAML) reads as something other than a string.
_YAML_WORDS = {'y', 'yes', 'n', 'no', 'true', 'false', 'on', 'off', 'null'}
_ITEM_PREFIX = re.compile(r'\s*-\s+')


def number(value: float) -> str:
    """A float the way PyYAML (cuRobo's loader) reads it back as exactly this float: its repr, or
    plain decimals where repr writes an exponent - PyYAML takes 1e-05 for a string."""
    text = repr(float(value))
    if 'e' in text or 'E' in text:
        text = f'{float(value):.12f}'.rstrip('0')
        if text.endswith('.'):
            text += '0'
    return text


def _key(name: str) -> str:
    if _PLAIN_KEY.fullmatch(name) and name.lower() not in _YAML_WORDS:
        return name
    return json.dumps(name)  # a double-quoted YAML string


def _sphere_key(sphere: dict) -> tuple:
    return (*map(float, sphere['center']), float(sphere['radius']))


def _same_spheres(a: Spheres, b: Spheres) -> bool:
    return list(a) == list(b) and all(
        len(a[link]) == len(b[link])
        and all(_sphere_key(x) == _sphere_key(y) for x, y in zip(a[link], b[link]))
        for link in a)


def _find(node: yaml.Node, path: tuple[str, ...]):
    """The (key, value) nodes at `path` in a composed document - of a key given twice the last
    one, which is what yaml.safe_load keeps."""
    found = None
    if isinstance(node, yaml.MappingNode):
        for key, value in node.value:
            if isinstance(key, yaml.ScalarNode) and key.value == path[0]:
                found = (key, value)
    if found is None or len(path) == 1:
        return found
    return _find(found[1], path[1:])


def _item_lines(sphere: dict, item_indent: int, quote: str, newline: str) -> list[str]:
    xyz = ', '.join(number(v) for v in sphere['center'])
    return [
        f'{" " * item_indent}- {quote}center{quote}: [{xyz}]{newline}',
        f'{" " * (item_indent + 2)}{quote}radius{quote}: {number(sphere["radius"])}{newline}',
    ]


def _link_lines(link: str, items: list, link_indent: int, item_indent: int, quote: str,
                newline: str) -> list[str]:
    if not items:
        return [f'{" " * link_indent}{_key(link)}: []{newline}']
    lines = [f'{" " * link_indent}{_key(link)}:{newline}']
    for sphere in items:
        lines += _item_lines(sphere, item_indent, quote, newline)
    return lines


def _old_link(lines: list[str], key: yaml.Node, items: yaml.Node, spheres: list | None,
              end: int) -> dict:
    """What of an old link can be taken over: its own line(s) up to the first sphere, and the
    lines of each sphere (up to the next one) - only where it is a plain block list of block
    mappings, '- center: ...'. `end` is the line after the link."""
    style = {'reuse': None, 'item_indent': key.start_mark.column + 2, 'quote': ''}
    if (not isinstance(items, yaml.SequenceNode) or items.flow_style or not items.value
            or spheres is None or len(spheres) != len(items.value)):
        return style
    style['item_indent'] = items.start_mark.column
    first_key = items.value[0].value[0][0] if isinstance(items.value[0], yaml.MappingNode) and items.value[0].value else None
    if first_key is not None and first_key.style in ('"', "'"):
        style['quote'] = first_key.style
    starts = []
    for item in items.value:
        prefix = lines[item.start_mark.line][:item.start_mark.column]
        if not isinstance(item, yaml.MappingNode) or item.flow_style or not _ITEM_PREFIX.fullmatch(prefix):
            return style
        starts.append(item.start_mark.line)
    ends = starts[1:] + [end]
    style['reuse'] = {
        'header': lines[key.start_mark.line:starts[0]],
        'items': [(_sphere_key(s), lines[a:b]) for s, a, b in zip(spheres, starts, ends)],
    }
    return style


def _merged_block(lines: list[str], value: yaml.MappingNode, old: Spheres, spheres: Spheres,
                  end: int, newline: str) -> list[str]:
    """The new block: old lines where a link or sphere is unchanged, new lines for the rest."""
    link_indent = value.value[0][0].start_mark.column
    old_links = {}
    for n, (key, items) in enumerate(value.value):
        link_end = value.value[n + 1][0].start_mark.line if n + 1 < len(value.value) else end
        old_links[key.value] = _old_link(lines, key, items, old.get(key.value), link_end)
    # A new link looks like the first old one that has spheres.
    default = next((s for s in old_links.values() if s['reuse']),
                   {'item_indent': link_indent + 2, 'quote': ''})

    block = []
    for link, items in spheres.items():
        style = old_links.get(link)
        reuse = style['reuse'] if style else None
        style = style or default
        if not reuse or not items:
            block += _link_lines(link, items, link_indent, style['item_indent'], style['quote'], newline)
            continue
        block += reuse['header']
        unused = list(reuse['items'])
        for sphere in items:
            match = next((i for i, (k, _) in enumerate(unused) if k == _sphere_key(sphere)), None)
            if match is None:
                block += _item_lines(sphere, style['item_indent'], style['quote'], newline)
            else:
                block += unused.pop(match)[1]
    return block


def _is_blank_or_comment(line: str) -> bool:
    stripped = line.strip()
    return not stripped or stripped.startswith('#')


def _key_line(line: str, key: yaml.Node, value: str, newline: str) -> str:
    """The key's line cut after the key itself, with `value` (or nothing) after the colon."""
    return f'{line[:key.end_mark.column]}:{" " + value if value else ""}{newline}'


def replace_spheres(text: str, path: tuple[str, ...], old: Spheres, spheres: Spheres) -> str:
    """`text` with the collision_spheres at `path` - `old`, as the file has them - replaced by
    `spheres`."""
    if _same_spheres(old, spheres):
        return text
    document = yaml.compose(text)
    found = _find(document, path) if document is not None else None
    if found is None:
        raise ValueError(f'{".".join(path)} steht nicht in der Datei.')
    key, value = found
    newline = '\r\n' if '\r\n' in text else '\n'
    lines = text.splitlines(keepends=True)
    if lines and not lines[-1].endswith(('\n', '\r')):
        lines[-1] += newline
    key_line, key_indent = key.start_mark.line, key.start_mark.column

    if isinstance(value, yaml.MappingNode) and not value.flow_style and value.value:
        # A block mapping: from its first link up to the line of the next key (its end mark is
        # where the next token starts), or to the end of the file.
        start = value.start_mark.line
        end = len(lines) if value.end_mark.index >= len(text) else value.end_mark.line
        # Blank lines and comments after the last sphere stay where they are: a commented-out
        # link at the end, the blank line before the next key.
        while end > start and _is_blank_or_comment(lines[end - 1]):
            end -= 1
        if not spheres:
            return ''.join(lines[:key_line] + [_key_line(lines[key_line], key, '{}', newline)] + lines[end:])
        return ''.join(lines[:start] + _merged_block(lines, value, old, spheres, end, newline) + lines[end:])

    # null, an empty value or a flow mapping: the key's line (and the lines a flow mapping runs
    # on) becomes the key alone, a new block follows.
    last = value.end_mark.line if isinstance(value, yaml.CollectionNode) else key_line
    if not spheres:
        new = [_key_line(lines[key_line], key, '{}', newline)]
    else:
        new = [_key_line(lines[key_line], key, '', newline)]
        for link, items in spheres.items():
            new += _link_lines(link, items, key_indent + 2, key_indent + 4, '', newline)
    return ''.join(lines[:key_line] + new + lines[last + 1:])


def _same(a: Any, b: Any) -> bool:
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    numbers = (int, float)
    if isinstance(a, numbers) and isinstance(b, numbers) and not isinstance(a, bool) and not isinstance(b, bool):
        return math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
    return a == b


def check(old_text: str, new_text: str, path: tuple[str, ...], spheres: Spheres) -> None:
    """Raises unless `new_text` loads as `old_text` with `spheres` at `path` - and nothing else changed."""
    if new_text == old_text:
        return
    expected = copy.deepcopy(yaml.safe_load(old_text))
    node = expected
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = spheres
    if not _same(yaml.safe_load(new_text), expected):
        raise RuntimeError(
            'Die neue Datei liest sich nicht wie die alte mit den neuen Sphären - nichts gespeichert.')
