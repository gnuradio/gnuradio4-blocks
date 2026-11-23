#!/usr/bin/env python3
"""Migrate a saved flow graph across the renames and the setting moves of this repository.

1. The waveform frequency of gr::blocks::basic::SignalGenerator and
   gr::blocks::basic::FunctionGenerator moved off `frequency`, which is a reserved
   stream-tag key naming the stream's center frequency, and is now `tone_frequency`.
   A saved graph that names `frequency` on either block no longer reaches the
   waveform. Only those two blocks are touched: `frequency` on, say, a Soapy source
   is the center frequency and stays as it is.

2. Thirty-three families were registered under an alias that repeated a fixed
   template argument its name already stated, so the alias key carried that
   argument: gr::blocks::math::Add<float32, std::plus<float32>> where a file writes
   Add<float32>. Those alias keys now expand over the value type alone, so every
   argument after the first is dropped:

     gr::blocks::basic::SchmittTrigger                        gr::blocks::math::Add
     gr::blocks::basic::SchmittTriggerBasic                   gr::blocks::math::AddConst
     gr::blocks::basic::SchmittTriggerNoInterpolation         gr::blocks::math::Divide
     gr::blocks::basic::SchmittTriggerPolynomial              gr::blocks::math::DivideConst
     gr::blocks::basic::StreamFilter                          gr::blocks::math::Multiply
     gr::blocks::basic::StreamToDataSet                       gr::blocks::math::MultiplyConst
     gr::blocks::electrical::SinglePhasePowerFactorCalculator gr::blocks::math::Subtract
     gr::blocks::electrical::SinglePhasePowerMetrics          gr::blocks::math::SubtractConst
     gr::blocks::electrical::ThreePhasePowerFactorCalculator  gr::blocks::sdr::SoapyDualSink
     gr::blocks::electrical::ThreePhasePowerMetrics           gr::blocks::sdr::SoapyDualSource
     gr::blocks::electrical::ThreePhaseSystemUnbalanceCalculator gr::blocks::sdr::SoapyQuadSink
     gr::blocks::electrical::TwoPhaseSystemUnbalanceCalculator gr::blocks::sdr::SoapySink
     gr::blocks::filter::FrequencyEstimatorFrequencyDomainDecimating gr::blocks::sdr::SoapySource
     gr::blocks::filter::FrequencyEstimatorTimeDomainDecimating  gr::blocks::testing::ConsoleDebugSink
     gr::blocks::filter::IQDemodulator                        gr::blocks::testing::ImChartMonitor
     gr::blocks::testing::TagMonitor                          gr::blocks::testing::TagSink
     gr::blocks::testing::TagSource

   Nothing about the C++ types changed, so each block's primary key -- the
   expansion an alias resolves to -- is what it was: a graph naming the expansion
   needs no migration. Neither do gr::blocks::filter::BasicFilter,
   BasicDecimatingFilter or the four IirFilterDirectForm* names, which only gained
   keys beside their unchanged expansions.

3. The settings keep no contexts, and the loader refuses a graph file whose
   block holds a `ctx_parameters` list that is not empty, naming the block.
   gr::blocks::basic::FunctionGenerator holds the segments of
   its waveform in its `segments` setting, a map from a segment's name to the
   settings of the segment, and its `segment` setting selects one. Each context
   of the block's `ctx_parameters` becomes a segment of that name, and the block
   couples `segment` to the gr:context tag key, so a timing event that names a
   context selects that segment. A context with an empty name held the block's
   own values: its keys go to `parameters` where that does not name them
   already. The keys the block does not have are dropped, wherever they stand:
   signal_trigger, trigger_name, trigger_time, trigger_offset, trigger_meta_info
   and context. The `time` of a context is dropped as well, since a segment
   applies when it is selected. A segment holds the waveform's settings alone; a
   context's other keys, which the writer saves with every context, are dropped.
   A timing event that names the segment in force
   again restarts nothing, where a context named again restarted its waveform;
   the block's `trigger` setting restarts it, and a graph that needs the restart
   couples `trigger` to a tag key whose tag carries true. The tool cannot tell
   which events meant a restart, so it adds no such coupling, and prints one line
   per migrated FunctionGenerator that says so. A `parameters` entry written as
   a one-line flow map is read as its entries where a step changes one of them,
   on any block; such a map with quotes, nested braces or a `#` within its braces
   is refused, naming its line, and nothing is written, as is one that runs over more than
   one line or opens on the line after its key, and an item written as a flow
   map that names a block a step changes. A `ctx_parameters` list in flow form,
   on its key's line or as an item, is refused the same way, and so is a list
   that names one context twice, whose values one segment cannot hold, and a
   `tag_couplings` map in flow form where the segment coupling is to be added.

4. gr::blocks::digital::AccessCodeCorrelator spaced its code's items by its
   `stride` setting, which is now `code_stride`: `stride` is the block-wide stride
   every block carries, read-only for this one. A saved graph that names `stride`
   on the correlator becomes one that names `code_stride`.

5. gr::blocks::math::Rotator reports `phase_increment` as a status value, no
   longer a setting, and a load refuses a graph that sets it. A Rotator that
   gives `frequency_shift` loses `phase_increment`; otherwise `phase_increment`
   becomes `frequency_shift` = `phase_increment` x `sample_rate` / 2 pi, with a
   `sample_rate` of 1 where the block gives none.

Usage:
    python3 tools/migrate_generator_settings.py graph.grc              # report only
    python3 tools/migrate_generator_settings.py --in-place graph.grc   # rewrite

Self-test:
    python3 -m unittest discover -s tools -p 'migrate_*.py'
"""

import argparse
import contextlib
import io
import math
import os
import re
import sys
import tempfile
import unittest

# each block whose key moved, with the key's old and new name
KEY_RENAMES = {
    "gr::blocks::basic::SignalGenerator": ("frequency", "tone_frequency"),
    "gr::blocks::basic::FunctionGenerator": ("frequency", "tone_frequency"),
    "gr::blocks::digital::AccessCodeCorrelator": ("stride", "code_stride"),
}

ALIAS_FAMILIES = (
    "gr::blocks::basic::SchmittTrigger",
    "gr::blocks::basic::SchmittTriggerBasic",
    "gr::blocks::basic::SchmittTriggerNoInterpolation",
    "gr::blocks::basic::SchmittTriggerPolynomial",
    "gr::blocks::basic::StreamFilter",
    "gr::blocks::basic::StreamToDataSet",
    "gr::blocks::electrical::SinglePhasePowerFactorCalculator",
    "gr::blocks::electrical::SinglePhasePowerMetrics",
    "gr::blocks::electrical::ThreePhasePowerFactorCalculator",
    "gr::blocks::electrical::ThreePhasePowerMetrics",
    "gr::blocks::electrical::ThreePhaseSystemUnbalanceCalculator",
    "gr::blocks::electrical::TwoPhaseSystemUnbalanceCalculator",
    "gr::blocks::filter::FrequencyEstimatorFrequencyDomainDecimating",
    "gr::blocks::filter::FrequencyEstimatorTimeDomainDecimating",
    "gr::blocks::filter::IQDemodulator",
    "gr::blocks::math::Add",
    "gr::blocks::math::AddConst",
    "gr::blocks::math::Divide",
    "gr::blocks::math::DivideConst",
    "gr::blocks::math::Multiply",
    "gr::blocks::math::MultiplyConst",
    "gr::blocks::math::Subtract",
    "gr::blocks::math::SubtractConst",
    "gr::blocks::sdr::SoapyDualSink",
    "gr::blocks::sdr::SoapyDualSource",
    "gr::blocks::sdr::SoapyQuadSink",
    "gr::blocks::sdr::SoapySink",
    "gr::blocks::sdr::SoapySource",
    "gr::blocks::testing::ConsoleDebugSink",
    "gr::blocks::testing::ImChartMonitor",
    "gr::blocks::testing::TagMonitor",
    "gr::blocks::testing::TagSink",
    "gr::blocks::testing::TagSource",
)

_KEY_LINE = re.compile(
    r"^(?P<indent>\s*)(?P<dash>-\s+)?(?P<key>\"[^\"]*\"|'[^']*'|[^\s:#'\"{\[][^:#]*?)"
    r":(?:(?P<gap>\s+)(?P<value>.*?))?\s*$"
)


def split_top_level(arguments):
    """Split a template argument list on the commas that are not inside brackets."""
    parts, depth, current = [], 0, ""
    for char in arguments:
        if char in "<([":
            depth += 1
        elif char in ">)]":
            depth -= 1
        if char == "," and depth == 0:
            parts.append(current)
            current = ""
            continue
        current += char
    parts.append(current)
    return [part.strip() for part in parts]


def base_name(block_id):
    """The block id with its template argument list removed."""
    return block_id.split("<", 1)[0].strip()


def migrate_id(block_id):
    """The migrated block id, or None when the id needs no migration."""
    stripped = block_id.strip().strip("'\"")
    if (
        base_name(stripped) not in ALIAS_FAMILIES
        or "<" not in stripped
        or not stripped.endswith(">")
    ):
        return None
    name, _, arguments = stripped.partition("<")
    parts = split_top_level(arguments[:-1])
    if len(parts) < 2:
        return None
    return "{}<{}>".format(name, parts[0])


def _indent(line):
    return len(line) - len(line.lstrip())


def _unquote(text):
    text = text.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "'\"":
        return text[1:-1]
    return text


def _split_comment(text):
    """The value written in `text` and the comment that trails it, with the space before the comment."""
    quote = None
    for position, char in enumerate(text):
        if quote:
            if char == quote:
                quote = None
        elif char in "'\"" and (position == 0 or text[position - 1] in " \t,[{:"):
            quote = char
        elif char == "#" and (position == 0 or text[position - 1] in " \t"):
            value = text[:position].rstrip()
            return value, text[len(value) :]
    return text.rstrip(), ""


class _Line:
    """The layout of a line that is not blank: its indent, its list dash, the column its content starts at, and the
    key it names, unquoted as the loader reads it, with its value apart from a trailing comment.
    """

    def __init__(self, body):
        stripped = body.strip()
        self.indent = _indent(body)
        self.comment_only = stripped.startswith("#")
        self.bare = stripped == "-"
        self.dash = self.bare or re.match(r"-\s", stripped) is not None
        after = body[self.indent + 1 :]
        self.column = (
            self.indent + 1 + _indent(after)
            if self.dash and not self.bare
            else self.indent
        )
        self.content = _split_comment(body[self.column :])[0]
        self.match = None if self.comment_only else _KEY_LINE.match(body)
        self.key, self.quote, self.value, self.comment = None, "", "", ""
        if self.match:
            key = self.match.group("key")
            self.quote = key[0] if key[0] in "'\"" else ""
            self.key = key[1:-1] if self.quote else key.strip()
            self.value, self.comment = _split_comment(self.match.group("value") or "")


def _parse(bodies):
    """The layout of each line, None for a blank line."""
    return [_Line(body) if body.strip() else None for body in bodies]


def _significant(line):
    return line is not None and not line.comment_only


def _first_below(parsed, index, past):
    """The first line after `index` and before `past` that holds more than a comment, or None."""
    for below in range(index + 1, past):
        if _significant(parsed[below]):
            return below
    return None


def _extent(parsed, index):
    """The [first, past) lines and the key column of the block mapping that holds the key on line `index`.

    A list item's mapping starts at its dash line, which may stand alone with the keys on the lines below it, and
    holds the keys written before the given one; a comment line ends nothing."""
    column = parsed[index].column
    first = index
    if not parsed[index].dash:
        for above in range(index - 1, -1, -1):
            line = parsed[above]
            if not _significant(line):
                continue
            if line.indent >= column:
                first = above
                continue
            if line.dash and (line.bare or line.column == column):
                first = above
            break
    past = index + 1
    for below in range(index + 1, len(parsed)):
        line = parsed[below]
        if line is None or (line.comment_only and line.indent < column):
            continue
        if line.indent < column:
            break
        past = below + 1
    return first, past, column


def _entries(parsed, first, past, column):
    """Each (key, line, past) of the block mapping whose keys stand at `column` in lines [first, past); an entry holds
    its nested lines and the comment lines indented past its key."""
    entries = []
    for index in range(first, past):
        line = parsed[index]
        if line is None:
            continue
        if line.comment_only:
            if entries and line.indent > column:
                entries[-1][2] = index + 1
        elif (
            line.key is not None
            and line.column == column
            and (not line.dash or index == first)
        ):
            entries.append([line.key, index, index + 1])
        elif entries:
            entries[-1][2] = index + 1
    return [tuple(entry) for entry in entries]


class _Item:
    """A list item that names an `id`: a block of a graph."""

    def __init__(self, parsed, index):
        self.id_line = index
        self.first, self.past, self.column = _extent(parsed, index)
        self.value = parsed[index].value
        self.block = base_name(_unquote(self.value))

    def entry(self, parsed, key):
        """The (line, past) of the item's own entry `key`, or None."""
        for name, index, past in _entries(parsed, self.first, self.past, self.column):
            if name == key:
                return index, past
        return None


def _items(parsed):
    """Each block item, and the innermost item that holds each line."""
    items = [
        _Item(parsed, index)
        for index, line in enumerate(parsed)
        if _significant(line) and line.key == "id"
    ]
    # a block is a list item; the map of a subgraph's scheduler names an id too
    items = [item for item in items if parsed[item.first].dash]
    owners = [None] * len(parsed)
    for item in sorted(items, key=lambda item: item.first - item.past):
        for index in range(item.first, item.past):
            owners[index] = item
    return items, owners


def _with_key(body, line, key):
    return (
        body[: line.match.start("key")]
        + line.quote
        + key
        + line.quote
        + body[line.match.end("key") :]
    )


def _with_value(body, line, value):
    start = line.match.start("value")
    return body[:start] + value + body[start + len(line.value) :]


def _rows(text):
    """Each line of `text` as (its line number, its text without the line ending)."""
    bodies = text.split("\n")
    if text.endswith("\n"):
        bodies.pop()
    return [
        (number, body[:-1] if body.endswith("\r") else body)
        for number, body in enumerate(bodies, start=1)
    ]


def _endings(text):
    """The line ending of each line of `text`; a last line without a newline ends in "" or a lone carriage return."""
    bodies = text.split("\n")
    endings = ["\r\n" if body.endswith("\r") else "\n" for body in bodies[:-1]]
    if bodies[-1]:
        endings.append("\r" if bodies[-1].endswith("\r") else "")
    return endings


def _text(rows, original):
    """The rows as text, each with the line ending of the input line it carries the number of; the text ends without
    a newline where `original` does."""
    endings = _endings(original)
    default = next((ending for ending in endings if ending.endswith("\n")), "\n")
    pieces = []
    for position, (number, body) in enumerate(rows):
        ending = endings[number - 1] if 0 < number <= len(endings) else ""
        if position == len(rows) - 1 and not original.endswith("\n"):
            ending = endings[-1] if endings else ""
        elif not ending.endswith("\n"):
            # a row made from the last input line, which has no newline, is followed by another row
            ending = default
        pieces.append(body + ending)
    return "".join(pieces)


def _on_text(step):
    """The step `step`, which takes and returns rows, taking and returning text."""

    def on_text(text):
        rows, *rest = step(_rows(text))
        return (_text(rows, text), *rest)

    on_text.__doc__ = step.__doc__
    return on_text


def _migrate(rows):
    """Return the rows with each alias id and each key KEY_RENAMES lists migrated, and the changes made, as (line
    number, description)."""
    rows = list(rows)
    parsed = _parse(body for _, body in rows)
    items, owners = _items(parsed)
    changes = []
    for item in items:
        number, body = rows[item.id_line]
        line = parsed[item.id_line]
        migrated = migrate_id(item.value)
        if migrated is not None:
            quote = item.value[0] if _unquote(item.value) != item.value else ""
            rows[item.id_line] = (
                number,
                _with_value(body, line, quote + migrated + quote),
            )
            changes.append((number, "id {} -> {}".format(item.value, migrated)))
        renamed = KEY_RENAMES.get(item.block)
        for index in range(item.first, item.past) if renamed else ():
            line = parsed[index]
            if owners[index] is item and _significant(line) and line.key == renamed[0]:
                number, body = rows[index]
                rows[index] = (number, _with_key(body, line, renamed[1]))
                changes.append((number, "{} -> {}".format(*renamed)))
    return rows, changes


migrate = _on_text(_migrate)


FUNCTION_GENERATOR = "gr::blocks::basic::FunctionGenerator"
DROPPED_GENERATOR_KEYS = (
    "signal_trigger",
    "trigger_name",
    "trigger_time",
    "trigger_offset",
    "trigger_meta_info",
    "context",
)
# the keys a segment holds, as FunctionGenerator::segmentSettings() lists them in
# blocks/basic/include/gnuradio-4.0/basic/FunctionGenerator.hpp
SEGMENT_KEYS = (
    "signal_type",
    "start_value",
    "final_value",
    "duration",
    "round_off_time",
    "impulse_time0",
    "impulse_time1",
    "tone_frequency",
    "phase",
    "seed",
)
SEGMENT_COUPLING = "segment: gr:context"
RESTART_NOTE = (
    "a timing event that names the segment in force does not restart its waveform; "
    "couple `trigger` to a tag key where the graph relies on that restart"
)
_PLAIN_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")


def _segment_name(name):
    return name if _PLAIN_NAME.match(name) else '"{}"'.format(name.replace('"', '\\"'))


def _reindent(rows, old_indent, new_indent):
    """The rows moved from `old_indent` to `new_indent`; a comment left of `old_indent` moves to `new_indent`."""

    def moved(body):
        if not body.strip():
            return body
        kept = body[old_indent:] if _indent(body) >= old_indent else body.lstrip()
        return " " * new_indent + kept

    return [(number, moved(body)) for number, body in rows]


class LayoutRefused(Exception):
    """A layout the migration does not read, found before anything is written: (line number, description)."""


def _flow_map_entries(value, indent, number):
    """The (key, block line at `indent`) of each entry of the one-line flow map `value`; another layout is refused."""
    inner = value.strip()
    if not (inner.startswith("{") and inner.endswith("}")) or any(
        char in inner[1:-1] for char in "{}'\"#"
    ):
        raise LayoutRefused(
            number,
            "parameters: {} is no one-line flow map of plain values".format(inner),
        )
    entries = []
    for part in split_top_level(inner[1:-1]):
        key, colon, item = part.partition(":")
        if part and (not colon or not key.strip()):
            raise LayoutRefused(
                number, "parameters: {!r} is no key and value".format(part)
            )
        if part:
            entries.append(
                (key.strip(), " " * indent + key.strip() + ": " + item.strip())
            )
    return entries


def _mapping(rows, parsed, entry, indent):
    """Each (key, rows, indent) of the map that is the value of the entry [line, past) of `rows`; a flow map on the
    key's line comes as block lines at `indent`, and another layout is refused."""
    index, past = entry
    number = rows[index][0]
    if parsed[index].value:
        return [
            (key, [(number, body)], indent)
            for key, body in _flow_map_entries(parsed[index].value, indent, number)
        ]
    below = _first_below(parsed, index, past)
    if below is None:
        return []
    if parsed[below].dash or not parsed[below].match:
        raise LayoutRefused(
            rows[below][0],
            "{}: {} is no block map".format(parsed[index].key, parsed[below].content),
        )
    column = parsed[below].column
    mapping = [
        (key, rows[first:last], column)
        for key, first, last in _entries(parsed, below, past, column)
    ]
    comments = [row for row in rows[index + 1 : below] if row[1].strip()]
    if comments and mapping:
        mapping[0] = (mapping[0][0], comments + mapping[0][1], column)
    return mapping


def _contexts(rows, parsed, entry):
    """Each (name, line number, entries) of the ctx_parameters list that is the value of the entry
    [line, past) of `rows`; a list that names a context twice, or that is no block list, is refused.
    """
    index, past = entry
    value = parsed[index].value
    if value not in ("", "[]"):
        raise LayoutRefused(
            rows[index][0], "ctx_parameters: {} is no block list".format(value)
        )
    below = _first_below(parsed, index, past)
    if below is None:
        return []
    column = parsed[below].indent
    contexts, named = [], set()
    for position in range(below, past):
        line = parsed[position]
        if not _significant(line) or line.indent > column:
            continue
        number = rows[position][0]
        key_line = _first_below(parsed, position, past) if line.bare else position
        if (
            not line.dash
            or line.content.startswith(("{", "["))
            or key_line is None
            or (line.bare and parsed[key_line].indent <= column)
            or not parsed[key_line].match
        ):
            raise LayoutRefused(
                number,
                "ctx_parameters: {} is no block map".format(rows[position][1].strip()),
            )
        last, key_column = _extent(parsed, key_line)[1:]
        name, entries = "", []
        for key, start, end in _entries(parsed, position, last, key_column):
            if key == "context":
                name = _unquote(parsed[start].value)
            elif key == "parameters":
                entries = _mapping(rows, parsed, (start, end), key_column + 2)
        if name in named:
            raise LayoutRefused(
                number,
                "ctx_parameters: context {!r} is named twice; a segment holds one map".format(
                    name
                ),
            )
        named.add(name)
        contexts.append((name, number, entries))
    return contexts


def _migrate_contexts(rows):
    """Return the rows with each FunctionGenerator's ctx_parameters moved into segments, the changes made, and a note
    per migrated block."""
    parsed = _parse(body for _, body in rows)
    items, _ = _items(parsed)
    changes, notes, rebuilt_items = [], [], []
    for item in items:
        if item.block != FUNCTION_GENERATOR:
            continue
        number = rows[item.id_line][0]
        column = item.column
        parameters = item.entry(parsed, "parameters")
        contexts_entry = item.entry(parsed, "ctx_parameters")
        couplings = item.entry(parsed, "tag_couplings")

        own = []
        dropped = False
        refused = None
        if parameters is not None:
            try:
                nested = _mapping(rows, parsed, parameters, column + 2)
            except LayoutRefused as refusal:
                nested, refused = [], refusal
            for key, entry, indent in nested:
                if key in DROPPED_GENERATOR_KEYS:
                    changes.append((number, "parameters: {} dropped".format(key)))
                    dropped = True
                else:
                    own.append((key, _reindent(entry, indent, column + 2)))
        contexts = _contexts(rows, parsed, contexts_entry) if contexts_entry else []
        if refused is not None and (
            contexts_entry is not None
            or _names_migrated_entry(FUNCTION_GENERATOR, parsed[parameters[0]].value)
        ):
            raise refused
        if not contexts:
            contexts_entry = None  # an empty list loads as it is
            if not dropped:
                continue

        segments = []
        for name, context_number, entries in contexts:
            kept = []
            for key, entry, indent in entries:
                # the writer saves a context as the block's whole map; a segment
                # holds the waveform's keys alone
                if key in DROPPED_GENERATOR_KEYS or (
                    name != "" and key not in SEGMENT_KEYS
                ):
                    changes.append(
                        (number, "context {!r}: {} dropped".format(name, key))
                    )
                else:
                    kept.append((key, entry, indent))
            if name == "":
                named = {key for key, _ in own}
                for key, entry, indent in kept:
                    if key not in named:
                        own.append((key, _reindent(entry, indent, column + 2)))
                changes.append((number, "context '' -> parameters"))
                continue
            body = []
            for key, entry, indent in kept:
                body.extend(_reindent(entry, indent, column + 6))
            segments.append((name, context_number, body))
            changes.append((number, "context {!r} -> segment".format(name)))
        if contexts:
            notes.append((number, RESTART_NOTE))

        new_parameters = [
            (
                rows[parameters[0]][0] if parameters else number,
                " " * column + "parameters:",
            )
        ]
        for _, entry in own:
            new_parameters.extend(entry)
        if not own and not segments:
            # the loader takes `parameters` only as a map
            new_parameters[0] = (new_parameters[0][0], new_parameters[0][1] + " {}")
        if segments:
            new_parameters.append(
                (rows[contexts_entry[0]][0], " " * (column + 2) + "segments:")
            )
            for name, context_number, body in segments:
                new_parameters.append(
                    (context_number, " " * (column + 4) + _segment_name(name) + ":")
                )
                new_parameters.extend(
                    body if body else [(context_number, " " * (column + 6) + "{}")]
                )

        coupling = None
        if segments and couplings is not None:
            if parsed[couplings[0]].value:
                raise LayoutRefused(
                    rows[couplings[0]][0],
                    "tag_couplings: {} is no block map to add {} to".format(
                        parsed[couplings[0]].value, SEGMENT_COUPLING
                    ),
                )
            below = _first_below(parsed, *couplings)
            indent = parsed[below].column if below is not None else column + 2
            if below is None or all(
                key != "segment"
                for key, _, _ in _entries(parsed, below, couplings[1], indent)
            ):
                coupling = (number, " " * indent + SEGMENT_COUPLING)
                changes.append((number, "tag_couplings: segment -> gr:context"))
        elif segments:
            changes.append((number, "tag_couplings: segment -> gr:context"))

        rebuilt = []
        replaced = parameters or contexts_entry
        for index in range(item.first, item.past):
            if index == replaced[0]:
                rebuilt.extend(new_parameters)
            if any(
                entry and entry[0] <= index < entry[1]
                for entry in (parameters, contexts_entry)
            ):
                continue
            rebuilt.append(rows[index])
            if coupling and index == couplings[1] - 1:
                rebuilt.append(coupling)
        if segments and couplings is None:
            rebuilt.append((number, " " * column + "tag_couplings:"))
            rebuilt.append((number, " " * (column + 2) + SEGMENT_COUPLING))
        dash = parsed[item.first]
        if dash.dash and rebuilt[0] != rows[item.first]:
            # the item's dash stood on an entry the migration rewrote
            first_number, first_body = rebuilt[0]
            rebuilt[0] = (
                first_number,
                first_body[: dash.indent] + "-" + first_body[dash.indent + 1 :],
            )
        rebuilt_items.append((item.first, item.past, rebuilt))

    for first, past, rebuilt in sorted(rebuilt_items, reverse=True):
        rows = rows[:first] + rebuilt + rows[past:]
    return rows, changes, notes


migrate_contexts = _on_text(_migrate_contexts)


ROTATOR = "gr::blocks::math::Rotator"


def _migrated_entries(block):
    """Each (key, values) of a `parameters` entry a step changes on the block `block`; values None for any value."""
    keys = [KEY_RENAMES[block][0]] if block in KEY_RENAMES else []
    keys += DROPPED_GENERATOR_KEYS if block == FUNCTION_GENERATOR else ()
    keys += ["phase_increment"] if block == ROTATOR else []
    return [(key, None) for key in keys]


def _names_migrated_entry(block, flow_map):
    """Whether the text of the flow map `flow_map` names an entry a step changes on the block `block`."""
    for key, values in _migrated_entries(block):
        pattern = r"[{,]\s*['\"]?" + re.escape(key) + r"['\"]?\s*:"
        if values is not None:
            pattern += (
                r"\s*['\"]?(?:" + "|".join(map(re.escape, values)) + r")['\"]?\s*[,}]"
            )
        if re.search(pattern, flow_map or ""):
            return True
    return False


_MIGRATED_BLOCKS = (
    set(KEY_RENAMES) | {FUNCTION_GENERATOR, ROTATOR} | set(ALIAS_FAMILIES)
)
_FLOW_ID = re.compile(r"[{,\[]\s*['\"]?id['\"]?\s*:\s*['\"]?(?P<block>[^\s'\",}<]+)")


def _flow_text(parsed, start, past):
    """The text of the flow collection that opens on line `start`, through the line that closes it or `past`."""
    text, depth = "", 0
    for index in range(start, past):
        line = parsed[index]
        if not _significant(line):
            continue
        part = line.content if index > start else parsed[start].value or line.content
        text += part + " "
        depth += part.count("{") + part.count("[") - part.count("}") - part.count("]")
        if depth <= 0:
            break
    return text.strip()


def _expand_flow_parameters(rows):
    """Return the rows with each one-line flow map of `parameters` that names an entry a step changes written as block
    lines, and the changes made; such a map in another layout, and a block item in flow form, are refused.
    """
    parsed = _parse(body for _, body in rows)
    _, owners = _items(parsed)
    expanded, changes = [], []
    for index, (number, body) in enumerate(rows):
        line, item = parsed[index], owners[index]
        if _significant(line):
            flow_item = _FLOW_ID.search(line.content)
            if flow_item and flow_item.group("block") in _MIGRATED_BLOCKS:
                raise LayoutRefused(
                    number,
                    "{} is a block written as a flow map, which is not read".format(
                        flow_item.group("block")
                    ),
                )
        if item is None or not _significant(line) or line.key != "parameters":
            expanded.append((number, body))
            continue
        below = None if line.value else _first_below(parsed, index, item.past)
        if line.value.startswith("{") and line.value.endswith("}"):
            if _names_migrated_entry(item.block, line.value):
                lead = body[: line.match.start("key")]
                expanded.append(
                    (number, body[: line.match.end("key")] + ":" + line.comment)
                )
                expanded.extend(
                    (number, entry)
                    for _, entry in _flow_map_entries(line.value, len(lead) + 2, number)
                )
                changes.append((number, "parameters: one-line map -> block lines"))
                continue
        elif line.value.startswith("{"):
            if _names_migrated_entry(item.block, _flow_text(parsed, index, item.past)):
                raise LayoutRefused(
                    number,
                    "parameters: a flow map over more than one line is not read",
                )
        elif (
            below is not None
            and parsed[below].indent > line.column
            and parsed[below].content.startswith("{")
            and _names_migrated_entry(item.block, _flow_text(parsed, below, item.past))
        ):
            raise LayoutRefused(
                rows[below][0],
                "parameters: a flow map on the line after its key is not read",
            )
        expanded.append((number, body))
    return expanded, changes


expand_flow_parameters = _on_text(_expand_flow_parameters)


_TAG = re.compile(r"(?:!!\w+\s+)?")


def _number(value, number, key):
    text = _TAG.sub("", value or "", count=1)
    try:
        return float(text)
    except ValueError:
        raise LayoutRefused(number, "{}: {} is no number".format(key, value))


def _migrate_rotator(rows):
    """Return the rows with each Rotator's `phase_increment` written as `frequency_shift`, or dropped where the block
    gives `frequency_shift`, and the changes made."""
    rows = list(rows)
    parsed = _parse(body for _, body in rows)
    items, _ = _items(parsed)
    changes, dropped = [], set()
    for item in items:
        parameters = item.entry(parsed, "parameters") if item.block == ROTATOR else None
        if parameters is None or parsed[parameters[0]].value:
            continue
        below = _first_below(parsed, *parameters)
        entries = {}
        for key, index, past in (
            _entries(parsed, below, parameters[1], parsed[below].column)
            if below is not None
            else ()
        ):
            entries.setdefault(key, (index, past))
        if "phase_increment" not in entries:
            continue
        index, past = entries["phase_increment"]
        line = parsed[index]
        number, body = rows[index]
        if "frequency_shift" in entries:
            dropped.update(range(index, past))
            changes.append(
                (number, "phase_increment dropped: frequency_shift is given")
            )
            continue
        rate = entries.get("sample_rate")
        shift = (
            _number(line.value, number, "phase_increment")
            * (
                _number(parsed[rate[0]].value, rows[rate[0]][0], "sample_rate")
                if rate
                else 1.0
            )
            / (2 * math.pi)
        )
        # nine significant digits hold a float32 exactly
        shift = "{}{!r}".format(
            _TAG.match(line.value).group(), float("{:.9g}".format(shift))
        )
        # the line's trailing comment describes the increment and is dropped with it
        rows[index] = (
            number,
            _with_key(body[: line.match.start("value")], line, "frequency_shift")
            + shift,
        )
        changes.append(
            (
                number,
                "phase_increment {} -> frequency_shift {}".format(line.value, shift),
            )
        )
    return [row for index, row in enumerate(rows) if index not in dropped], changes


migrate_rotator = _on_text(_migrate_rotator)


def migrate_graph(text):
    """Return the migrated text, the changes made as (line number in `text`, description), and the notes; a layout
    the migration does not read raises LayoutRefused before anything is returned."""
    rows, changes = _expand_flow_parameters(_rows(text))
    rows, renames = _migrate(rows)
    rows, rotator_changes = _migrate_rotator(rows)
    rows, context_changes, notes = _migrate_contexts(rows)
    changes += renames + rotator_changes + context_changes
    return _text(rows, text), changes, notes


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Migrate a saved flow graph across the setting renames of SignalGenerator, FunctionGenerator and "
        "AccessCodeCorrelator, the alias renames, FunctionGenerator's contexts and the Rotator's phase increment."
    )
    parser.add_argument("graph", help="the saved graph file to migrate")
    parser.add_argument(
        "--in-place",
        action="store_true",
        help="rewrite the file; without it the changes are only reported",
    )
    arguments = parser.parse_args(argv)

    # newline="" keeps each line's ending as the file has it
    with open(arguments.graph, "r", encoding="utf-8", newline="") as handle:
        original = handle.read()
    try:
        migrated, changes, notes = migrate_graph(original)
    except LayoutRefused as refusal:
        print(
            "{}:{}: refused, nothing written: {}".format(
                arguments.graph, *refusal.args
            ),
            file=sys.stderr,
        )
        return 1

    for number, description in changes:
        print("{}:{}: {}".format(arguments.graph, number, description))
    for number, note in notes:
        print("{}:{}: note: {}".format(arguments.graph, number, note))
    if not changes:
        print("{}: nothing to migrate".format(arguments.graph))
        return 0
    if not arguments.in_place:
        print(
            "{}: {} change(s) not written; pass --in-place to rewrite".format(
                arguments.graph, len(changes)
            )
        )
        return 0
    with open(arguments.graph, "w", encoding="utf-8", newline="") as handle:
        handle.write(migrated)
    print("{}: {} change(s) written".format(arguments.graph, len(changes)))
    return 0


BEFORE = """\
blocks:
  - id: gr::blocks::basic::SignalGenerator<float32>
    parameters:
      name: tone
      frequency: 440
      sample_rate: 48000
  - id: gr::blocks::math::Add<float32, std::plus<float32>>
    parameters:
      name: sum
  - id: gr::blocks::sdr::SoapySource<complex<float32>, 1UZ>
    parameters:
      name: radio
      frequency: [107000000]
  - id: gr::blocks::math::MathOpMultiPortImpl<float32, std::plus<float32>>
    parameters:
      name: primary
  - id: gr::blocks::basic::FunctionGenerator<float32>
    parameters:
      name: ramp
    ctx_parameters:
      - context: one
        parameters:
          frequency: 10
connections:
  - [tone, 0, sum, 0]
"""

AFTER = """\
blocks:
  - id: gr::blocks::basic::SignalGenerator<float32>
    parameters:
      name: tone
      tone_frequency: 440
      sample_rate: 48000
  - id: gr::blocks::math::Add<float32>
    parameters:
      name: sum
  - id: gr::blocks::sdr::SoapySource<complex<float32>>
    parameters:
      name: radio
      frequency: [107000000]
  - id: gr::blocks::math::MathOpMultiPortImpl<float32, std::plus<float32>>
    parameters:
      name: primary
  - id: gr::blocks::basic::FunctionGenerator<float32>
    parameters:
      name: ramp
    ctx_parameters:
      - context: one
        parameters:
          tone_frequency: 10
connections:
  - [tone, 0, sum, 0]
"""

AFTER_SEGMENTS = AFTER.replace(
    """    ctx_parameters:
      - context: one
        parameters:
          tone_frequency: 10
""",
    """      segments:
        one:
          tone_frequency: 10
    tag_couplings:
      segment: gr:context
""",
)

GENERATOR_BEFORE = """\
blocks:
  - id: gr::blocks::basic::FunctionGenerator<float32>
    parameters:
      name: ramp
      sample_rate: 1000
      signal_trigger: CMD_BP_START
    ctx_parameters:
      - context: one
        time: 0
        parameters:
          signal_trigger: CMD_BP_START
          signal_type: Const
          start_value: 5
      - context: two
        time: 0
        parameters:
          signal_trigger: CMD_BP_START
          signal_type: LinearRamp
          start_value: 5
          final_value: 30
          duration: 0.2
"""

GENERATOR_AFTER = """\
blocks:
  - id: gr::blocks::basic::FunctionGenerator<float32>
    parameters:
      name: ramp
      sample_rate: 1000
      segments:
        one:
          signal_type: Const
          start_value: 5
        two:
          signal_type: LinearRamp
          start_value: 5
          final_value: 30
          duration: 0.2
    tag_couplings:
      segment: gr:context
"""

CORRELATOR_BEFORE = """\
blocks:
  - id: gr::blocks::digital::AccessCodeCorrelator<uint8>
    parameters:
      name: correlator
      stride: !!uint32 80
  - id: gr::blocks::basic::FunctionGenerator<float32>
    parameters:
      name: other
      stride: 2
"""


# a graph as the core writer saves it: each item's dash on a line of its own, a space after each key, and each
# context as the block's whole map
WRITER_BEFORE = (
    "blocks: \n"
    "  - \n"
    '    id:  "gr::blocks::basic::SignalGenerator<float32>"\n'
    '    unique_name:  "tone#0"\n'
    "    parameters: \n"
    '      name:  "tone"\n'
    "      frequency: !!float32 440\n"
    "  - \n"
    '    id:  "gr::blocks::math::Rotator<std::complex<float>>"\n'
    '    unique_name:  "rot#0"\n'
    "    parameters: \n"
    '      name:  "rot"\n'
    "      phase_increment: !!float32 0.1\n"
    "      sample_rate: !!float32 1000\n"
    "  - \n"
    '    id:  "gr::blocks::basic::FunctionGenerator<float32>"\n'
    '    unique_name:  "fg#0"\n'
    "    parameters: \n"
    '      name:  "fg"\n'
    '      signal_trigger:  ""\n'
    "    ctx_parameters: \n"
    "      - \n"
    "        parameters: \n"
    "          chunk_size: !!uint32 100\n"
    '          context: ""\n'
    "          duration: !!float32 0\n"
    "          final_value: !!float32 0\n"
    "          impulse_time0: !!float32 0\n"
    "          impulse_time1: !!float32 0\n"
    "          phase: !!float32 0\n"
    "          round_off_time: !!float32 0\n"
    "          sample_rate: !!float32 1000\n"
    "          seed: !!uint64 0\n"
    '          signal_trigger: ""\n'
    '          signal_type: "Const"\n'
    "          start_value: !!float32 3\n"
    "          tone_frequency: !!float32 0\n"
    "          trigger_meta_info: {}\n"
    '          trigger_name: ""\n'
    "          trigger_offset: !!float32 0\n"
    "          trigger_time: !!uint64 0\n"
    '        context:  "a"\n'
    "        context_time: !!uint64 0\n"
    "connections:  []\n"
)

ROTATORS_BEFORE = """\
blocks:
  - id: gr::blocks::math::Rotator<std::complex<float>>
    parameters:
      name: r1
      phase_increment: 0.5
      frequency_shift: 10
  - id: gr::blocks::math::Rotator<std::complex<float>>
    parameters:
      name: r2
      phase_increment: !!float32 -0.25 # rad
      sample_rate: 2e6
  - id: gr::blocks::math::Rotator<std::complex<float>>
    parameters: {name: r3, phase_increment: 0.1}
"""


class MigrateTest(unittest.TestCase):
    def test_fixture_graph(self):
        migrated, changes = migrate(BEFORE)
        self.assertEqual(migrated, AFTER)
        self.assertEqual(len(changes), 4)

    def test_migration_is_idempotent(self):
        self.assertEqual(migrate(AFTER), (AFTER, []))

    def test_fixture_contexts_become_segments(self):
        migrated, changes, notes = migrate_contexts(AFTER)
        self.assertEqual(migrated, AFTER_SEGMENTS)
        self.assertEqual(len(changes), 2)
        self.assertEqual(notes, [(17, RESTART_NOTE)])

    def test_generator_contexts_become_segments(self):
        migrated, changes, notes = migrate_contexts(GENERATOR_BEFORE)
        self.assertEqual(migrated, GENERATOR_AFTER)
        self.assertEqual(notes, [(2, RESTART_NOTE)])
        self.assertIn((2, "context 'one' -> segment"), changes)
        self.assertIn((2, "tag_couplings: segment -> gr:context"), changes)

    def test_segment_migration_is_idempotent(self):
        self.assertEqual(migrate_contexts(GENERATOR_AFTER), (GENERATOR_AFTER, [], []))

    def test_empty_context_goes_to_parameters(self):
        before = GENERATOR_BEFORE.replace("context: one", "context: ''")
        migrated, _, _ = migrate_contexts(before)
        self.assertNotIn("        one:", migrated)
        self.assertIn(
            "      signal_type: Const\n      start_value: 5\n      segments:", migrated
        )

    def test_a_name_with_colons_is_quoted(self):
        before = GENERATOR_BEFORE.replace(
            "context: one", "context: FAIR.SELECTOR.C=1:S=1:P=1"
        )
        self.assertIn(
            '        "FAIR.SELECTOR.C=1:S=1:P=1":\n', migrate_contexts(before)[0]
        )

    def test_an_inline_parameters_map_keeps_its_entries(self):
        inline = GENERATOR_BEFORE.replace(
            "    parameters:\n      name: ramp\n      sample_rate: 1000\n      signal_trigger: CMD_BP_START\n",
            "    parameters: {name: ramp, sample_rate: 1000, signal_trigger: CMD_BP_START}\n",
        )
        self.assertEqual(migrate_contexts(inline)[0], GENERATOR_AFTER)
        with self.assertRaises(LayoutRefused) as refusal:
            migrate_contexts(inline.replace("name: ramp", 'name: "a, b"'))
        self.assertEqual(refusal.exception.args[0], 3)

    def test_a_flow_map_on_any_migrated_block_is_expanded(self):
        before = (
            "blocks:\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "    parameters: {name: g, frequency: 5}\n"
        )
        migrated, changes = migrate(expand_flow_parameters(before)[0])
        self.assertEqual(
            migrated,
            "blocks:\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "    parameters:\n"
            "      name: g\n"
            "      tone_frequency: 5\n",
        )
        self.assertEqual(changes, [(5, "frequency -> tone_frequency")])
        with self.assertRaises(LayoutRefused) as refusal:
            expand_flow_parameters(before.replace("name: g", 'name: "g"'))
        self.assertEqual(refusal.exception.args[0], 3)

    def test_ctx_parameters_in_flow_form_are_refused(self):
        for layout, line in (
            ("    ctx_parameters: [{context: one}]\n", 7),
            (
                "    ctx_parameters:\n      - {context: one, parameters: {start_value: 5}}\n",
                8,
            ),
        ):
            with self.assertRaises(LayoutRefused) as refusal:
                migrate_contexts(
                    GENERATOR_BEFORE.split("    ctx_parameters:\n")[0] + layout
                )
            self.assertEqual(refusal.exception.args[0], line)

    def test_rotator_phase_increment_becomes_frequency_shift(self):
        before = (
            "blocks:\n"
            "  - id: gr::blocks::math::Rotator<complex<float32>>\n"
            "    parameters:\n"
            "      sample_rate: 1000\n"
            "      phase_increment: {!r}\n"
            "  - id: gr::blocks::math::Rotator<complex<float32>>\n"
            "    parameters:\n"
            "      phase_increment: !!float32 0.5\n"
            "      frequency_shift: 20\n"
        ).format(2 * math.pi * 0.25)
        migrated, changes = migrate_rotator(before)
        self.assertIn(
            "      sample_rate: 1000\n      frequency_shift: 250.0\n", migrated
        )
        self.assertNotIn("phase_increment", migrated)
        self.assertEqual(len(changes), 2)
        self.assertIn(
            "      frequency_shift: 0.25\n",
            migrate_rotator(before.replace("      sample_rate: 1000\n", ""))[0],
            "a sample_rate of 1 where the block gives none",
        )

    def test_correlator_stride_becomes_code_stride(self):
        migrated, changes = migrate(CORRELATOR_BEFORE)
        self.assertIn("      code_stride: !!uint32 80\n", migrated)
        self.assertNotIn("stride: !!uint32", migrated.replace("code_stride", ""))
        self.assertEqual(changes, [(5, "stride -> code_stride")])
        self.assertIn(
            "      stride: 2\n", migrated, "another block's key of that name stays"
        )

    def test_center_frequency_is_left_alone(self):
        self.assertIn("      frequency: [107000000]", migrate(BEFORE)[0])

    def test_only_the_value_type_survives(self):
        self.assertEqual(
            migrate_id("gr::blocks::math::Add<float32, std::plus<float32>>"),
            "gr::blocks::math::Add<float32>",
        )
        self.assertEqual(
            migrate_id("gr::blocks::sdr::SoapySink<complex<float32>, 1UZ>"),
            "gr::blocks::sdr::SoapySink<complex<float32>>",
        )

    def test_unchanged_ids_report_nothing(self):
        self.assertIsNone(migrate_id("gr::blocks::math::Add<float32>"))
        self.assertIsNone(migrate_id("gr::blocks::filter::BasicFilterProto<float32>"))
        self.assertIsNone(
            migrate_id(
                "gr::blocks::math::MathOpMultiPortImpl<float32, std::plus<float32>>"
            )
        )

    def test_the_writers_layout_is_read_by_the_key_renames(self):
        migrated, changes = migrate(WRITER_BEFORE)
        self.assertEqual(
            migrated, WRITER_BEFORE.replace(" frequency:", " tone_frequency:")
        )
        self.assertEqual(changes, [(7, "frequency -> tone_frequency")])

    def test_the_writers_layout_is_read_by_the_flow_map_step(self):
        before = WRITER_BEFORE.replace(
            '    parameters: \n      name:  "tone"\n      frequency: !!float32 440\n',
            "    parameters: {name: tone, frequency: 440}\n",
        )
        migrated, changes = expand_flow_parameters(before)
        self.assertIn(
            "    parameters:\n      name: tone\n      frequency: 440\n  - \n", migrated
        )
        self.assertEqual(changes, [(5, "parameters: one-line map -> block lines")])

    def test_the_writers_layout_is_read_by_the_rotator_step(self):
        migrated, changes = migrate_rotator(WRITER_BEFORE)
        self.assertIn(
            '      name:  "rot"\n      frequency_shift: !!float32 15.9154943\n',
            migrated,
        )
        self.assertEqual(len(changes), 1)
        self.assertEqual(changes[0][0], 13)

    def test_the_writers_layout_is_read_by_the_context_step(self):
        migrated, changes, notes = migrate_contexts(WRITER_BEFORE)
        self.assertTrue(
            migrated.endswith(
                "  - \n"
                '    id:  "gr::blocks::basic::FunctionGenerator<float32>"\n'
                '    unique_name:  "fg#0"\n'
                "    parameters:\n"
                '      name:  "fg"\n'
                "      segments:\n"
                "        a:\n"
                "          duration: !!float32 0\n"
                "          final_value: !!float32 0\n"
                "          impulse_time0: !!float32 0\n"
                "          impulse_time1: !!float32 0\n"
                "          phase: !!float32 0\n"
                "          round_off_time: !!float32 0\n"
                "          seed: !!uint64 0\n"
                '          signal_type: "Const"\n'
                "          start_value: !!float32 3\n"
                "          tone_frequency: !!float32 0\n"
                "    tag_couplings:\n"
                "      segment: gr:context\n"
                "connections:  []\n"
            ),
            migrated,
        )
        self.assertEqual(notes, [(16, RESTART_NOTE)])
        dropped = [
            description[len("context 'a': ") : -len(" dropped")]
            for _, description in changes
            if description.startswith("context 'a': ")
        ]
        self.assertEqual(
            dropped,
            ["chunk_size", "context", "sample_rate", "signal_trigger"]
            + ["trigger_meta_info", "trigger_name", "trigger_offset", "trigger_time"],
            "a segment keeps the waveform's keys alone",
        )

    def test_a_flow_map_that_names_no_changed_key_stays(self):
        self.assertEqual(
            migrate_graph(
                "blocks:\n"
                "  - id: gr::blocks::math::Add<float32, std::plus<float32>>\n"
                "    parameters: {name: sum}\n"
            ),
            (
                "blocks:\n"
                "  - id: gr::blocks::math::Add<float32>\n"
                "    parameters: {name: sum}\n",
                [
                    (
                        2,
                        "id gr::blocks::math::Add<float32, std::plus<float32>> -> gr::blocks::math::Add<float32>",
                    )
                ],
                [],
            ),
        )

    def test_layouts_that_lose_values_are_refused_naming_the_line(self):
        signal_generator = (
            "blocks:\n  - id: gr::blocks::basic::SignalGenerator<float32>\n"
        )
        layouts = (
            # one context at two times: one segment would keep the values of the second
            GENERATOR_BEFORE.replace("context: two", "context: one"),
            # a flow map that takes no further line
            GENERATOR_BEFORE + '    tag_couplings: {trigger: "my:trigger"}\n',
            # a flow map of parameters over two lines, and one on the line after its key
            signal_generator + "    parameters: {name: tone,\n      frequency: 440}\n",
            signal_generator + "    parameters:\n      {name: tone, frequency: 440}\n",
            # a block item written as a flow map
            "blocks:\n  - {id: gr::blocks::math::Rotator<complex<float32>>, parameters: {phase_increment: 1}}\n",
        )
        refused = []
        for layout in layouts:
            try:
                migrate_graph(layout)
                refused.append(None)
            except LayoutRefused as refusal:
                refused.append(refusal.args[0])
        self.assertEqual(refused, [14, 22, 3, 4, 2])

    def test_comment_lines_end_no_item(self):
        migrated, changes, _ = migrate_graph(
            "blocks:\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "    parameters:\n"
            "      name: tone\n"
            "# a comment at the first column\n"
            "      frequency: !!float32 440\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "  # a comment at the dash's column\n"
            "    parameters:\n"
            "      frequency: 5\n"
        )
        self.assertEqual(
            [number for number, _ in changes], [6, 10], "both generators migrate"
        )
        self.assertNotIn(" frequency:", migrated)

    def test_quoted_keys_are_read_and_keep_their_quotes(self):
        migrated, _, _ = migrate_graph(
            "blocks:\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "    parameters:\n"
            '      "frequency": 440\n'
            "  - id: gr::blocks::math::Rotator<std::complex<float>>\n"
            "    parameters:\n"
            '      "phase_increment": 0.5\n'
        )
        self.assertEqual(
            migrated,
            "blocks:\n"
            "  - id: gr::blocks::basic::SignalGenerator<float32>\n"
            "    parameters:\n"
            '      "tone_frequency": 440\n'
            "  - id: gr::blocks::math::Rotator<std::complex<float>>\n"
            "    parameters:\n"
            '      "frequency_shift": {!r}\n'.format(
                float("{:.9g}".format(0.5 / (2 * math.pi)))
            ),
        )

    def test_changes_name_the_lines_of_the_input(self):
        _, changes, _ = migrate_graph(ROTATORS_BEFORE)
        self.assertEqual(
            changes,
            [
                (13, "parameters: one-line map -> block lines"),
                (5, "phase_increment dropped: frequency_shift is given"),
                (
                    10,
                    "phase_increment !!float32 -0.25 -> frequency_shift !!float32 -79577.4715",
                ),
                (13, "phase_increment 0.1 -> frequency_shift 0.0159154943"),
            ],
        )

    def test_line_ends_are_kept(self):
        migrated = migrate_graph(GENERATOR_BEFORE)[0]
        unchanged = migrated.replace("\n", "\r\n", 3)[:-1]
        self.assertEqual(migrate_graph(unchanged)[0], unchanged)
        cases = (
            # CRLF stays CRLF, on the lines the migration writes too
            (GENERATOR_BEFORE.replace("\n", "\r\n"), migrated.replace("\n", "\r\n")),
            # a last line without a newline stays so
            (GENERATOR_BEFORE[:-1], migrated[:-1]),
            # a file no step changes keeps its bytes, mixed ends and all
            (unchanged, unchanged),
        )
        with tempfile.TemporaryDirectory() as directory:
            graph = os.path.join(directory, "graph.grc")
            for before, after in cases:
                with open(graph, "wb") as handle:
                    handle.write(before.encode("utf-8"))
                with contextlib.redirect_stdout(io.StringIO()):
                    main(["--in-place", graph])
                with open(graph, "rb") as handle:
                    self.assertEqual(handle.read().decode("utf-8"), after)


if __name__ == "__main__":
    sys.exit(main())
