"""Command parsing and validation helpers for the interactive operator CLI."""

from __future__ import annotations

from dataclasses import dataclass
import shlex
from typing import List, Union

VALID_MODES = ('start', 'pause', 'resume', 'stop', 'search', 'reset', 'fault')


@dataclass(frozen=True)
class LockTargetCommand:
    lock: bool
    target_id: int = 0
    target_class: str = ''
    norm_x: float = 0.0
    norm_y: float = 0.0


@dataclass(frozen=True)
class TrackingModeCommand:
    command: str


@dataclass(frozen=True)
class SafetyEstopCommand:
    engage: bool
    reason: str = 'Operator CLI E-Stop'


@dataclass(frozen=True)
class StatusCommand:
    pass


@dataclass(frozen=True)
class HelpCommand:
    pass


@dataclass(frozen=True)
class QuitCommand:
    pass


CLICommand = Union[
    LockTargetCommand,
    TrackingModeCommand,
    SafetyEstopCommand,
    StatusCommand,
    HelpCommand,
    QuitCommand,
]


def parse_repl_line(line: str) -> CLICommand:
    """Parse a single interactive REPL line into a structured CLICommand."""
    tokens = shlex.split(line.strip())
    if not tokens:
        return HelpCommand()

    head = tokens[0].lower()
    args = tokens[1:]

    if head in ('h', 'help', '?'):
        return HelpCommand()
    if head in ('q', 'quit', 'exit'):
        return QuitCommand()
    if head == 'status':
        return StatusCommand()

    if head == 'unlock':
        return LockTargetCommand(lock=False)

    if head == 'lock':
        if not args:
            return LockTargetCommand(lock=True, target_class='person')
        if len(args) == 1:
            try:
                tid = int(args[0])
                return LockTargetCommand(lock=True, target_id=tid)
            except ValueError:
                return LockTargetCommand(lock=True, target_class=args[0])
        raise ValueError('Usage: lock [target_id | class_name]')

    if head == 'point':
        if len(args) != 2:
            raise ValueError('Usage: point <norm_x> <norm_y>')
        nx = float(args[0])
        ny = float(args[1])
        if not (0.0 <= nx <= 1.0 and 0.0 <= ny <= 1.0):
            raise ValueError('Normalized coordinates must be within [0.0, 1.0]')
        return LockTargetCommand(lock=True, norm_x=nx, norm_y=ny)

    if head in VALID_MODES:
        return TrackingModeCommand(command=head)
    if head == 'mode':
        if len(args) != 1 or args[0].lower() not in VALID_MODES:
            raise ValueError(f'Usage: mode <{"|".join(VALID_MODES)}>')
        return TrackingModeCommand(command=args[0].lower())

    if head == 'estop':
        reason = ' '.join(args) if args else 'Operator CLI E-Stop engaged'
        return SafetyEstopCommand(engage=True, reason=reason)
    if head in ('release', 'unestop'):
        reason = ' '.join(args) if args else 'Operator CLI E-Stop released'
        return SafetyEstopCommand(engage=False, reason=reason)

    raise ValueError(f'Unknown command: "{head}". Type "help" for options.')


def parse_cli_argv(argv: List[str]) -> Optional[CLICommand]:
    """Parse one-shot CLI arguments; returns None when interactive REPL mode is requested."""
    if not argv:
        return None

    head = argv[0].lower()
    rest = argv[1:]
    if head in ('--repl', 'repl'):
        return None
    if head in ('-h', '--help', 'help'):
        return HelpCommand()
    if head == 'status':
        return StatusCommand()
    if head == 'unlock':
        return LockTargetCommand(lock=False)

    if head == 'lock':
        tid = 0
        tclass = ''
        nx, ny = 0.0, 0.0
        i = 0
        while i < len(rest):
            tok = rest[i]
            if tok == '--id' and i + 1 < len(rest):
                tid = int(rest[i + 1])
                i += 2
            elif tok == '--class' and i + 1 < len(rest):
                tclass = rest[i + 1]
                i += 2
            elif tok == '--point' and i + 2 < len(rest):
                nx = float(rest[i + 1])
                ny = float(rest[i + 2])
                if not (0.0 <= nx <= 1.0 and 0.0 <= ny <= 1.0):
                    raise ValueError('Point coordinates must be in [0.0, 1.0]')
                i += 3
            else:
                raise ValueError(f'Invalid lock argument: {tok}')
        if tid == 0 and not tclass and nx == 0.0 and ny == 0.0:
            tclass = 'person'
        return LockTargetCommand(lock=True, target_id=tid, target_class=tclass, norm_x=nx, norm_y=ny)

    if head == 'mode':
        if len(rest) != 1 or rest[0].lower() not in VALID_MODES:
            raise ValueError(f'Usage: mode <{"|".join(VALID_MODES)}>')
        return TrackingModeCommand(command=rest[0].lower())

    if head == 'estop':
        engage = True
        reason = 'Operator CLI E-Stop'
        i = 0
        while i < len(rest):
            tok = rest[i]
            if tok == '--engage':
                engage = True
                i += 1
            elif tok == '--release':
                engage = False
                i += 1
            elif tok == '--reason' and i + 1 < len(rest):
                reason = rest[i + 1]
                i += 2
            else:
                raise ValueError(f'Invalid estop argument: {tok}')
        return SafetyEstopCommand(engage=engage, reason=reason)

    return parse_repl_line(' '.join(argv))
