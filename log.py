"""Simple logging with levels"""

import config

LEVELS = {"debug": 0, "info": 1, "error": 2}


def _level():
    return LEVELS.get(config.LOG_LEVEL, 1)


def debug(msg):
    if _level() <= 0:
        print(f"[DEBUG] {msg}")


def info(msg):
    if _level() <= 1:
        print(msg)


def error(msg):
    if _level() <= 2:
        print(f"[ERROR] {msg}")
