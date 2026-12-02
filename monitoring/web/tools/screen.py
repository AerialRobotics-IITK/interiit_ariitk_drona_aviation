"""The console pane: the links stay at the top, the log runs underneath. The whole log is also written to a file."""
import shutil
import sys
import textwrap
import threading
import time

COLOURS = {"info": "", "ok": "\033[32m", "warn": "\033[93m", "error": "\033[1;91m"}
RESET = "\033[0m"
KEEP = 400


class Screen:
    def __init__(self, header, log_file=None, out=None, size=None):
        self.header = header  # () -> [(text, style)]
        self.out = out or sys.__stdout__
        self.size = size or (lambda: shutil.get_terminal_size((100, 24)))
        self.lines = []  # (clock, text, level)
        self.file = open(log_file, "a", buffering=1) if log_file else None
        self.lock = threading.Lock()
        self.drawn = None

    def log(self, text, level="info"):
        for part in str(text).replace("\r", "").split("\n"):
            part = "".join(c for c in part if c >= " ")  # no escape sequences from other programs
            if not part.strip():
                continue
            if level == "info" and part.lstrip().startswith("WARNING"):
                level = "warn"
            clock = time.strftime("%H:%M:%S")
            with self.lock:
                self.lines.append((clock, part, level))
                del self.lines[:-KEEP]
                if self.file:
                    self.file.write("%s %-5s %s\n" % (clock, level, part))
        self.draw()

    def frame(self, width, height):
        """the screen as a list of at most `height` lines"""
        top = ["%s%s%s" % (style, text[:width], RESET if style else "") for text, style in self.header()]
        top.append("\033[90m" + "─" * width + RESET)
        room = max(0, height - len(top))
        body = []
        for clock, text, level in reversed(self.lines):
            parts = textwrap.wrap(text, max(20, width - 9), replace_whitespace=False, drop_whitespace=False) or [""]
            colour = COLOURS.get(level, "")
            rows = ["\033[90m%s%s %s%s%s" % (clock if i == 0 else " " * 8, RESET, colour, p, RESET if colour else "")
                    for i, p in enumerate(parts)]
            body = rows + body
            if len(body) >= room:
                break
        return (top + (body[-room:] if room else []))[:height]

    def draw(self, only_if_changed=False):
        width, height = self.size()
        with self.lock:
            rows = self.frame(width, height)
            if only_if_changed and (width, height, rows) == self.drawn:
                return
            self.drawn = (width, height, rows)
            # home, each line cleared to its end, the rest of the screen cleared: no flicker
            self.out.write("\033[?25l\033[H" + "\033[K\n".join(rows) + "\033[K\033[J")
            self.out.flush()

    def close(self):
        self.out.write("\033[?25h\n")
        self.out.flush()
        if self.file:
            self.file.close()
