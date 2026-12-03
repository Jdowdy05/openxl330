#!/usr/bin/env python3
"""release_gate.py: refuse to publish anything sensitive or unneeded.

The gate checks what a push or a release would actually publish:

  * a git tree (the commit a branch or tag points at), against a strict per-repository ALLOWLIST of paths, a DENYLIST
    (deny wins over allow), size limits, binary kinds, image metadata, firmware pinning and "is it referenced" rules;
  * the history about to be pushed: every commit not yet on the public remote, its author, committer, trailers and
    message, and every file version any of those commits adds (a file added and deleted again is still published);
  * built distributions (wheel and sdist): their member lists, their contents, their metadata, and that every member
    is byte-identical to the file in the git tree (nothing from an untracked working-directory file leaks in);
  * content detectors on every file: personal data (home paths, e-mail addresses, device serials, host names), the
    maintainers' private term list, secrets (known token formats, key blocks, credential assignments, high entropy),
    the private codec constants (by digest only), bytes or lines copied from private material (by sampled hashes
    only), install receipts and wire logs, CRC-readout helpers, and agent-process wording.

Private inputs never live in a repository. They are read from files outside it, given by option or environment:
    terms        RELEASE_GATE_TERMS            id<TAB>category<TAB>regex per line (case-insensitive)
    codec        RELEASE_GATE_CODEC_DIGESTS or OPENXL330_CODEC_DIGESTS   SHA-256 hex digests, one per line
    fingerprints RELEASE_GATE_FINGERPRINTS     sampled block/line hashes of private material (see build-private)
    RELEASE_GATE_PRIVATE_DIR                   a folder holding terms.tsv, codec-digests.txt, fingerprints.txt
Reports name a private match only by its id and category, never by its text, value or digest.

Exit status: 0 = pass, 1 = blocked, 2 = error (bad config, git failure, required private input missing).

Subcommands:
    scan           scan a ref (plus its unpushed history) and/or distributions
    hook           git pre-push hook: reads "<local ref> <local sha> <remote ref> <remote sha>" lines on stdin
    build-private  build the sampled fingerprint files from local private material (local use only)
"""

from __future__ import annotations

import argparse
import ast
import base64
import binascii
import bisect
import dataclasses
import hashlib
import io
import json
import math
import os
import re
import struct
import subprocess
import sys
import tarfile
import zipfile
import zlib
from pathlib import Path, PurePosixPath

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - Python 3.10
    tomllib = None

GATE_VERSION = "1.0.0"
ZERO_SHA = "0" * 40
SEVERITIES = ("block", "warn", "note")


class GateError(Exception):
    """A configuration, git or input problem: the gate cannot give a verdict (exit 2)."""


# ------------------------------------------------------------------------------------------------------------ globs
def _expand_braces(pattern):
    match = re.search(r"\{([^{}]*)\}", pattern)
    if not match:
        return [pattern]
    head, tail = pattern[:match.start()], pattern[match.end():]
    out = []
    for alternative in match.group(1).split(","):
        out.extend(_expand_braces(head + alternative + tail))
    return out


def _glob_regex(pattern):
    directory = pattern.endswith("/")
    body = pattern.strip("/")
    anchored = "/" in body or pattern.startswith("/")                     # gitignore-like: a pattern without "/" matches the basename anywhere
    out, i = [], 0
    while i < len(body):
        c = body[i]
        if body.startswith("**/", i):
            out.append("(?:.*/)?")
            i += 3
            continue
        if body.startswith("**", i):
            out.append(".*")
            i += 2
            continue
        if c == "*":
            out.append("[^/]*")
        elif c == "?":
            out.append("[^/]")
        elif c == "[":
            j = body.find("]", i + 1)
            if j > i + 1:
                inner = body[i + 1:j]
                if inner.startswith("!"):
                    inner = "^" + inner[1:]
                out.append("[" + inner.replace("\\", "\\\\") + "]")
                i = j + 1
                continue
            out.append(re.escape(c))
        else:
            out.append(re.escape(c))
        i += 1
    if directory:
        regex = "".join(out) + "/.*"
    elif anchored:
        regex = "".join(out)
    else:
        regex = "".join(out) + "(?:/.*)?"           # a bare name also matches a directory of that name
    return re.compile(("^" if anchored else "^(?:.*/)?") + regex + "$")


class Glob:
    """Path patterns: '*' and '?' stay within one path segment, '**' crosses segments, '{a,b}' alternates, a pattern
    without '/' matches a file or directory name at any depth, a pattern ending in '/' matches everything below."""

    def __init__(self, patterns):
        if isinstance(patterns, str):
            patterns = [patterns]
        self.patterns = list(patterns)
        self._regexes = [_glob_regex(p) for pattern in self.patterns for p in _expand_braces(pattern)]

    def __call__(self, path):
        return any(r.match(path) for r in self._regexes)

    def __bool__(self):
        return bool(self.patterns)


# ------------------------------------------------------------------------------------------------------------ model
@dataclasses.dataclass
class Item:
    path: str
    data: bytes
    where: str                 # "tree main", "commit 1a2b3c4d5e", "wheel x.whl", "sdist x.tar.gz", "dir ..."
    mode: str = "100644"
    blob: str = ""             # git blob id when known (cache key)
    scope: str = "tree"        # tree | history | dist
    rule_path: str = ""        # the git-tree path that path rules use (a wheel member's source path)


@dataclasses.dataclass
class Finding:
    detector: str
    where: str
    path: str
    message: str               # already redacted: never the private text, value or digest
    line: int | None = None
    severity: str = "block"
    match: str = dataclasses.field(default="", repr=False)   # raw text for waiver matching; never printed
    waived_by: str | None = None
    context: str = dataclasses.field(default="", repr=False)  # the source line, for line waivers; never printed

    def key(self):
        return (self.detector, self.where, self.path, self.line, self.message)

    def location(self):
        loc = self.path or "(metadata)"
        return f"{loc}:{self.line}" if self.line else loc


def redact(text, keep=2):
    text = " ".join(str(text).split())
    if len(text) <= keep + 1:
        return "…"
    return f"{text[:keep]}…[{len(text)} chars]"


def _line_index(text):
    starts = [0]
    starts.extend(m.end() for m in re.finditer("\n", text))
    return starts


def _line_of(starts, offset):
    return bisect.bisect_right(starts, offset)


def as_text(data):
    if b"\0" in data[:65536]:
        return None
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError:
        return None


def shannon(s):
    if not s:
        return 0.0
    counts = {}
    for ch in s:
        counts[ch] = counts.get(ch, 0) + 1
    n = len(s)
    return -sum(c / n * math.log2(c / n) for c in counts.values())


# ------------------------------------------------------------------------------------------------------- binary kinds
MEDIA_KINDS = {"png", "jpeg", "gif", "webp", "ico", "svg"}
MEDIA_MIN_BLOCK_HITS = 8         # matching private blocks needed before a media file counts as a copy
FIRMWARE_EXTENSIONS = {".bin", ".enc", ".ecp", ".hex", ".ihex", ".srec", ".s19", ".elf", ".axf", ".dfu",
                       ".img", ".fw", ".uf2"}


def looks_like_cortex_m(data):
    if len(data) < 64:
        return False
    sp, reset = struct.unpack_from("<II", data, 0)
    if not (0x20000000 <= sp <= 0x20100000 and sp % 4 == 0 and reset & 1):
        return False
    r = reset & ~1
    return 0x08000000 <= r < 0x08200000 or 0x100 <= r < 0x00200000 or 0x10000000 <= r < 0x10200000


def sniff(data, text):
    """The file's kind from its bytes (not its name)."""
    if text is not None:
        head = text[:2048].lstrip().lower()
        if "<svg" in head[:1024] and (head.startswith("<svg") or head.startswith("<?xml") or head.startswith("<!--")):
            return "svg"
        lines = [ln for ln in text.splitlines()[:50] if ln.strip()]
        if lines and sum(bool(re.fullmatch(r":[0-9A-Fa-f]{10,}", ln.strip())) for ln in lines) >= max(3, len(lines) // 2):
            return "intel-hex"
        if lines and sum(bool(re.fullmatch(r"S[0-9][0-9A-Fa-f]{6,}", ln.strip())) for ln in lines) >= max(3, len(lines) // 2):
            return "srec"
        if head.startswith("solid ") and "facet normal" in text[:4096]:
            return "stl"
        return "text"
    sigs = [
        (b"\x89PNG\r\n\x1a\n", "png"), (b"\xff\xd8\xff", "jpeg"), (b"GIF87a", "gif"), (b"GIF89a", "gif"),
        (b"%PDF", "pdf"), (b"PK\x03\x04", "zip"), (b"PK\x05\x06", "zip"), (b"\x1f\x8b", "gzip"),
        (b"BZh", "bzip2"), (b"\xfd7zXZ\x00", "xz"), (b"7z\xbc\xaf\x27\x1c", "7z"), (b"Rar!", "rar"),
        (b"\x7fELF", "elf"), (b"MZ", "pe"), (b"\xfe\xed\xfa\xce", "macho"), (b"\xfe\xed\xfa\xcf", "macho"),
        (b"\xce\xfa\xed\xfe", "macho"), (b"\xcf\xfa\xed\xfe", "macho"), (b"\xca\xfe\xba\xbe", "macho"),
        (b"SQLite format 3\x00", "sqlite"), (b"\x00\x00\x01\x00", "ico"), (b"ID3", "mp3"), (b"OggS", "ogg"),
        (b"fLaC", "flac"), (b"wOFF", "woff"), (b"wOF2", "woff2"), (b"\x00\x01\x00\x00", "ttf"), (b"OTTO", "otf"),
        (b"!<arch>\n", "ar"), (b"\xd0\xcf\x11\xe0", "ole"), (b"\x80\x04\x95", "pickle"),
    ]
    for sig, kind in sigs:
        if data.startswith(sig):
            return kind
    if data[:4] == b"RIFF" and data[8:12] == b"WEBP":
        return "webp"
    if data[4:8] == b"ftyp":
        return "mp4"
    if len(data) >= 84 and data[:5] != b"solid" and struct.unpack_from("<I", data, 80)[0] * 50 + 84 == len(data):
        return "stl"
    if looks_like_cortex_m(data):
        return "cortex-m-image"
    return "data"


# ------------------------------------------------------------------------------------------------- image metadata
PNG_HARMLESS = {b"IHDR", b"PLTE", b"IDAT", b"IEND", b"tRNS", b"gAMA", b"cHRM", b"sRGB", b"iCCP", b"sBIT", b"pHYs",
                b"bKGD", b"hIST", b"sPLT", b"acTL", b"fcTL", b"fdAT", b"cICP", b"mDCV", b"cLLI", b"mDCv", b"cLLi"}


def png_metadata(data):
    """[(label, text_payload)] for every PNG chunk that can carry metadata, plus trailing bytes after IEND."""
    out, pos = [], 8
    while pos + 8 <= len(data):
        length, kind = struct.unpack_from(">I4s", data, pos)
        body = data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if kind in (b"tEXt", b"zTXt", b"iTXt"):
            key, _, rest = body.partition(b"\0")
            if kind == b"zTXt":
                try:
                    rest = zlib.decompress(rest[1:])
                except zlib.error:
                    rest = b""
            elif kind == b"iTXt" and len(rest) >= 2:
                flag, _method = rest[0], rest[1]
                rest = rest[2:]
                _lang, _, rest = rest.partition(b"\0")
                _tkey, _, rest = rest.partition(b"\0")
                if flag:
                    try:
                        rest = zlib.decompress(rest)
                    except zlib.error:
                        rest = b""
            out.append((f"PNG {kind.decode()} chunk '{key.decode('latin-1')[:40]}'", rest))
        elif kind == b"eXIf":
            out.append(("PNG eXIf (EXIF) chunk", body))
        elif kind not in PNG_HARMLESS:
            out.append((f"PNG private/unknown chunk '{kind.decode('latin-1')}'", body))
        if kind == b"IEND":
            break
    if pos < len(data) and data[pos:].strip(b"\0"):
        out.append((f"{len(data) - pos} bytes after the PNG IEND chunk", data[pos:]))
    return out


def jpeg_metadata(data):
    out, pos = [], 2
    while pos + 4 <= len(data):
        if data[pos] != 0xFF:
            break
        marker = data[pos + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            pos += 2
            continue
        if marker == 0xD9:
            pos += 2
            break
        length = struct.unpack_from(">H", data, pos + 2)[0]
        body = data[pos + 4:pos + 2 + length]
        if marker == 0xDA:                                   # start of scan: skip entropy-coded data to EOI
            end = data.rfind(b"\xff\xd9")
            pos = end + 2 if end > pos else len(data)
            break
        if marker == 0xE1:
            label = "JPEG APP1 EXIF" if body.startswith(b"Exif") else "JPEG APP1 XMP/other"
            out.append((label, body))
        elif marker == 0xED:
            out.append(("JPEG APP13 Photoshop/IPTC", body))
        elif marker == 0xFE:
            out.append(("JPEG COM comment", body))
        elif 0xE3 <= marker <= 0xEF and marker != 0xEE:
            out.append((f"JPEG APP{marker - 0xE0} segment", body))
        pos += 2 + length
    if pos < len(data) and data[pos:].strip(b"\0"):
        out.append((f"{len(data) - pos} bytes after the JPEG EOI marker", data[pos:]))
    return out


def gif_metadata(data):
    out = []
    if len(data) < 13:
        return out
    flags = data[10]
    pos = 13 + (3 * (2 << (flags & 7)) if flags & 0x80 else 0)

    def sub_blocks(p):
        chunks = []
        while p < len(data):
            n = data[p]
            p += 1
            if n == 0:
                break
            chunks.append(data[p:p + n])
            p += n
        return b"".join(chunks), p

    while pos < len(data):
        b = data[pos]
        if b == 0x3B:
            pos += 1
            break
        if b == 0x21 and pos + 1 < len(data):
            label = data[pos + 1]
            if label == 0xF9:                                 # graphic control
                _, pos = sub_blocks(pos + 2)
                continue
            if label == 0xFF:
                ident = data[pos + 3:pos + 3 + data[pos + 2]]
                payload, pos = sub_blocks(pos + 3 + data[pos + 2])
                if ident[:8] not in (b"NETSCAPE", b"ANIMEXTS", b"ICCRGBG1"):
                    out.append((f"GIF application extension '{ident.decode('latin-1')}'", payload))
                continue
            if label == 0xFE:
                payload, pos = sub_blocks(pos + 2)
                out.append(("GIF comment extension", payload))
                continue
            if label == 0x01:
                payload, pos = sub_blocks(pos + 2)
                out.append(("GIF plain-text extension", payload))
                continue
            _, pos = sub_blocks(pos + 2)
            continue
        if b == 0x2C and pos + 10 <= len(data):
            iflags = data[pos + 9]
            pos += 10 + (3 * (2 << (iflags & 7)) if iflags & 0x80 else 0)
            pos += 1                                          # LZW minimum code size
            _, pos = sub_blocks(pos)
            continue
        break
    if pos < len(data) and data[pos:].strip(b"\0"):
        out.append((f"{len(data) - pos} bytes after the GIF trailer", data[pos:]))
    return out


SVG_METADATA = re.compile(r"(?is)<metadata\b|\b(?:inkscape|sodipodi):[\w-]+=|<rdf:RDF\b|xmlns:(?:inkscape|sodipodi|"
                          r"sketch|serif|figma)=|<!--")


def svg_metadata(text):
    return [(f"SVG metadata/editor attribute '{m.group(0)[:30]}'", text[m.start():m.start() + 400].encode())
            for m in SVG_METADATA.finditer(text)]


def image_metadata(kind, data, text):
    if kind == "png":
        return png_metadata(data)
    if kind == "jpeg":
        return jpeg_metadata(data)
    if kind == "gif":
        return gif_metadata(data)
    if kind == "svg" and text is not None:
        return svg_metadata(text)
    if kind == "webp":
        return [("WebP EXIF/XMP chunk", data)] if b"EXIF" in data[:4096] or b"XMP " in data[:4096] else []
    return []


# -------------------------------------------------------------------------------------------- personal & secrets
HOME_PLACEHOLDER = (r"(?!(?:runner|runneradmin|user|username|you|me|name|someone|example|USER|USERNAME|NAME|"
                    r"<[^>/]*>|\$\w+|\$\{[^}]*\}|\{[^}]*\}|\.\.\.|…|x+|X+)(?:[/\\\s'\"`),;:\]]|$))")
PERSONAL_PATTERNS = [
    ("personal.home-path", "home directory path",
     re.compile(r"(?<![\w.$-])(?:/Users|/home|/var/home)/" + HOME_PLACEHOLDER + r"[A-Za-z0-9._-]+")),
    ("personal.home-path", "home directory path",
     re.compile(r"(?i)\b[A-Z]:(?:\\\\|\\|/)Users(?:\\\\|\\|/)" + HOME_PLACEHOLDER.replace("(?!", "(?!(?:public|default)\\b|", 1)
                + r"[A-Za-z0-9._-]+")),
    ("personal.email", "e-mail address",
     re.compile(r"(?<![\w.+-])[A-Za-z0-9][A-Za-z0-9._%+-]*@[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}\b")),
    ("personal.serial", "FTDI adapter serial",
     re.compile(r"\bFT(?=[0-9A-Z]{0,5}[0-9])(?![X0]{6}\b)[0-9A-Z]{6}\b")),
    ("personal.serial", "USB serial device name",
     re.compile(r"\b(?:cu|tty)\.usbserial-(?![Xx]+\b)(?=[A-Za-z0-9]*[0-9])[A-Za-z0-9]{5,}")),
    ("personal.serial", "USB modem device name with a serial",
     re.compile(r"\busbmodem(?![Xx]+\b)(?=[0-9A-Fa-f]*[A-Fa-f])[0-9A-Fa-f]{8,}")),
    ("personal.serial", "CH34x device serial", re.compile(r"\bwchusbserial[0-9]{3,}")),
    ("personal.mac-address", "MAC address", re.compile(r"(?<![\w:])(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}(?![\w:])")),
    ("personal.hostname", "personal computer name",
     re.compile(r"(?i)\b[\w-]+?-(?:macbook(?:-pro|-air)?|imac(?:-pro)?|mac-mini|mac-studio|mac-pro|thinkpad|"
                r"desktop-[0-9a-z]{6,})(?:-\d+)?(?:\.local)?\b")),
]
DEFAULT_ALLOWED_EMAILS = [r"(?i)^noreply@", r"(?i)@users\.noreply\.github\.com$", r"(?i)@example\.(?:com|org|net)$",
                          r"(?i)^git@github\.com$", r"(?i)@localhost$", r"(?i)@noreply\.github\.com$"]

SECRET_SIGNATURES = [
    ("private key block", re.compile(r"-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY(?: BLOCK)?-----")),
    ("GitHub token", re.compile(r"\b(?:gh[pousr]_[A-Za-z0-9]{36,}|github_pat_[A-Za-z0-9_]{50,})\b")),
    ("PyPI token", re.compile(r"\bpypi-AgE[A-Za-z0-9_-]{40,}")),
    ("AWS access key id", re.compile(r"\b(?:AKIA|ASIA)[0-9A-Z]{16}\b")),
    ("Slack token", re.compile(r"\bxox[abposr]-[A-Za-z0-9-]{10,}")),
    ("Anthropic API key", re.compile(r"\bsk-ant-[A-Za-z0-9_-]{20,}")),
    ("OpenAI-style API key", re.compile(r"\bsk-(?:proj-|svcacct-)?[A-Za-z0-9_-]{32,}")),
    ("Google API key", re.compile(r"\bAIza[0-9A-Za-z_-]{35}\b")),
    ("Stripe live key", re.compile(r"\b[rs]k_live_[0-9A-Za-z]{20,}")),
    ("Hugging Face token", re.compile(r"\bhf_[A-Za-z0-9]{34,}\b")),
    ("npm token", re.compile(r"\bnpm_[A-Za-z0-9]{36}\b")),
    ("JSON web token", re.compile(r"\beyJ[A-Za-z0-9_-]{10,}\.eyJ[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}")),
    ("URL with embedded credentials", re.compile(r"\b[a-z][a-z0-9+.-]{1,15}://[^\s/:@'\"<>]{1,64}:[^\s/@'\"<>]{3,64}@[\w.-]+")),
    ("Discord/Telegram bot token", re.compile(r"\b\d{8,10}:AA[A-Za-z0-9_-]{33}\b")),
]
CREDENTIAL_ASSIGNMENT = re.compile(
    r"(?i)\b([\w.-]*?(?:api[_-]?key|apikey|secret|token|passw(?:or)?d|passwd|pwd|auth[_-]?key|access[_-]?key|"
    r"private[_-]?key|client[_-]?secret|credential)s?)[\"']?\s*(?:=|:|:=|=>)\s*[bru]?[\"']([^\"'\s]{12,})[\"']")
PLACEHOLDER_VALUE = re.compile(r"(?i)^(?:\$\{\{.*\}\}|\$\{?\w+\}?|%\w+%|<[^>]*>|x{4,}|\*{4,}|\.{3,}|changeme\w*|"
                               r"example\w*|dummy\w*|placeholder\w*|your[_-]\w*|redacted\w*|fake\w*|test\w*|none|null)$")
HIGH_ENTROPY_TOKEN = re.compile(r"(?<![A-Za-z0-9+/_=-])[A-Za-z0-9+/_-]{32,}={0,2}(?![A-Za-z0-9+/_=-])")

INTERNAL_PATTERNS = [
    ("agent tooling", re.compile(r"(?i)\bsubagents?\b|\bsuperpowers\b|\.superpowers\b|\bfix[- ]wave\b")),
    ("session reference", re.compile(r"(?i)\b(?:main|side|gui|deployment|release-review|codex|claude|arm|bench) "
                                     r"sessions?\b|\blocal_[0-9a-f]{8}\b")),
    ("owner process note", re.compile(r"\bOWNER (?:DECISION|ACTION)\b|(?i:\bowner(?:'s)? (?:decision|approval|"
                                      r"request|ruling|asked|chose|said|confirmed)\b)")),
    ("internal planning file", re.compile(r"\b(?:PLAN|RESUME|AGENTS|CLAUDE|HANDOFF|HAND-OVER|LEDGER|RULINGS|"
                                          r"CURRENT_BENCH|START_HERE)(?:[-_][\w.-]*)?\.md\b")),
    ("hand-over note", re.compile(r"(?i)\bhand-?(?:over|off) notes?\b|\bresume note\b")),
    ("private-material marker", re.compile(r"\bPRIVATE\s*[-:\u2014]+\s*(?:do not|never)\b|"
                                           r"(?i:\bprivate (?:research|notes|archive|bundle|reference)s?\b)")),
    ("AI assistant name", re.compile(r"\b(?:Claude|Codex|ChatGPT|Copilot)\b")),
]

RECORD_KEYS = {"fingerprint", "servo_dir", "loader_history", "device_block_before", "wire_uncertain", "in_loader",
               "census", "recovery_note", "failed_step", "nv_id", "loader_crc32", "own_nvm_sha256"}

# CRC-readout helper heuristics (from the openxl330 conftest scanner).
REMOVED_READOUT_NAMES = frozenset({"recover_one", "recover_two", "_inverse_pairs", "StatusStream",
                                   "validate_read_request"})
READOUT_NAME = re.compile(r"(?i)invers|invert|readout|brute|unfold|recover_(one|two)|status_?stream|read_request|"
                          r"oracle|dump_?flash|flash_?dump|read_?back_?flash")
READOUT_TEXT = ("read-only xl330 interface", "application readout", "readout")
CRC_SPACES = frozenset({256, 65536})
CRC_CONSTANTS = frozenset({0x8005, 0xA001, 0xEDB88320, 0x04C11DB7})
# Public wording only (the upload format's name is public); technique words that never appeared in public live in
# the private term list (category codec-wording), so this file does not name them.
CODEC_WORDING = re.compile(r"(?i)\b(?:ecp[_ -]?(?:encode|decode|encoder|decoder|codec)|upload transform constants?|"
                           r"(?:image|firmware|upload) (?:en|de)coder constants?)")


# ------------------------------------------------------------------------------------------------ private inputs
class PrivateInputs:
    def __init__(self):
        self.terms = []                      # [(id, category, regex)]
        self.codec = frozenset()
        self.blocks = {}                     # digest length -> set(bytes)
        self.lines = {}                      # digest length -> {bytes: source id}
        self.block_sources = {}              # 8-byte digest -> source id (full files only)
        self.block_size = 32
        self.min_line = 40
        self.loaded = {}                     # name -> description for the report

    # terms -------------------------------------------------------------------------------------------------
    def load_terms(self, path):
        terms = []
        for number, raw in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
            if not raw.strip() or raw.lstrip().startswith("#"):
                continue
            parts = raw.split("\t")
            if len(parts) != 3:
                raise GateError(f"private terms line {number}: expected id<TAB>category<TAB>regex")
            ident, category, pattern = (p.strip() for p in parts)
            try:
                terms.append((ident, category, re.compile(pattern, re.IGNORECASE)))
            except re.error as exc:
                raise GateError(f"private terms line {number} ({ident}): bad regex: {exc}") from None
        self.terms = terms
        if terms:                            # an empty file (e.g. an unset CI secret) is not "loaded"
            self.loaded["terms"] = f"{len(terms)} private terms"

    # codec ---------------------------------------------------------------------------------------------------
    def load_codec(self, path):
        lines = Path(path).read_text(encoding="utf-8").splitlines()
        self.codec = frozenset(ln.strip().lower() for ln in lines if re.fullmatch(r"[0-9a-fA-F]{64}", ln.strip()))
        if self.codec:
            self.loaded["codec"] = f"{len(self.codec)} codec digests"

    # fingerprints --------------------------------------------------------------------------------------------
    def load_fingerprints(self, path):
        n_blocks = n_lines = 0
        for raw in Path(path).read_text(encoding="utf-8").splitlines():
            raw = raw.strip()
            if not raw or raw.startswith("#"):
                m = re.search(r"block=(\d+)", raw)
                if m:
                    self.block_size = int(m.group(1))
                m = re.search(r"min_line=(\d+)", raw)
                if m:
                    self.min_line = int(m.group(1))
                continue
            parts = raw.split()
            if parts[0] in ("b", "l") and len(parts) >= 2:
                kind, digest, source = parts[0], parts[1], (parts[2] if len(parts) > 2 else "?")
            elif re.fullmatch(r"[0-9a-f]{8,16}", parts[0]):
                kind, digest, source = "b", parts[0], "ci"
            elif re.fullmatch(r"l:[0-9a-f]{8,16}", parts[0]):
                kind, digest, source = "l", parts[0][2:], "ci"
            else:
                raise GateError("fingerprint file: unrecognised line")
            value = bytes.fromhex(digest)
            if kind == "b":
                self.blocks.setdefault(len(value), set()).add(value)
                if len(value) == 8:
                    self.block_sources[value] = source
                n_blocks += 1
            else:
                self.lines.setdefault(len(value), {})[value] = source
                n_lines += 1
        if n_blocks or n_lines:
            self.loaded["fingerprints"] = f"{n_blocks} block and {n_lines} line fingerprints"

    @property
    def any(self):
        return bool(self.terms or self.codec or self.blocks or self.lines)


def block_digest(chunk):
    return hashlib.blake2b(chunk, digest_size=8, person=b"rgate-blk").digest()


def line_digest(normalized):
    return hashlib.blake2b(normalized.encode("utf-8"), digest_size=8, person=b"rgate-line").digest()


def normalize_line(line):
    return " ".join(line.split())


def interesting_block(chunk):
    return len(set(chunk)) >= 10


# ------------------------------------------------------------------------------------------------------- config
KNOWN_TOP = {"name", "description", "policy", "allow", "deny", "size", "binary", "required", "images", "references",
             "readout", "internal", "personal", "secrets", "history", "dist", "waiver", "codec"}


class Rule:
    def __init__(self, entry, section, *, need_patterns=True):
        self.why = str(entry.get("why", "")).strip()
        if not self.why:
            raise GateError(f"config [{section}] entry {entry!r}: every entry needs a 'why'")
        pats = entry.get("patterns", entry.get("paths", []))
        if isinstance(pats, str):
            pats = [pats]
        if need_patterns and not pats:
            raise GateError(f"config [{section}] entry needs 'patterns'")
        self.patterns = list(pats)
        self.glob = Glob(self.patterns)
        self.except_glob = Glob(entry.get("except", []))
        self.entry = entry

    def __call__(self, path):
        return self.glob(path) and not self.except_glob(path)


class Config:
    def __init__(self, path):
        if tomllib is None:
            raise GateError("Python 3.11+ is required (tomllib)")
        self.path = Path(path)
        try:
            raw = tomllib.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, tomllib.TOMLDecodeError) as exc:
            raise GateError(f"cannot read config {path}: {exc}") from None
        unknown = set(raw) - KNOWN_TOP
        if unknown:
            raise GateError(f"config {path}: unknown sections {sorted(unknown)}")
        self.raw = raw
        self.name = raw.get("name", self.path.stem)
        policy = raw.get("policy", {})
        self.max_file_bytes = int(policy.get("max_file_bytes", 1 << 20))
        self.allow = [Rule(e, "allow") for e in raw.get("allow", [])]
        self.deny = [Rule(e, "deny") for e in raw.get("deny", [])]
        self.sizes = [Rule(e, "size") for e in raw.get("size", [])]
        for rule in self.sizes:
            rule.max_bytes = int(rule.entry["max_bytes"])
        self.binaries = [Rule(e, "binary") for e in raw.get("binary", [])]
        for rule in self.binaries:
            rule.kinds = set(rule.entry.get("kinds", []))
        self.required = [Rule(e, "required") for e in raw.get("required", [])]
        images = raw.get("images", {})
        self.manifests = Glob(images.get("manifests", []))
        self.image_marker = images.get("marker", "")
        self.metadata_allow = []
        for entry in images.get("metadata_allow", []):
            rule = Rule(entry, "images.metadata_allow")
            rule.label = re.compile(entry["label"])
            rule.value = re.compile(entry["value"])
            self.metadata_allow.append(rule)
        self.pinned_files = []
        for entry in images.get("pinned", []):
            rule = Rule(entry, "images.pinned")
            if not re.fullmatch(r"[0-9a-f]{64}", str(entry.get("sha256", ""))):
                raise GateError("config [[images.pinned]] needs a sha256")
            self.pinned_files.append(rule)
        st = images.get("source_tree")
        self.source_tree = st
        refs = raw.get("references", {})
        self.ref_targets = Glob(refs.get("targets", []))
        self.ref_sources = Glob(refs.get("sources", ["**"]))
        self.ref_exempt = [Rule(e, "references.exempt") for e in refs.get("exempt", [])]
        readout = raw.get("readout", {})
        self.readout_python = Glob(readout.get("python", []))
        self.readout_crc_home = Glob(readout.get("crc_home", []))
        self.readout_wording = Glob(readout.get("wording", []))
        self.readout_exempt = Glob(readout.get("exempt", []))
        internal = raw.get("internal", {})
        self.internal_exempt = [Rule(e, "internal.exempt") for e in internal.get("exempt", [])]
        personal = raw.get("personal", {})
        self.allowed_spans = [re.compile(p) for p in personal.get("allowed_spans", [])]
        self.allowed_emails = [re.compile(p) for p in DEFAULT_ALLOWED_EMAILS + personal.get("allowed_emails", [])]
        secrets = raw.get("secrets", {})
        self.entropy_exempt = [Rule(e, "secrets.entropy_exempt") for e in secrets.get("entropy_exempt", [])]
        self.entropy_threshold = float(secrets.get("entropy_threshold", 4.3))
        codec = raw.get("codec", {})
        self.codec_wording_exempt = [Rule(e, "codec.wording_exempt") for e in codec.get("wording_exempt", [])]
        hist = raw.get("history", {})
        self.base = hist.get("base", "")
        self.identities = list(hist.get("identities", []))
        self.trailer_identities = [re.compile(p) for p in hist.get("trailer_identities", [])]
        self.require_utc = bool(hist.get("require_utc", False))
        self.private_remotes = [re.compile(p) for p in hist.get("private_remotes", [])]
        dist = raw.get("dist", {})
        self.wheel_allow = Glob(dist.get("wheel_allow", []))
        self.sdist_allow = Glob(dist.get("sdist_allow", []))
        self.wheel_tree_map = [tuple(p) for p in dist.get("wheel_tree_map", [])]
        self.dist_generated = Glob(dist.get("generated", ["PKG-INFO", "*.dist-info/**"]))
        self.waivers = [Rule(e, "waiver") for e in raw.get("waiver", [])]
        for waiver in self.waivers:
            if "detector" not in waiver.entry:
                raise GateError("config [[waiver]] needs a 'detector' (exact id or prefix ending in '*')")
        self.severity = dict(policy.get("severity", {}))
        for det, sev in self.severity.items():
            if sev not in SEVERITIES:
                raise GateError(f"config policy.severity.{det}: must be one of {SEVERITIES}")


# ---------------------------------------------------------------------------------------------------------- git
class Git:
    def __init__(self, repo):
        self.repo = Path(repo)
        if not (self.repo / ".git").exists() and not self._run("rev-parse", "--git-dir", check=False):
            raise GateError(f"{repo} is not a git repository")
        self._batch = None

    def _run(self, *args, check=True, input=None):
        try:
            result = subprocess.run(["git", "-C", str(self.repo), *args], capture_output=True, input=input)
        except OSError as exc:
            raise GateError(f"git not available: {exc}") from None
        if result.returncode != 0:
            if check:
                raise GateError(f"git {' '.join(args)} failed: {result.stderr.decode(errors='replace').strip()}")
            return None
        return result.stdout

    def rev(self, ref):
        out = self._run("rev-parse", "--verify", "--quiet", ref + "^{object}", check=False)
        if not out:
            raise GateError(f"unknown ref {ref!r}")
        return out.decode().strip()

    def object_type(self, sha):
        return self._run("cat-file", "-t", sha).decode().strip()

    def commit_of(self, ref):
        return self._run("rev-parse", "--verify", ref + "^{commit}").decode().strip()

    def tree_entries(self, commit):
        out = self._run("ls-tree", "-r", "-z", "--full-tree", commit)
        entries = []
        for rec in out.split(b"\0"):
            if not rec:
                continue
            meta, path = rec.split(b"\t", 1)
            mode, kind, sha = meta.decode().split()
            entries.append((mode, kind, sha, path.decode("utf-8", errors="surrogateescape")))
        return entries

    def cat(self, sha):
        if self._batch is None:
            self._batch = subprocess.Popen(["git", "-C", str(self.repo), "cat-file", "--batch"],
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self._batch.stdin.write(sha.encode() + b"\n")
        self._batch.stdin.flush()
        header = self._batch.stdout.readline().decode().split()
        if len(header) < 3 or header[1] == "missing":
            raise GateError(f"git object {sha} missing")
        size = int(header[2])
        data = self._batch.stdout.read(size)
        self._batch.stdout.read(1)
        return data

    def rev_list(self, ref, *excludes, all_reachable=False):
        args = ["rev-list", "--reverse", "--topo-order", ref]
        if not all_reachable:
            args += [f"^{e}" for e in excludes]
        out = self._run(*args)
        return out.decode().split()

    def rev_list_not_remote(self, sha, remote):
        out = self._run("rev-list", "--reverse", "--topo-order", sha, "--not", f"--remotes={remote}")
        return out.decode().split()

    def changed_blobs(self, commit):
        out = self._run("diff-tree", "-r", "-m", "--root", "--no-commit-id", "--no-renames", "-z", commit)
        fields = out.split(b"\0")
        result, i = [], 0
        while i < len(fields) - 1:
            meta = fields[i].decode()
            if not meta.startswith(":"):
                i += 1
                continue
            path = fields[i + 1].decode("utf-8", errors="surrogateescape")
            _old_mode, new_mode, _old, new, status = meta[1:].split()
            if not status.startswith("D") and new != ZERO_SHA:
                result.append((new_mode, new, path))
            i += 2
        return result

    def close(self):
        if self._batch:
            self._batch.stdin.close()
            self._batch.wait()
            self._batch = None


def parse_commit(raw):
    text = raw.decode("utf-8", errors="replace")
    header, _, message = text.partition("\n\n")
    people = {}
    for line in header.splitlines():
        m = re.match(r"^(author|committer|tagger) (.*) <([^>]*)> (\d+) ([+-]\d{4})$", line)
        if m:
            people[m.group(1)] = (m.group(2), m.group(3), int(m.group(4)), m.group(5))
    return people, message, ("gpgsig" in header)


TRAILER = re.compile(r"(?im)^(co-authored-by|signed-off-by|reviewed-by|acked-by|tested-by|reported-by|helped-by|"
                     r"suggested-by|cc):\s*(.+?)\s*$")


# -------------------------------------------------------------------------------------------------------- gate
class Gate:
    def __init__(self, config: Config, private: PrivateInputs):
        self.config = config
        self.private = private
        self.findings: list[Finding] = []
        self.notes: list[str] = []
        self.stats = {"files": 0, "bytes": 0, "commits": 0, "history_blobs": 0, "dist_members": 0}
        self._content_cache = {}
        self.pinned = {r.entry["sha256"] for r in config.pinned_files}   # sha256 of pinned firmware-like files
        self.manifest_seen = 0

    # helpers -------------------------------------------------------------------------------------------------
    def add(self, detector, item_or_where, path, message, *, line=None, match="", severity=None, context=""):
        where = item_or_where.where if isinstance(item_or_where, Item) else item_or_where
        path = self.safe(path)
        sev = severity or self.config.severity.get(detector) or self.config.severity.get(detector.split(".")[0]) \
            or "block"
        f = Finding(detector, where, path, message, line=line, severity=sev, match=match, context=context)
        # a wheel member is waived by its tree path (openxl330/x.py -> src/openxl330/x.py)
        rule_path = item_or_where.rule_path if isinstance(item_or_where, Item) and item_or_where.rule_path else path
        for waiver in self.config.waivers:
            det = waiver.entry["detector"]
            det_ok = det == detector or (det.endswith("*") and detector.startswith(det[:-1]))
            if not det_ok or not (waiver(path or "(metadata)") or waiver(rule_path or "(metadata)")):
                continue
            contains = waiver.entry.get("contains")
            if contains and contains not in match:
                continue
            exact = waiver.entry.get("line")              # the whole source line, compared without indentation
            if exact is not None and (not context or context.strip() != exact.strip()):
                continue
            digest = waiver.entry.get("line_sha256")      # same, by SHA-256 of the stripped line (names nothing)
            if digest is not None and (not context or
                                       hashlib.sha256(context.strip().encode()).hexdigest() != digest.lower()):
                continue
            term = waiver.entry.get("term")                # a private term id (private.term findings)
            if term is not None and match != term:
                continue
            f.waived_by = waiver.why
            break
        self.findings.append(f)

    def safe(self, text):
        """`text` (a path or ref) with every private-term match blanked, for printing."""
        for _ident, _cat, rx in self.private.terms:
            text = self._mask_keep(text, rx)
        return text

    def _mask_keep(self, text, rx):
        """Replace `rx` matches with <redacted>, except inside the config's allowed spans."""
        if not rx.search(text):
            return text
        spans = [m.span() for a in self.config.allowed_spans for m in a.finditer(text)]
        out, last = [], 0
        for m in rx.finditer(text):
            if any(a <= m.start() < b for a, b in spans):
                continue
            out.append(text[last:m.start()] + "<redacted>")
            last = m.end()
        return "".join(out) + text[last:]

    def _mask(self, text):
        for rx in self.config.allowed_spans:
            text = rx.sub(lambda m: " " * len(m.group(0)), text)
        return text

    # path policy ------------------------------------------------------------------------------------------------
    def check_path(self, item: Item, *, allow_glob=None):
        path, where = item.path, item
        if (path.startswith("/") or ".." in PurePosixPath(path).parts or "\\" in path
                or any(ord(c) < 32 or ord(c) == 127 for c in path) or path != path.strip()):
            self.add("path.name", where, path, "unsafe path (absolute, '..', backslash, control character or "
                     "leading/trailing space)")
        if item.mode == "120000":
            self.add("path.symlink", where, path, "symbolic link: its target is not reviewed by the gate")
        if item.mode == "160000":
            self.add("path.submodule", where, path, "git submodule: the gate cannot review its content")
        masked = self._mask(path)
        for ident, category, rx in self.private.terms:
            if rx.search(masked):
                self.add("private.term", where, path, f"private term {ident} ({category}) in the file path", match=ident)
        for det, label, rx in PERSONAL_PATTERNS:
            if det != "personal.email" and rx.search(masked):
                self.add(det, where, path, f"{label} in the file path")
        denied = False
        for rule in self.config.deny:
            if rule(path):
                self.add("path.denied", where, path, f"denied: {rule.why}")
                denied = True
                break
        allowed = allow_glob(path) if allow_glob is not None else any(r(path) for r in self.config.allow)
        if not allowed and not denied:                       # a denied path is reported once, as denied
            self.add("path.not-allowed", where, path, "not on the allowlist (add it with a reason, or remove it)")

    # content -----------------------------------------------------------------------------------------------------
    def check_content(self, item: Item):
        key = (item.blob or hashlib.sha1(item.data).hexdigest(), item.path, item.scope)
        cached = self._content_cache.get(key)
        if cached is not None:
            for f in cached:
                g = dataclasses.replace(f, where=item.where)
                self.findings.append(g)
            return
        start = len(self.findings)
        self._check_content(item)
        self._content_cache[key] = [dataclasses.replace(f) for f in self.findings[start:]]

    def _check_content(self, item: Item):
        data, path = item.data, item.path
        rpath = item.rule_path or path
        text = as_text(data)
        kind = sniff(data, text)
        self.stats["bytes"] += len(data)
        # size
        limit = next((r.max_bytes for r in self.config.sizes if r(rpath)), self.config.max_file_bytes)
        if len(data) > limit:
            self.add("size", item, path, f"{len(data)} bytes exceeds the {limit}-byte limit for this path")
        # binary kind
        if kind not in ("text",):
            permitted = [r for r in self.config.binaries if r(rpath)]
            if kind == "svg":
                pass
            elif not permitted:
                self.add("binary.kind", item, path, f"binary file ({kind}) at a path with no [[binary]] rule")
            elif not any(kind in r.kinds for r in permitted):
                allowed = sorted(set().union(*(r.kinds for r in permitted)))
                self.add("binary.kind", item, path, f"binary kind {kind!r} not permitted here (allowed: {allowed})")
        # firmware
        suffix = PurePosixPath(path).suffix.lower()
        if kind in ("cortex-m-image", "intel-hex", "srec", "elf") or suffix in FIRMWARE_EXTENSIONS:
            digest = hashlib.sha256(data).hexdigest()
            if digest not in self.pinned:
                self.add("firmware.unpinned", item, path,
                         f"firmware-like file ({kind}, {suffix or 'no extension'}) whose SHA-256 is not pinned by a "
                         f"verified release manifest: possibly stock, loader, NVM or a stale build")
        # image metadata
        if kind in MEDIA_KINDS:
            for label, payload in image_metadata(kind, data, text):
                if kind == "svg" and label.startswith("SVG metadata/editor attribute '<!--"):
                    continue
                ptext = payload.decode("utf-8", errors="replace")
                if not any(r(rpath) and r.label.search(label) and r.value.fullmatch(ptext.strip("\0 "))
                           for r in self.config.metadata_allow):
                    self.add("image.metadata", item, path, f"{label}: remove image metadata before publishing")
                self._text_detectors(item, ptext, origin=f" (in {label})", lines=False)
                self._bytes_detectors(item, payload)
        # records & wire logs
        if text is not None and (suffix in (".json", ".jsonl", ".ndjson") or text.lstrip().startswith("{")):
            self._record_detector(item, text)
        # text detectors
        if text is not None:
            self._text_detectors(item, text)
            if kind not in MEDIA_KINDS:
                self._decoded_bytes_from_text(item, text)
            if suffix == ".py":
                self._readout_detector(item, text)
        if kind not in MEDIA_KINDS or kind == "svg":
            self._bytes_detectors(item, data, text_mode=text is not None)
        elif kind in ("png", "jpeg", "gif", "webp", "ico"):
            # Media: identical headers/chunks (IHDR of the same size, sRGB, pHYs, JFIF) are shared by unrelated files,
            # so one matching block proves nothing; a copied third-party icon matches hundreds. Re-encoded or resized
            # copies are NOT caught here (names and paths are, by the term detectors).
            self._bytes_detectors(item, data, min_hits=MEDIA_MIN_BLOCK_HITS)

    def _record_detector(self, item, text):
        objects = []
        try:
            objects.append(json.loads(text))
        except ValueError:
            for ln in text.splitlines()[:200]:
                ln = ln.strip()
                if ln.startswith("{"):
                    try:
                        objects.append(json.loads(ln))
                    except ValueError:
                        pass
        wire = 0
        for obj in objects:
            if isinstance(obj, dict):
                keys = set(obj)
                hits = keys & RECORD_KEYS
                schema = str(obj.get("schema", ""))
                if len(hits) >= 2 or re.match(r"(?i)(xlbus|openxl330)[-_](install|receipt|record|uninstall)", schema):
                    self.add("private.record", item, item.path,
                             f"install receipt / per-device record (keys: {', '.join(sorted(hits)[:4])})")
                    return
                if obj.get("event") in ("tx", "rx") or ({"dir", "hex"} <= keys) or ({"direction", "data"} <= keys):
                    wire += 1
        if wire >= 2:
            self.add("private.wire-log", item, item.path, f"bus wire log ({wire} tx/rx records)")

    def _text_detectors(self, item, text, *, origin="", lines=True):
        path = item.path
        masked = self._mask(text)
        starts = _line_index(masked)
        # public personal patterns
        for det, label, rx in PERSONAL_PATTERNS:
            for m in rx.finditer(masked):
                value = m.group(0)
                if det == "personal.email" and any(a.search(value) for a in self.config.allowed_emails):
                    continue
                if det == "personal.mac-address" and len(set(value.replace(":", "").lower())) <= 2:
                    continue
                self.add(det, item, path, f"{label} {redact(value, 7 if 'home' in det else 2)}{origin}",
                         line=_line_of(starts, m.start()), match=value)
        # private terms (raw text and joined string literals on one line: catches "pri" + "vate")
        if self.private.terms:
            hit_lines = set()
            raw_lines = text.split("\n")                   # aligned with _line_index (newline-only)
            for ident, category, rx in self.private.terms:
                for m in rx.finditer(masked):
                    ln = _line_of(starts, m.start())
                    hit_lines.add(ln)
                    self.add("private.term", item, path, f"private term {ident} ({category}){origin}", line=ln,
                             match=ident, context=raw_lines[ln - 1] if ln and ln <= len(raw_lines) else "")
            if lines:
                for number, line_text in enumerate(masked.splitlines(), 1):
                    if number in hit_lines or ("\"" not in line_text and "'" not in line_text):
                        continue
                    pieces = re.findall(r"\"((?:[^\"\\\n]|\\.)*)\"|'((?:[^'\\\n]|\\.)*)'", line_text)
                    if len(pieces) < 2:
                        continue
                    joined = "".join(a or b for a, b in pieces)
                    for ident, category, rx in self.private.terms:
                        if rx.search(joined):
                            self.add("private.term", item, path, f"private term {ident} ({category}) assembled from "
                                     f"split string literals{origin}", line=number, match=ident,
                                     context=raw_lines[number - 1] if number <= len(raw_lines) else "")
                            break
        # secrets
        for label, rx in SECRET_SIGNATURES:
            for m in rx.finditer(text):
                self.add("secret.signature", item, path, f"{label} {redact(m.group(0), 4)}{origin}",
                         line=_line_of(starts, m.start()), match=m.group(0))
        for m in CREDENTIAL_ASSIGNMENT.finditer(text):
            value = m.group(2)
            if PLACEHOLDER_VALUE.match(value) or value.startswith("${{") or shannon(value) < 3.0:
                continue
            if not (re.search(r"[A-Za-z]", value) and re.search(r"\d", value)):
                continue
            self.add("secret.assignment", item, path, f"credential-like value assigned to {m.group(1)!r} "
                     f"{redact(value, 3)}{origin}", line=_line_of(starts, m.start()), match=value)
        if not any(r(path) for r in self.config.entropy_exempt):
            for m in HIGH_ENTROPY_TOKEN.finditer(text):
                token = m.group(0)
                if re.fullmatch(r"[0-9a-fA-F]+", token) or not (re.search(r"[a-z]", token) and re.search(r"[A-Z]", token)
                                                                  and re.search(r"\d", token)):
                    continue
                before = text[max(0, m.start() - 40):m.start()]
                if re.search(r"(?i)base64,\s*$|https?://\S*$", before):
                    continue
                if shannon(token) >= self.config.entropy_threshold:
                    self.add("secret.entropy", item, path, f"high-entropy string {redact(token, 4)} "
                             f"(entropy {shannon(token):.2f}){origin}", line=_line_of(starts, m.start()), match=token)
        # codec wording (code or prose that describes/implements the upload transform)
        if not any(r(path) for r in self.config.codec_wording_exempt):
            for m in CODEC_WORDING.finditer(text):
                self.add("codec.wording", item, path, f"codec wording {m.group(0)!r}{origin}",
                         line=_line_of(starts, m.start()), match=m.group(0))
        # codec constants written as numbers
        if self.private.codec:
            for offset in _codec_text_hits(text, self.private.codec):
                self.add("codec.constant", item, path, f"private codec constant written as a number (value "
                         f"withheld){origin}", line=_line_of(starts, offset))
        # line fingerprints of private text sources
        if self.private.lines and lines:
            self._line_fingerprints(item, text, origin)
        # internal / agent-process wording
        if not any(r(path) for r in self.config.internal_exempt):
            for label, rx in INTERNAL_PATTERNS:
                for m in rx.finditer(text):
                    self.add("internal.process", item, path, f"{label}: {m.group(0)!r}{origin}",
                             line=_line_of(starts, m.start()), match=m.group(0))

    def _line_fingerprints(self, item, text, origin):
        by_source = {}
        for number, line in enumerate(text.splitlines(), 1):
            norm = normalize_line(line)
            if len(norm) < self.private.min_line:
                continue
            d = line_digest(norm)
            for length, table in self.private.lines.items():
                src = table.get(d[:length])
                if src is not None:
                    by_source.setdefault(src, []).append((number, len(norm)))
                    break
        for src, hits in by_source.items():
            if len(hits) >= 3 or any(n >= 100 for _, n in hits):
                self.add("private.copied-lines", item, item.path, f"{len(hits)} line(s) match private source {src} "
                         f"(first at line {hits[0][0]}){origin}", line=hits[0][0], match=src)

    def _decoded_bytes_from_text(self, item, text):
        """Bytes written as hex runs, 0x.. byte lists or base64 in text: scanned like binary data."""
        chunks = []
        for m in re.finditer(r"(?<![0-9A-Fa-fx])[0-9A-Fa-f]{16,}(?![0-9A-Fa-f])", text):
            run = m.group(0)
            chunks.append((m.start(), bytes.fromhex(run[:len(run) // 2 * 2])))
        for m in re.finditer(r"(?:0[xX][0-9A-Fa-f]{2}\s*,\s*){3,}0[xX][0-9A-Fa-f]{2}", text):
            chunks.append((m.start(), bytes(int(b, 16) for b in re.findall(r"0[xX]([0-9A-Fa-f]{2})", m.group(0)))))
        for m in re.finditer(r"(?<![A-Za-z0-9+/])[A-Za-z0-9+/]{24,}={0,2}(?![A-Za-z0-9+/=])", text):
            token = m.group(0)
            if re.fullmatch(r"[0-9A-Fa-f]+", token) or len(token) % 4:
                continue
            try:
                chunks.append((m.start(), base64.b64decode(token, validate=True)))
            except (binascii.Error, ValueError):
                pass
        if not chunks:
            return
        starts = _line_index(text)
        for offset, blob in chunks:
            if self.private.codec and _codec_byte_hits(blob, self.private.codec):
                self.add("codec.constant", item, item.path, "private codec constant inside hex/base64/byte-list data "
                         "(value withheld)", line=_line_of(starts, offset))
            src = self._fingerprint_hit(blob)
            if src:
                self.add("private.blob", item, item.path, f"hex/base64 data contains bytes of private source {src[0]} "
                         f"({src[1]} sampled blocks)", line=_line_of(starts, offset), match=src[0])

    def _codec_bytes(self, item, data):
        if self.private.codec and _codec_byte_hits(data, self.private.codec):
            self.add("codec.constant", item, item.path, "private codec constant in binary data (offset and value "
                     "withheld)")

    def _bytes_detectors(self, item, data, text_mode=False, min_hits=1):
        if not text_mode:
            self._codec_bytes(item, data)
        src = self._fingerprint_hit(data)
        if src and src[1] >= min_hits:
            self.add("private.blob", item, item.path, f"contains bytes of private source {src[0]} ({src[1]} sampled "
                     f"{self.private.block_size}-byte blocks match)", match=src[0])

    def _fingerprint_hit(self, data):
        if not self.private.blocks or len(data) < self.private.block_size:
            return None
        size = self.private.block_size
        tables = sorted(self.private.blocks.items(), reverse=True)
        hits, first_source = 0, None
        mv = memoryview(data)
        for i in range(len(data) - size + 1):
            d = block_digest(mv[i:i + size])
            for length, table in tables:
                if d[:length] in table:
                    hits += 1
                    if first_source is None:
                        first_source = self.private.block_sources.get(d, "ci")
                    break
        return (first_source, hits) if hits else None

    def _readout_detector(self, item, text):
        path = item.path
        if not self.config.readout_python(path) or self.config.readout_exempt(path):
            return
        try:
            reasons = readout_helpers_in(text, crc_home=self.config.readout_crc_home(path),
                                         wording=self.config.readout_wording(path))
        except SyntaxError as exc:
            self.add("readout.unparsable", item, path, f"cannot parse Python ({exc.msg}): readout scan impossible")
            return
        for reason in reasons:
            self.add("readout.helper", item, path, reason)

    # tree-level ----------------------------------------------------------------------------------------------------
    def verify_manifests(self, items: dict, where, manifest_glob=None, check_sources=True):
        c = self.config
        manifest_glob = manifest_glob or c.manifests
        for path, item in sorted(items.items()):
            if not manifest_glob(path):
                continue
            self.manifest_seen += 1
            folder = str(PurePosixPath(path).parent)
            try:
                m = json.loads(item.data)
            except ValueError:
                self.add("firmware.manifest", where, path, "manifest is not valid JSON")
                continue
            problems = []
            pins = []
            for role, fname, size_key, sha_key in (("raw", m.get("raw_file"), "raw_bytes", "raw_sha256"),
                                                   ("encoded", m.get("encoded_file"), "encoded_bytes",
                                                    "encoded_sha256")):
                target = items.get(f"{folder}/{fname}") if fname else None
                if target is None:
                    problems.append(f"{role} file {fname!r} missing")
                    continue
                digest = hashlib.sha256(target.data).hexdigest()
                if digest != m.get(sha_key) or len(target.data) != m.get(size_key):
                    problems.append(f"{role} file {fname} does not match its pinned size/SHA-256")
                else:
                    pins.append(digest)
                if role == "raw":
                    raw = target.data
                    padded = raw + b"\xff" * ((-len(raw)) % 8)
                    if len(padded) % 128 == 0:
                        padded += b"\xff" * 8
                    if "padded_program_sha256" in m and hashlib.sha256(padded).hexdigest() != m["padded_program_sha256"]:
                        problems.append("padded program does not match padded_program_sha256")
                    if c.image_marker and c.image_marker.encode() not in raw:
                        problems.append(f"program lacks the project marker {c.image_marker!r}")
            if m.get("name") and m["name"] != PurePosixPath(folder).name:
                problems.append(f"manifest names {m['name']!r} but lives in {PurePosixPath(folder).name!r}")
            if problems:
                for p in problems:
                    self.add("firmware.manifest", where, path, p)
            else:
                self.pinned.update(pins)
            if check_sources:
                self._check_source_tree(items, path, m, where)

    def _check_source_tree(self, items, manifest_path, manifest, where):
        st = self.config.source_tree
        if not st or "source_tree_sha256" not in manifest:
            return
        root = st["root"].strip("/") + "/"
        globs = Glob(st["patterns"])
        selected = sorted((p[len(root):], it) for p, it in items.items() if p.startswith(root) and globs(p[len(root):]))
        if not selected:
            self.add("firmware.source", where, manifest_path, "the firmware sources that the manifest pins are not "
                     "in this tree")
            return
        h = hashlib.sha256()
        file_hashes = set()
        for rel, it in selected:
            d = hashlib.sha256(it.data).hexdigest()
            file_hashes.add(d)
            h.update(rel.encode() + b"\0" + d.encode())
        if h.hexdigest() != manifest["source_tree_sha256"]:
            self.add("firmware.source", where, manifest_path, f"published firmware sources hash to "
                     f"{h.hexdigest()[:8]}, the image was built from {manifest['source_tree_sha256'][:8]}: the "
                     f"shipped binary does not match the shipped source")
        if "source_hashes" in manifest and set(manifest["source_hashes"]) != file_hashes:
            self.add("firmware.source", where, manifest_path, "manifest source_hashes differ from the shipped "
                     "firmware source files")

    def check_references(self, items: dict, where):
        c = self.config
        if not c.ref_targets:
            return
        corpus = {}
        for path, item in items.items():
            if c.ref_sources(path):
                text = as_text(item.data)
                if text is not None:
                    corpus[path] = text
        for path in sorted(items):
            if not c.ref_targets(path) or any(r(path) for r in c.ref_exempt):
                continue
            name = PurePosixPath(path).name
            stem_path = path
            found = False
            for other, text in corpus.items():
                if other == path:
                    continue
                if name in text or stem_path in text:
                    found = True
                    break
            if not found:
                self.add("reference.unused", where, path, "not referenced by any shipped doc, source, test or config: "
                         "remove it or reference it")

    def check_required(self, items: dict, where):
        for rule in self.config.required:
            for p in rule.patterns:
                if not any(Glob(p)(path) for path in items):
                    self.add("required.missing", where, p, f"required file missing: {rule.why}")

    def check_case_collisions(self, items: dict, where):
        seen = {}
        for path in items:
            low = path.lower()
            if low in seen and seen[low] != path:
                self.add("path.case-collision", where, path, f"differs only by case from {seen[low]} (breaks on "
                         f"macOS/Windows checkouts)")
            seen[low] = path

    # git ref ---------------------------------------------------------------------------------------------------------
    def scan_ref(self, git: Git, ref, commits, label=None):
        """The tree at `ref` plus the history `commits` (oldest first). Manifests are verified first so that the
        images they pin are known; history only reports file versions that are not in the final tree (those are
        reported once, under the tree)."""
        commit = git.commit_of(ref)
        where = f"tree {label or ref}"
        items, subs = {}, []
        for mode, kind, sha, path in git.tree_entries(commit):
            if kind == "commit":
                subs.append(Item(path, b"", where, mode="160000", blob=sha))
                continue
            items[path] = Item(path, git.cat(sha), where, mode=mode, blob=sha)
        self.verify_manifests(items, where)
        self.scan_history(git, commits, skip={(p, it.blob) for p, it in items.items()})
        for it in subs:
            self.check_path(it)
        for it in items.values():
            self.stats["files"] += 1
            self.check_path(it)
            self.check_content(it)
        self.check_references(items, where)
        self.check_required(items, where)
        self.check_case_collisions(items, where)
        return items

    def scan_history(self, git: Git, commits, skip=frozenset()):
        for sha in commits:
            self.stats["commits"] += 1
            raw = git.cat(sha)
            short = sha[:10]
            where = f"commit {short}"
            people, message, signed = parse_commit(raw)
            self._check_people(people, where)
            self._check_message(message, where)
            changed = []
            for mode, blob, path in git.changed_blobs(sha):
                if mode == "160000":
                    self.add("path.submodule", where, path, "git submodule added in history")
                    continue
                if (path, blob) in skip:
                    continue
                changed.append(Item(path, git.cat(blob), where, mode=mode, blob=blob, scope="history"))
            for item in changed:                    # pin the images this commit's manifests describe
                if self.config.manifests(item.path):
                    try:
                        m = json.loads(item.data)
                        self.pinned.update(v for k, v in m.items() if k in ("raw_sha256", "encoded_sha256")
                                           and isinstance(v, str))
                    except ValueError:
                        pass
            for item in changed:
                self.stats["history_blobs"] += 1
                self.check_path(item)
                self.check_content(item)

    def scan_tag(self, git: Git, sha, name):
        raw = git.cat(sha)
        people, message, _ = parse_commit(raw)
        where = f"tag {name}"
        self._check_people(people, where)
        self._check_message(message, where)

    def _check_people(self, people, where):
        for role, (name, email, _ts, tz) in people.items():
            ident = f"{name} <{email}>"
            if self.config.identities and ident not in self.config.identities:
                self.add("history.identity", where, "", f"{role} identity {redact(name, 3)} <{redact(email, 2)}> is "
                         f"not an allowed public identity", match=ident)
            if self.config.require_utc and tz != "+0000":
                self.add("history.timezone", where, "", f"{role} timestamp carries timezone {tz} (reveals location); "
                         f"commit with TZ=UTC")
        for name, email, *_ in people.values():
            fake = Item("(identity)", f"{name} <{email}>".encode(), where)
            for det, label, rx in PERSONAL_PATTERNS:
                if det == "personal.email":
                    continue
                if rx.search(self._mask(fake.data.decode())):
                    self.add(det, where, "", f"{label} in a commit identity")

    def _check_message(self, message, where):
        for m in TRAILER.finditer(message):
            ident = m.group(2)
            if ident in self.config.identities or any(rx.fullmatch(ident) for rx in self.config.trailer_identities):
                continue
            self.add("history.trailer", where, "", f"{m.group(1)} trailer names {redact(ident, 3)}, which is not an "
                     f"allowed identity", match=ident)
        stripped = TRAILER.sub("", message)
        item = Item("(commit message)", stripped.encode(), where, scope="message")
        start = len(self.findings)
        self._text_detectors(item, stripped)
        for f in self.findings[start:]:
            f.path = "(commit message)"

    # distributions ---------------------------------------------------------------------------------------------------
    def scan_dist(self, path, tree_items=None):
        path = Path(path)
        name = path.name
        if name.endswith(".whl"):
            kind, allow = "wheel", self.config.wheel_allow
            with zipfile.ZipFile(path) as z:
                members = [(i.filename, z.read(i), "100644") for i in z.infolist() if not i.is_dir()]
        elif name.endswith((".tar.gz", ".tgz")):
            kind, allow = "sdist", self.config.sdist_allow
            members = []
            with tarfile.open(path, "r:gz") as t:
                for info in t.getmembers():
                    if info.isdir():
                        continue
                    member = info.name.split("/", 1)[1] if "/" in info.name else info.name
                    if info.issym() or info.islnk():
                        members.append((member, b"", "120000"))
                        continue
                    if not info.isfile():
                        self.add("path.name", f"sdist {name}", member, "special file in sdist")
                        continue
                    members.append((member, t.extractfile(info).read(), "100644"))
        else:
            raise GateError(f"unknown distribution type: {name}")
        where = f"{kind} {name}"
        items = {member: Item(member, data, where, mode=mode, scope="dist",
                              rule_path=self._tree_path(kind, member)) for member, data, mode in members}
        self.verify_dist_manifests(items, where)
        for member, item in items.items():
            self.stats["dist_members"] += 1
            self.check_path(item, allow_glob=allow)
            self.check_content(item)
            if member.endswith(("METADATA", "PKG-INFO")):
                self._check_metadata(item)
        if tree_items is not None:
            for member, item in items.items():
                if self.config.dist_generated(member):
                    continue
                tree_path = item.rule_path
                source = tree_items.get(tree_path)
                if source is None:
                    self.add("dist.not-in-tree", where, member, f"not in the git tree as {tree_path} (an untracked or "
                             f"generated working-directory file leaked into the build)")
                elif source.data != item.data:
                    self.add("dist.differs", where, member, f"differs from {tree_path} in the git tree (built from a "
                             f"dirty working directory?)")
        return items

    def _tree_path(self, kind, member):
        if kind != "wheel":
            return member
        licence = re.match(r"^[^/]+\.dist-info/licenses/(.+)$", member)
        if licence:
            return licence.group(1)
        for prefix, target in self.config.wheel_tree_map:
            if member.startswith(prefix):
                return target + member[len(prefix):]
        return member

    def verify_dist_manifests(self, items, where):
        # the wheel drops the src/ prefix; distributions carry no firmware sources (the git tree does)
        patterns = self.config.manifests.patterns
        glob = Glob([p.replace("src/", "", 1) for p in patterns] + patterns)
        self.verify_manifests(items, where, manifest_glob=glob, check_sources=False)

    def _check_metadata(self, item):
        text = item.data.decode("utf-8", errors="replace")
        header = text.split("\n\n", 1)[0]
        for m in re.finditer(r"(?im)^(Author|Author-email|Maintainer|Maintainer-email):\s*(.+)$", header):
            self.add("dist.metadata", item, item.path, f"{m.group(1)} field set ({redact(m.group(2), 3)}): use the "
                     f"project/noreply identity only", match=m.group(2), severity="warn")

    # results ---------------------------------------------------------------------------------------------------------
    def verdict(self):
        blocking = [f for f in self.findings if f.severity == "block" and not f.waived_by]
        return ("BLOCKED" if blocking else "PASS"), blocking


# ------------------------------------------------------------------------------------------------ codec scanning
_NUMBER = re.compile(r"0[xX][0-9a-fA-F_]+|\b[0-9a-fA-F]{8}\b|\b[0-9][0-9_]*\b")


def _codec_value_hit(value, digests):
    if not 0 <= value < 1 << 32:
        return False
    return (hashlib.sha256(struct.pack("<I", value)).hexdigest() in digests
            or hashlib.sha256(struct.pack(">I", value)).hexdigest() in digests)


def _codec_text_hits(text, digests):
    hits = []
    for m in _NUMBER.finditer(text):
        token = m.group().replace("_", "")
        values = []
        if token[:2].lower() == "0x":
            if len(token) > 2:
                values.append(int(token, 16))
        else:
            if token.isdigit():
                values.append(int(token, 10))
            if len(token) == 8:
                values.append(int(token, 16))
        if any(_codec_value_hit(v, digests) for v in values):
            hits.append(m.start())
    return hits


def _codec_byte_hits(data, digests):
    windows = {bytes(data[i:i + 4]) for i in range(len(data) - 3)}
    return any(hashlib.sha256(w).hexdigest() in digests for w in windows)


# ---------------------------------------------------------------------------------------------- readout scanning
def _call_names(node):
    for sub in ast.walk(node):
        if isinstance(sub, ast.Call):
            func = sub.func
            yield func.id if isinstance(func, ast.Name) else getattr(func, "attr", None)


def _over_byte_or_crc_space(iterator):
    return (isinstance(iterator, ast.Call) and isinstance(iterator.func, ast.Name) and iterator.func.id == "range"
            and iterator.args and isinstance(iterator.args[-1], ast.Constant)
            and iterator.args[-1].value in CRC_SPACES)


def readout_helpers_in(source, *, crc_home=False, wording=False):
    """Why `source` looks like a CRC-inversion or flash-readout helper: [reason]."""
    tree, found = ast.parse(source), []
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if node.name in REMOVED_READOUT_NAMES or READOUT_NAME.search(node.name):
                found.append(f"readout-helper-like name {node.name!r} at line {node.lineno}")
        loops = []
        if isinstance(node, (ast.For, ast.AsyncFor)):
            loops.append((node.iter, node))
        elif isinstance(node, (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
            loops.extend((g.iter, node) for g in node.generators)
        for iterator, body in loops:
            if _over_byte_or_crc_space(iterator) and any("crc" in (n or "").lower() for n in _call_names(body)):
                found.append(f"CRC evaluated over every value of range({iterator.args[-1].value}) at line "
                             f"{node.lineno} (CRC inversion)")
        if not crc_home:
            if isinstance(node, ast.Constant) and type(node.value) is int and node.value in CRC_CONSTANTS:
                found.append(f"CRC polynomial {node.value:#x} outside the CRC module at line {node.lineno}")
    if wording:
        folded = source.lower()
        found += [f"readout wording {phrase!r}" for phrase in READOUT_TEXT if phrase in folded]
    return found


# --------------------------------------------------------------------------------------------------- reporting
def render_markdown(gate: Gate, context):
    verdict, blocking = gate.verdict()
    lines = [f"# Release gate report: {gate.config.name}", "",
             f"**Verdict: {verdict}** ({len(blocking)} blocking finding(s), "
             f"{sum(1 for f in gate.findings if f.waived_by)} waived, "
             f"{sum(1 for f in gate.findings if f.severity == 'warn' and not f.waived_by)} warning(s))", ""]
    for key, value in context.items():
        lines.append(f"- {key}: {value}")
    lines.append(f"- scanned: {gate.stats['files']} tree files, {gate.stats['commits']} commits "
                 f"({gate.stats['history_blobs']} file versions), {gate.stats['dist_members']} distribution members, "
                 f"{gate.stats['bytes']} bytes")
    lines.append(f"- private inputs: {', '.join(gate.private.loaded.values()) or 'none loaded'}")
    for note in gate.notes:
        lines.append(f"- note: {note}")
    lines.append("")
    by_det = {}
    for f in gate.findings:
        by_det.setdefault(f.detector, []).append(f)
    if by_det:
        lines += ["## Summary", "", "| detector | blocking | warnings | waived |", "|---|---:|---:|---:|"]
        for det in sorted(by_det):
            fs = by_det[det]
            lines.append(f"| `{det}` | {sum(1 for f in fs if f.severity == 'block' and not f.waived_by)} | "
                         f"{sum(1 for f in fs if f.severity == 'warn' and not f.waived_by)} | "
                         f"{sum(1 for f in fs if f.waived_by)} |")
        lines.append("")
    for title, select in (("Blocking", lambda f: f.severity == "block" and not f.waived_by),
                          ("Warnings", lambda f: f.severity == "warn" and not f.waived_by),
                          ("Waived (with the config's reason)", lambda f: bool(f.waived_by))):
        chosen = [f for f in gate.findings if select(f)]
        if not chosen:
            continue
        lines += [f"## {title}", ""]
        for det in sorted({f.detector for f in chosen}):
            lines.append(f"### `{det}`")
            lines.append("")
            for f in sorted((f for f in chosen if f.detector == det), key=lambda f: (f.where, f.path, f.line or 0)):
                extra = f" — waived: {f.waived_by}" if f.waived_by else ""
                lines.append(f"- {f.where}: `{f.location()}` — {f.message}{extra}")
            lines.append("")
    return "\n".join(lines) + "\n"


PRIVATE_FINDING_FIELDS = {"match", "context"}          # raw text kept only for waiver matching; never output


def render_json(gate: Gate, context):
    verdict, blocking = gate.verdict()
    return json.dumps({
        "gate_version": GATE_VERSION, "config": gate.config.name, "verdict": verdict, "context": context,
        "stats": gate.stats, "private_inputs": gate.private.loaded, "notes": gate.notes,
        "findings": [{k: v for k, v in dataclasses.asdict(f).items() if k not in PRIVATE_FINDING_FIELDS}
                     for f in gate.findings],
    }, indent=1)


def print_console(gate: Gate, out=sys.stdout):
    verdict, blocking = gate.verdict()
    for f in gate.findings:
        if f.waived_by:
            continue
        tag = "BLOCK" if f.severity == "block" else f.severity.upper()
        print(f"{tag:5} [{f.detector}] {f.where}: {f.location()}: {f.message}", file=out)
    waived = sum(1 for f in gate.findings if f.waived_by)
    print(f"release gate ({gate.config.name}): {verdict} — {len(blocking)} blocking, {waived} waived; private inputs: "
          f"{', '.join(gate.private.loaded.values()) or 'none'}", file=out)
    for note in gate.notes:
        print(f"note: {note}", file=out)


# ---------------------------------------------------------------------------------------------- private loading
def load_private(args):
    private = PrivateInputs()
    pdir = getattr(args, "private_dir", None) or os.environ.get("RELEASE_GATE_PRIVATE_DIR")
    pdir = Path(pdir) if pdir else None

    def pick(option, env_names, default_name):
        if option:
            return Path(option)
        for env in env_names:
            if os.environ.get(env):
                return Path(os.environ[env])
        if pdir and (pdir / default_name).exists():
            return pdir / default_name
        return None

    terms = pick(getattr(args, "terms", None), ["RELEASE_GATE_TERMS"], "terms.tsv")
    codec = pick(getattr(args, "codec_digests", None), ["RELEASE_GATE_CODEC_DIGESTS", "OPENXL330_CODEC_DIGESTS"],
                 "codec-digests.txt")
    prints = pick(getattr(args, "fingerprints", None), ["RELEASE_GATE_FINGERPRINTS"], "fingerprints.txt")
    for path, loader in ((terms, private.load_terms), (codec, private.load_codec),
                         (prints, private.load_fingerprints)):
        if path is None:
            continue
        if not path.exists():
            raise GateError(f"private input {path} does not exist")
        loader(path)
    return private


def require_private(private, args, gate):
    missing = [name for name in ("terms", "codec", "fingerprints") if name not in private.loaded]
    if getattr(args, "require_private", False) and missing:
        raise GateError(f"--require-private: private input(s) not loaded: {', '.join(missing)}")
    if missing:
        gate.notes.append(f"private detectors inactive (not loaded: {', '.join(missing)}); public detectors only")


# -------------------------------------------------------------------------------------------------------- CLI
def cmd_scan(args):
    config = Config(args.config)
    private = load_private(args)
    gate = Gate(config, private)
    require_private(private, args, gate)
    context = {"gate": GATE_VERSION, "config": str(Path(args.config).name)}
    git = None
    tree_items = None
    try:
        if args.repo:
            git = Git(args.repo)
        if args.ref:
            if git is None:
                raise GateError("--ref needs --repo")
            sha = git.rev(args.ref)
            if git.object_type(sha) == "tag":
                gate.scan_tag(git, sha, args.ref)
            commit = git.commit_of(args.ref)
            context["ref"] = f"{args.ref} ({commit[:10]})"
            base = args.base if args.base is not None else config.base
            if args.full_history:
                commits = git.rev_list(commit, all_reachable=True)
                context["history"] = f"all {len(commits)} commits reachable from {args.ref}"
            elif base:
                try:
                    base_commit = git.commit_of(base)
                except GateError:
                    raise GateError(f"history base {base!r} not found; pass --base or --full-history") from None
                commits = git.rev_list(commit, base_commit)
                context["history"] = f"{len(commits)} commit(s) in {base}..{args.ref}"
            else:
                commits = []
                context["history"] = "not scanned (no base configured; pass --base or --full-history)"
                gate.notes.append("history not scanned: no base")
            tree_items = gate.scan_ref(git, commit, commits, label=args.ref)
        if args.dir:
            tree_items = scan_directory(gate, Path(args.dir))
            context["dir"] = str(args.dir)
        for dist in args.dist or []:
            gate.scan_dist(dist, tree_items=tree_items)
            context.setdefault("dists", []).append(Path(dist).name)
    finally:
        if git:
            git.close()
    if args.report:
        Path(args.report).write_text(render_markdown(gate, context), encoding="utf-8")
    if args.json:
        Path(args.json).write_text(render_json(gate, context), encoding="utf-8")
    if not args.quiet:
        print_console(gate)
    verdict, _ = gate.verdict()
    return 0 if verdict == "PASS" else 1


def scan_directory(gate, root):
    """Scan a plain folder (an unpacked tree) as if it were the tree to publish."""
    items = {}
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d != ".git"]
        for fn in filenames:
            full = Path(dirpath) / fn
            rel = full.relative_to(root).as_posix()
            mode = "120000" if full.is_symlink() else "100644"
            data = b"" if full.is_symlink() else full.read_bytes()
            items[rel] = Item(rel, data, f"dir {root.name}", mode=mode)
    gate.verify_manifests(items, f"dir {root.name}")
    for it in items.values():
        gate.stats["files"] += 1
        gate.check_path(it)
        gate.check_content(it)
    gate.check_references(items, f"dir {root.name}")
    gate.check_required(items, f"dir {root.name}")
    gate.check_case_collisions(items, f"dir {root.name}")
    return items


def cmd_hook(args):
    """git pre-push: stdin lines '<local ref> <local sha> <remote ref> <remote sha>'; argv: remote name and URL."""
    config = Config(args.config)
    remote_name, remote_url = args.remote_name or "origin", args.remote_url or ""
    skip = list(config.private_remotes)
    if os.environ.get("RELEASE_GATE_PRIVATE_REMOTES"):
        skip.append(re.compile(os.environ["RELEASE_GATE_PRIVATE_REMOTES"]))     # kept out of public configs
    if remote_url and any(rx.search(remote_url) for rx in skip):
        print(f"release gate: remote {remote_url!r} is configured private; not scanned")
        return 0
    private = load_private(args)
    gate = Gate(config, private)
    require_private(private, args, gate)
    git = Git(args.repo)
    pushed = []
    try:
        for line in (args.stdin or sys.stdin).read().splitlines():
            parts = line.split()
            if len(parts) != 4:
                continue
            local_ref, local_sha, remote_ref, _remote_sha = parts
            if local_sha == ZERO_SHA:
                continue                                         # deleting a remote ref publishes nothing
            pushed.append(local_ref)
            if git.object_type(local_sha) == "tag":
                gate.scan_tag(git, local_sha, local_ref)
            commit = git.commit_of(local_sha)
            commits = git.rev_list_not_remote(commit, remote_name)
            gate.scan_ref(git, commit, commits, label=f"{local_ref} -> {remote_ref}")
    finally:
        git.close()
    print_console(gate)
    verdict, _ = gate.verdict()
    if verdict != "PASS":
        print("push refused by the release gate. Fix the findings above (or add a reasoned waiver to the config).",
              file=sys.stderr)
    return 0 if verdict == "PASS" or not pushed else 1


# ------------------------------------------------------------------------------------------- build-private
def cmd_build_private(args):
    """Build fingerprints from local private material. Writes:
         fingerprints.txt     full: 'b <16 hex> <source id>' and 'l <16 hex> <source id>' lines
         fingerprints-ci.txt  sampled to --ci-budget bytes (fits a GitHub Actions secret), no source ids
         sources-index.tsv    source id -> path (LOCAL ONLY: never into CI or a repo)"""
    spec = tomllib.loads(Path(args.sources).read_text(encoding="utf-8"))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    block = int(spec.get("block", 32))
    min_line = int(spec.get("min_line", 40))
    exclude_windows = set()
    for pattern in spec.get("exclude_bytes_of", []):
        for f in _expand_files(pattern):
            data = f.read_bytes()
            exclude_windows.update(block_digest(data[i:i + block]) for i in range(len(data) - block + 1))
    exclude_lines = set()
    for pattern in spec.get("exclude_lines_of", []):
        for f in _expand_files(pattern):
            text = as_text(f.read_bytes())
            if text:
                exclude_lines.update(line_digest(normalize_line(ln)) for ln in text.splitlines())
    seen_files = set()
    blocks, lines, index = {}, {}, []
    ci_groups = []
    counter = 0
    for group in spec.get("source", []):
        gid = group["id"]
        files = sorted({f for pattern in group["paths"] for f in _expand_files(pattern)})
        stride_small = int(group.get("stride", 16))
        stride_big = int(group.get("stride_large", 128))
        group_blocks, group_lines = [], []
        for f in files:
            data = f.read_bytes()
            digest = hashlib.sha256(data).hexdigest()
            if digest in seen_files or not data:
                continue
            seen_files.add(digest)
            counter += 1
            sid = f"{gid}-{counter:04d}"
            index.append((sid, str(f), len(data)))
            mode = group.get("mode", "auto")
            text = as_text(data)
            # Text feeds line fingerprints only: 32-byte blocks of source code or markup are boilerplate
            # ("from pathlib import Path\nimport ") and would flag unrelated files.
            if text is not None and mode != "blocks-only":
                for ln in text.splitlines():
                    norm = normalize_line(ln)
                    if len(norm) < min_line:
                        continue
                    d = line_digest(norm)
                    if d in exclude_lines:
                        continue
                    if d not in lines:
                        lines[d] = sid
                        group_lines.append(d)
            if text is None and mode != "lines":
                stride = stride_small if len(data) <= 262144 else stride_big
                for i in range(0, len(data) - block + 1, stride):
                    chunk = data[i:i + block]
                    if not interesting_block(chunk):
                        continue
                    d = block_digest(chunk)
                    if d in exclude_windows or d in blocks:
                        continue
                    blocks[d] = sid
                    group_blocks.append(d)
        ci_groups.append((gid, int(group.get("ci_weight", 0)), group_blocks, group_lines))
    with open(out / "fingerprints.txt", "w", encoding="utf-8") as fh:
        fh.write(f"# release-gate fingerprints v1 block={block} min_line={min_line} (PRIVATE: never commit)\n")
        for d, sid in blocks.items():
            fh.write(f"b {d.hex()} {sid}\n")
        for d, sid in lines.items():
            fh.write(f"l {d.hex()} {sid}\n")
    with open(out / "sources-index.tsv", "w", encoding="utf-8") as fh:
        fh.write("# source id\tpath\tbytes  (LOCAL ONLY)\n")
        for sid, p, n in index:
            fh.write(f"{sid}\t{p}\t{n}\n")
    budget = int(args.ci_budget)
    header = f"# release-gate fingerprints v1 block={block} min_line={min_line} ci\n"
    entry = 13                                               # 12 hex + newline for blocks, 15 for 'l:' lines
    total_weight = sum(w for _, w, _, _ in ci_groups) or 1
    room = budget - len(header)
    ci_lines = []
    for gid, weight, gb, gl in ci_groups:
        if not weight:
            continue
        share = room * weight // total_weight
        n_lines = min(len(gl), share // 3 // 15) if gl else 0
        n_blocks = min(len(gb), (share - n_lines * 15) // entry)
        for d in _even_sample(gb, n_blocks):
            ci_lines.append(d[:6].hex())
        for d in _even_sample(gl, n_lines):
            ci_lines.append("l:" + d[:6].hex())
    with open(out / "fingerprints-ci.txt", "w", encoding="utf-8") as fh:
        fh.write(header)
        fh.write("\n".join(ci_lines) + "\n")
    size = (out / "fingerprints-ci.txt").stat().st_size
    print(f"sources: {len(index)} files; full: {len(blocks)} blocks, {len(lines)} lines; "
          f"ci: {len(ci_lines)} entries, {size} bytes (budget {budget})")
    return 0


def _even_sample(seq, n):
    if n <= 0 or not seq:
        return []
    if n >= len(seq):
        return list(seq)
    step = len(seq) / n
    return [seq[int(i * step)] for i in range(n)]


def _expand_files(pattern):
    pattern = os.path.expanduser(pattern)
    p = Path(pattern)
    if p.is_file():
        return [p]
    anchor = Path(p.anchor)
    rel = str(p.relative_to(anchor))
    return [f for f in anchor.glob(rel) if f.is_file()]


def main(argv=None):
    parser = argparse.ArgumentParser(prog="release_gate.py", description=__doc__.split("\n\n")[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    def private_opts(p):
        p.add_argument("--private-dir", help="folder with terms.tsv, codec-digests.txt, fingerprints.txt")
        p.add_argument("--terms", help="private terms file (id<TAB>category<TAB>regex)")
        p.add_argument("--codec-digests", help="private codec digest list")
        p.add_argument("--fingerprints", help="private fingerprint file (see build-private)")
        p.add_argument("--require-private", action="store_true",
                       help="fail (exit 2) unless terms, codec digests and fingerprints are all loaded")

    scan = sub.add_parser("scan", help="scan a git ref, its unpushed history, a folder and/or distributions")
    scan.add_argument("--config", required=True)
    scan.add_argument("--repo")
    scan.add_argument("--ref", help="branch, tag or commit to publish")
    scan.add_argument("--base", help="history already public (default: the config's history.base); '' = none")
    scan.add_argument("--full-history", action="store_true", help="scan every commit reachable from --ref")
    scan.add_argument("--dir", help="scan a plain folder as the tree")
    scan.add_argument("--dist", action="append", help="wheel or sdist to scan (repeatable)")
    scan.add_argument("--report", help="write a Markdown report")
    scan.add_argument("--json", help="write a JSON report")
    scan.add_argument("--quiet", action="store_true")
    private_opts(scan)
    scan.set_defaults(func=cmd_scan)

    hook = sub.add_parser("hook", help="git pre-push hook")
    hook.add_argument("--config", required=True)
    hook.add_argument("--repo", default=".")
    hook.add_argument("remote_name", nargs="?")
    hook.add_argument("remote_url", nargs="?")
    private_opts(hook)
    hook.set_defaults(func=cmd_hook, stdin=None)

    build = sub.add_parser("build-private", help="build fingerprint files from local private material")
    build.add_argument("--sources", required=True, help="TOML listing private source globs")
    build.add_argument("--out", required=True)
    build.add_argument("--ci-budget", default=45000, help="max bytes of the CI fingerprint file (GitHub secret: 48 KB)")
    build.set_defaults(func=cmd_build_private)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except GateError as exc:
        print(f"release gate error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
