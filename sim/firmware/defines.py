"""Pembaca `#define` dari sumber C ESP-Drone.

Praprosesor kecil: mendukung #define (objek, bukan makro fungsi), #undef, #ifdef, #ifndef,
#if/#elif dengan defined(), !, &&, ||, #else, #endif (bersarang), komentar // dan /* */,
serta baris lanjutan '\\'. #include dan #error diabaikan.

Nilai dievaluasi aman (angka, + - * / ( ), referensi makro lain). Sufiks 'f' dan cast
(float)/(double) dibuang. true/false -> 1.0/0.0. Yang tidak bisa dievaluasi tetap string.
Makro dengan nama sama di file berbeda: definisi terakhir menang (urutan file penting).
"""
from __future__ import annotations

import ast
import operator
import re
from pathlib import Path

REF_DIR = Path(__file__).resolve().parents[1] / "ref" / "esp-drone"
DEFAULT_TARGET = "CONFIG_TARGET_ESP32_S2_DRONE_V1_2"
IDF_TARGET = "CONFIG_IDF_TARGET_ESP32S3"

# Urutan baca file (lihat RENCANA.md Task 1).
FILE_ORDER = [
    "config.h",
    "stabilizer_types.h",
    "pid.h",
    "motors.h",
    "attitude_pid_controller.c",
    "sensors_mpu6050_hm5883L_ms5611.c",
    "sensfusion6.c",
    "estimator_complementary.c",
    "power_distribution_stock.c",
    "crtp_commander_rpyt.c",
    "mpu6050.h",
    "commander.h",
]

_IDENT = re.compile(r"[A-Za-z_]\w*")
_FLOAT_SUFFIX = re.compile(r"(\d+\.\d*|\.\d+|\d+)([eE][-+]?\d+)?[fF]\b")
_INT_SUFFIX = re.compile(r"\b(\d+)[uUlL]+\b")
_CAST = re.compile(r"\(\s*(?:float|double|int|uint\d+_t|int\d+_t)\s*\)")
_DEFINED = re.compile(r"defined\s*\(\s*([A-Za-z_]\w*)\s*\)|defined\s+([A-Za-z_]\w*)")

_BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv}
_UNOPS = {ast.UAdd: operator.pos, ast.USub: operator.neg}


def _strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _logical_lines(text: str) -> list[str]:
    return _strip_comments(text).replace("\\\n", " ").splitlines()


def _safe_eval(expr: str) -> float:
    """Evaluasi ekspresi aritmetika murni; raise ValueError kalau ada hal lain."""
    node = ast.parse(expr, mode="eval").body

    def ev(n):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
            return float(n.value)
        if isinstance(n, ast.BinOp) and type(n.op) in _BINOPS:
            return _BINOPS[type(n.op)](ev(n.left), ev(n.right))
        if isinstance(n, ast.UnaryOp) and type(n.op) in _UNOPS:
            return _UNOPS[type(n.op)](ev(n.operand))
        raise ValueError(f"bukan aritmetika: {ast.dump(n)}")

    return ev(node)


def _resolve(name: str, raw: dict[str, str], cache: dict, stack: tuple = ()) -> float | str:
    if name in cache:
        return cache[name]
    text = raw[name].strip()
    if text == "":
        cache[name] = ""
        return ""
    low = text.lower()
    if low in ("true", "false"):
        cache[name] = 1.0 if low == "true" else 0.0
        return cache[name]
    expr = _CAST.sub("", text)
    expr = _FLOAT_SUFFIX.sub(lambda m: m.group(1) + (m.group(2) or ""), expr)
    expr = _INT_SUFFIX.sub(r"\1", expr)

    failed = False

    def sub_ident(m):
        nonlocal failed
        ident = m.group(0)
        if re.fullmatch(r"[eE]", ident):
            return ident
        if ident in raw and ident not in stack:
            v = _resolve(ident, raw, cache, stack + (name,))
            if isinstance(v, float):
                return repr(v)
        failed = True
        return ident

    expr = re.sub(r"(?<![\d.])[A-Za-z_]\w*", sub_ident, expr)
    if not failed:
        try:
            cache[name] = _safe_eval(expr)
            return cache[name]
        except (ValueError, SyntaxError, ZeroDivisionError):
            pass
    cache[name] = text
    return text


def _eval_condition(cond: str, raw: dict[str, str]) -> bool:
    expr = _DEFINED.sub(lambda m: " 1 " if (m.group(1) or m.group(2)) in raw else " 0 ", cond)
    cache: dict = {}

    def sub_ident(m):
        ident = m.group(0)
        if ident in ("and", "or", "not"):
            return ident
        if ident in raw:
            v = _resolve(ident, raw, cache)
            return repr(v) if isinstance(v, float) else "0"
        return "0"  # makro tak terdefinisi bernilai 0, seperti praprosesor C

    expr = expr.replace("&&", " and ").replace("||", " or ")
    expr = re.sub(r"!(?!=)", " not ", expr)
    expr = _FLOAT_SUFFIX.sub(lambda m: m.group(1), expr)
    expr = re.sub(r"[A-Za-z_]\w*", sub_ident, expr).strip()
    tree = ast.parse(expr, mode="eval")
    for n in ast.walk(tree):
        if not isinstance(n, (ast.Expression, ast.BoolOp, ast.UnaryOp, ast.BinOp, ast.Compare, ast.Constant,
                              ast.And, ast.Or, ast.Not, ast.USub, ast.UAdd, ast.Add, ast.Sub, ast.Mult,
                              ast.Div, ast.Gt, ast.Lt, ast.GtE, ast.LtE, ast.Eq, ast.NotEq)):
            raise ValueError(f"kondisi #if tidak didukung: {cond!r}")
    return bool(eval(compile(tree, "<if>", "eval"), {"__builtins__": {}}, {}))


def read_defines(paths: list[Path], predefined: set[str]) -> dict[str, float | str]:
    """Baca #define dari `paths` berurutan. `predefined` = makro yang dianggap sudah terdefinisi."""
    raw: dict[str, str] = {name: "" for name in predefined}
    for path in paths:
        stack: list[list[bool]] = []  # [aktif_induk, sudah_ada_cabang_benar, aktif_sekarang]
        for line in _logical_lines(Path(path).read_text(encoding="utf-8", errors="replace")):
            s = line.strip()
            if not s.startswith("#"):
                continue
            m = re.match(r"#\s*(\w+)\s*(.*)$", s)
            if not m:
                continue
            word, rest = m.group(1), m.group(2).strip()
            active = stack[-1][2] if stack else True
            if word in ("ifdef", "ifndef"):
                name = rest.split()[0]
                cond = (name in raw) == (word == "ifdef")
                stack.append([active, active and cond, active and cond])
            elif word == "if":
                cond = active and _eval_condition(rest, raw)
                stack.append([active, cond, cond])
            elif word == "elif":
                parent, taken, _ = stack[-1]
                cond = parent and not taken and _eval_condition(rest, raw)
                stack[-1] = [parent, taken or cond, cond]
            elif word == "else":
                parent, taken, _ = stack[-1]
                stack[-1] = [parent, True, parent and not taken]
            elif word == "endif":
                stack.pop()
            elif not active:
                continue
            elif word == "define":
                dm = re.match(r"([A-Za-z_]\w*)(\()?\s*(.*)$", rest)
                if dm and not dm.group(2):  # makro fungsi dilewati
                    raw[dm.group(1)] = dm.group(3).strip()
            elif word == "undef":
                raw.pop(rest.split()[0], None)
        if stack:
            raise ValueError(f"{path}: #if tidak ditutup ({len(stack)} tingkat)")
    cache: dict = {}
    return {name: _resolve(name, raw, cache) for name in raw}


def load_espdrone_defines(target: str | None = DEFAULT_TARGET) -> dict[str, float | str]:
    """Baca semua #define relevan dari ref/esp-drone untuk target build yang diberikan."""
    predefined = {IDF_TARGET} if target is None else {target, IDF_TARGET}
    return read_defines([REF_DIR / f for f in FILE_ORDER], predefined)


def require(defs: dict, names: list[str]) -> dict[str, float]:
    """Ambil makro numerik; raise KeyError yang menyebut SEMUA nama yang hilang/bukan angka."""
    missing = [n for n in names if not isinstance(defs.get(n), float)]
    if missing:
        raise KeyError("makro ESP-Drone tidak ditemukan atau bukan angka: " + ", ".join(missing))
    return {n: defs[n] for n in names}
