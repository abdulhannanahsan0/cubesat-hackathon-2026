"""
equation.py — engineering-unit conversion equations supplied at runtime.

Equations come from a JSON file, so they are evaluated with a whitelist AST
interpreter rather than eval(): only numbers, the variable RAW, arithmetic,
comparisons, conditional expressions and a few math functions are allowed.

    "RAW * 0.01"              "(RAW * 0.1) - 40"
    "0.5*RAW**2 + 3*RAW - 2"  "sqrt(RAW) if RAW > 0 else 0"
"""
import ast
import math
import operator

_BIN = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
        ast.Div: operator.truediv, ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod,
        ast.Pow: operator.pow, ast.BitAnd: operator.and_, ast.BitOr: operator.or_,
        ast.RShift: operator.rshift, ast.LShift: operator.lshift}
_UN = {ast.USub: operator.neg, ast.UAdd: operator.pos}
_CMP = {ast.Gt: operator.gt, ast.GtE: operator.ge, ast.Lt: operator.lt, ast.LtE: operator.le,
        ast.Eq: operator.eq, ast.NotEq: operator.ne}
_FUNCS = {"sqrt": math.sqrt, "log": math.log, "log10": math.log10, "exp": math.exp,
          "sin": math.sin, "cos": math.cos, "abs": abs, "min": min, "max": max, "round": round}


class EquationError(ValueError):
    pass


class Equation:
    def __init__(self, text: str):
        self.text = text.strip() or "RAW"
        try:
            self.tree = ast.parse(self.text, mode="eval")
        except SyntaxError as e:
            raise EquationError(f"syntax error in '{self.text}': {e.msg}") from None
        self._check(self.tree.body)

    def _check(self, n):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
            return
        if isinstance(n, ast.Name):
            if n.id not in ("RAW", "pi", "e"):
                raise EquationError(f"unknown name '{n.id}' in '{self.text}'")
            return
        if isinstance(n, ast.BinOp) and type(n.op) in _BIN:
            self._check(n.left); self._check(n.right); return
        if isinstance(n, ast.UnaryOp) and type(n.op) in _UN:
            self._check(n.operand); return
        if isinstance(n, ast.Compare) and all(type(o) in _CMP for o in n.ops):
            self._check(n.left); [self._check(c) for c in n.comparators]; return
        if isinstance(n, ast.IfExp):
            self._check(n.test); self._check(n.body); self._check(n.orelse); return
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in _FUNCS and not n.keywords:
            [self._check(a) for a in n.args]; return
        raise EquationError(f"construct not allowed in '{self.text}'")

    def __call__(self, raw):
        return self._ev(self.tree.body, raw)

    def _ev(self, n, raw):
        if isinstance(n, ast.Constant):
            return n.value
        if isinstance(n, ast.Name):
            return {"RAW": raw, "pi": math.pi, "e": math.e}[n.id]
        if isinstance(n, ast.BinOp):
            return _BIN[type(n.op)](self._ev(n.left, raw), self._ev(n.right, raw))
        if isinstance(n, ast.UnaryOp):
            return _UN[type(n.op)](self._ev(n.operand, raw))
        if isinstance(n, ast.Compare):
            left = self._ev(n.left, raw)
            for op, c in zip(n.ops, n.comparators):
                right = self._ev(c, raw)
                if not _CMP[type(op)](left, right):
                    return False
                left = right
            return True
        if isinstance(n, ast.IfExp):
            return self._ev(n.body, raw) if self._ev(n.test, raw) else self._ev(n.orelse, raw)
        if isinstance(n, ast.Call):
            return _FUNCS[n.func.id](*(self._ev(a, raw) for a in n.args))
        raise EquationError("unreachable")
