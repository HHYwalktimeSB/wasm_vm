"""Compile a statically typed subset of Python to a robot C guest."""

import argparse
import ast
from dataclasses import dataclass
from pathlib import Path
import sys


class CompileError(Exception):
    pass


def fail(node, message):
    raise CompileError(f"{node.lineno}:{node.col_offset + 1}: {message}")


@dataclass(frozen=True)
class Signature:
    c_name: str
    params: tuple[str, ...]
    result: str


C_TYPES = {"int": "int32_t", "bool": "bool", "None": "void",
           "radar": "robot_py_radar", "motor": "robot_py_motor"}
API = {
    "motor_set_rpm": Signature("robot_py_motor_set_rpm", ("int", "int"), "int"),
    "motor_read_feedback": Signature("robot_py_motor_read", ("int",), "motor"),
    "radar_scan": Signature("robot_py_radar_scan", ("int", "int"), "radar"),
    "sleep_ms": Signature("robot_py_sleep_ms", ("int",), "None"),
}
FIELDS = {
    "radar": {"result": "int", "detected": "bool", "distance_cm": "int", "bearing_degrees": "int"},
    "motor": {"result": "int", "measured_rpm": "int", "status": "int"},
}
CONSTANTS = {
    "MOTOR_DEFAULT_ADDRESS": "ROBOT_MOTOR_DEFAULT_ADDRESS",
    "RADAR_DEFAULT_ADDRESS": "ROBOT_RADAR_DEFAULT_ADDRESS",
    **{name: f"ROBOT_IO_{name}" for name in (
        "OK", "BUSY", "WOULD_BLOCK", "INVALID", "REJECTED", "ADDRESS_NACK", "DATA_NACK"
    )},
}
ARITHMETIC = {ast.Add: "+", ast.Sub: "-", ast.Mult: "*"}
COMPARISONS = {ast.Eq: "==", ast.NotEq: "!=", ast.Lt: "<", ast.LtE: "<=",
               ast.Gt: ">", ast.GtE: ">="}


def annotation(node, allowed):
    if isinstance(node, ast.Name) and node.id in allowed:
        return node.id
    if isinstance(node, ast.Constant) and node.value is None and "None" in allowed:
        return "None"
    fail(node, f"expected type {' or '.join(allowed)}")


class FunctionCompiler:
    def __init__(self, function, signature, signatures, has_robot):
        self.function = function
        self.signature = signature
        self.signatures = signatures
        self.has_robot = has_robot
        self.locals = {}
        self.assigned = set()
        self.lines = []
        self.depth = 1
        self.loop_depth = 0
        self.serial = 0
        self.calls = {}

    def emit(self, line):
        self.lines.append("    " * self.depth + line)

    def begin(self, line):
        self.emit(line + " {")
        self.depth += 1

    def end(self):
        self.depth -= 1
        self.emit("}")

    def temp(self, kind, value):
        self.serial += 1
        name = f"t_{self.serial}"
        self.emit(f"{C_TYPES[kind]} {name} = {value};")
        return name

    def bind(self, node, name, kind):
        if kind == "None":
            fail(node, "cannot assign a function result of type None")
        if name in self.locals and self.locals[name][0] != kind:
            fail(node, f"{name} already has type {self.locals[name][0]}")
        if name not in self.locals:
            self.locals[name] = (kind, f"v_{len(self.locals)}")
        self.assigned.add(name)
        return self.locals[name][1]

    def expect(self, node, kind):
        actual, value = self.expr(node)
        if actual != kind:
            fail(node, f"expected {kind}, got {actual}")
        return value

    def robot_attribute(self, node):
        return (self.has_robot and isinstance(node, ast.Attribute)
                and isinstance(node.value, ast.Name) and node.value.id == "robot"
                and "robot" not in self.function_local_names)

    def call(self, node):
        if self.robot_attribute(node.func):
            signature = API.get(node.func.attr)
        elif isinstance(node.func, ast.Name) and node.func.id not in self.function_local_names:
            signature = self.signatures.get(node.func.id)
            if signature is not None:
                self.calls[node.func.id] = node
        else:
            signature = None
        if signature is None:
            fail(node, "expected a declared function or supported robot API")
        if node.keywords or len(node.args) != len(signature.params):
            fail(node, f"expected {len(signature.params)} positional arguments")
        args = [self.expect(arg, kind) for arg, kind in zip(node.args, signature.params)]
        call = f"{signature.c_name}({', '.join(args)})"
        if signature.result == "None":
            self.emit(call + ";")
            return "None", ""
        return signature.result, self.temp(signature.result, call)

    def expr(self, node):
        if isinstance(node, ast.Constant):
            if type(node.value) is bool:
                return "bool", str(node.value).lower()
            if type(node.value) is int and -(2**31) <= node.value < 2**31:
                return "int", str(node.value)
            fail(node, "expected a signed 32-bit integer or boolean literal")
        if isinstance(node, ast.Name):
            if node.id not in self.assigned:
                fail(node, f"{node.id} may be undefined here")
            return self.locals[node.id]
        if isinstance(node, ast.Attribute):
            if self.robot_attribute(node) and node.attr in CONSTANTS:
                return "int", f"(int32_t){CONSTANTS[node.attr]}"
            kind, value = self.expr(node.value)
            field = FIELDS.get(kind, {}).get(node.attr)
            if field is None:
                fail(node, f"{kind} has no supported field {node.attr}")
            return field, f"{value}.{node.attr}"
        if isinstance(node, ast.Call):
            return self.call(node)
        if isinstance(node, ast.UnaryOp):
            if isinstance(node.op, ast.Not):
                return "bool", f"(!{self.expect(node.operand, 'bool')})"
            if isinstance(node.op, ast.USub):
                if isinstance(node.operand, ast.Constant) and node.operand.value == 2**31:
                    return "int", "INT32_MIN"
                value = self.expect(node.operand, "int")
                return "int", f"((int32_t)(0u - (uint32_t){value}))"
        if isinstance(node, ast.BinOp):
            op = type(node.op)
            if op in ARITHMETIC or op in (ast.FloorDiv, ast.Mod):
                left = self.expect(node.left, "int")
                right = self.expect(node.right, "int")
                if op in ARITHMETIC:
                    return "int", f"((int32_t)((uint32_t){left} {ARITHMETIC[op]} (uint32_t){right}))"
                helper = "robot_py_floor_div" if op is ast.FloorDiv else "robot_py_mod"
                return "int", self.temp("int", f"{helper}({left}, {right})")
        if isinstance(node, ast.Compare) and len(node.ops) == 1:
            op = COMPARISONS.get(type(node.ops[0]))
            if op is not None:
                kind, left = self.expr(node.left)
                if kind != "int" and not (kind == "bool" and op in ("==", "!=")):
                    fail(node, "comparison requires integers or boolean equality")
                right = self.expect(node.comparators[0], kind)
                return "bool", self.temp("bool", f"{left} {op} {right}")
        if isinstance(node, ast.BoolOp):
            result = self.temp("bool", self.expect(node.values[0], "bool"))
            for value in node.values[1:]:
                condition = result if isinstance(node.op, ast.And) else f"!{result}"
                self.begin(f"if ({condition})")
                self.emit(f"{result} = {self.expect(value, 'bool')};")
                self.end()
            return "bool", result
        fail(node, f"unsupported expression: {type(node).__name__}")

    def block(self, statements):
        falls_through = True
        for node in statements:
            if not falls_through:
                fail(node, "unreachable statement")
            falls_through = self.statement(node)
        return falls_through

    def statement(self, node):
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            kind, value = self.expr(node.value)
            target = self.bind(node, node.targets[0].id, kind)
            self.emit(f"{target} = {value};")
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.value is not None:
            kind = annotation(node.annotation, ("int", "bool"))
            value = self.expect(node.value, kind)
            target = self.bind(node, node.target.id, kind)
            self.emit(f"{target} = {value};")
        elif isinstance(node, ast.Expr) and isinstance(node.value, ast.Call):
            kind, value = self.call(node.value)
            if kind != "None":
                self.emit(f"(void){value};")
        elif isinstance(node, ast.Return):
            if self.signature.result == "None":
                if node.value is not None and not (isinstance(node.value, ast.Constant) and node.value.value is None):
                    fail(node, "expected return without a value")
                self.emit("return;")
            else:
                if node.value is None:
                    fail(node, "expected a return value")
                self.emit(f"return {self.expect(node.value, self.signature.result)};")
            return False
        elif isinstance(node, ast.If):
            return self.conditional(node)
        elif isinstance(node, (ast.While, ast.For)):
            self.loop(node)
        elif isinstance(node, (ast.Break, ast.Continue)) and self.loop_depth:
            self.emit("break;" if isinstance(node, ast.Break) else "continue;")
            return False
        elif isinstance(node, ast.Assert) and node.msg is None:
            condition = self.expect(node.test, "bool")
            self.emit(f"if (!{condition}) __builtin_trap();")
        elif not isinstance(node, ast.Pass):
            fail(node, f"unsupported statement: {type(node).__name__}")
        return True

    def conditional(self, node):
        condition = self.expect(node.test, "bool")
        incoming = self.assigned.copy()
        self.begin(f"if ({condition})")
        left = self.block(node.body)
        left_assigned = self.assigned
        self.end()
        self.assigned = incoming
        if node.orelse:
            self.begin("else")
            right = self.block(node.orelse)
            self.end()
        else:
            right = True
        if not right:
            self.assigned = left_assigned
        elif left:
            self.assigned &= left_assigned
        return left or right

    def loop(self, node):
        if node.orelse:
            fail(node, "loop else is unsupported")
        incoming = self.assigned.copy()
        if isinstance(node, ast.While):
            self.begin("while (true)")
            condition = self.expect(node.test, "bool")
            self.emit(f"if (!{condition}) break;")
        else:
            call = node.iter
            if not (isinstance(node.target, ast.Name) and isinstance(call, ast.Call)
                    and isinstance(call.func, ast.Name) and call.func.id == "range"
                    and "range" not in self.function_local_names and "range" not in self.signatures
                    and not call.keywords and len(call.args) in (1, 2)):
                fail(node, "expected for name in range(stop) or range(start, stop)")
            start = self.temp("int", self.expect(call.args[0], "int")) if len(call.args) == 2 else "0"
            stop = self.temp("int", self.expect(call.args[-1], "int"))
            index = self.temp("int", start)
            self.begin(f"for (; {index} < {stop}; ++{index})")
            target = self.bind(node, node.target.id, "int")
            self.emit(f"{target} = {index};")
        self.loop_depth += 1
        self.block(node.body)
        self.loop_depth -= 1
        self.end()
        self.assigned = incoming

    def compile(self):
        params = []
        args = self.function.args.args
        self.function_local_names = {arg.arg for arg in args}
        self.function_local_names.update(node.id for node in ast.walk(self.function)
                                         if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store))
        for arg, kind in zip(args, self.signature.params):
            name = self.bind(arg, arg.arg, kind)
            params.append(f"{C_TYPES[kind]} {name}")
        param_count = len(params)
        body = list(self.function.body)
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
            body.pop(0)
        if self.block(body) and self.signature.result != "None":
            fail(self.function, "function may end without returning a value")
        prefix = "" if self.function.name == "main" else "static "
        declaration = f"{prefix}{C_TYPES[self.signature.result]} {self.signature.c_name}({', '.join(params) or 'void'})"
        locals_ = [f"    {C_TYPES[kind]} {name};"
                   for kind, name in list(self.locals.values())[param_count:]]
        return declaration, "\n".join([declaration + " {", *locals_, *self.lines, "}"])


def compile_source(source):
    module = ast.parse(source)
    has_robot = False
    functions = {}
    signatures = {}
    for index, node in enumerate(module.body):
        if index == 0 and isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            continue
        if isinstance(node, ast.Import) and [(item.name, item.asname) for item in node.names] == [("robot", None)]:
            has_robot = True
            continue
        if not isinstance(node, ast.FunctionDef):
            fail(node, "module scope supports only import robot and function definitions")
        if getattr(node, "type_params", ()):
            fail(node, "generic functions are unsupported")
        args = node.args
        if node.decorator_list or args.posonlyargs or args.kwonlyargs or args.vararg or args.kwarg or args.defaults:
            fail(node, "functions accept only ordinary parameters without defaults")
        if node.name in functions or node.name in ("robot", "range"):
            fail(node, f"duplicate or reserved function name: {node.name}")
        if len({arg.arg for arg in args.args}) != len(args.args):
            fail(node, "duplicate parameter name")
        params = tuple(annotation(arg.annotation, ("int", "bool")) if arg.annotation else
                       fail(arg, "parameter needs an int or bool annotation") for arg in args.args)
        result = annotation(node.returns, ("int", "bool", "None")) if node.returns else "None"
        if node.name == "main" and (params or result != "None"):
            fail(node, "entry point must be main() -> None")
        name = "robot_main_v1" if node.name == "main" else f"fn_{len(functions)}"
        functions[node.name] = node
        signatures[node.name] = Signature(name, params, result)
    if "main" not in functions:
        raise CompileError("missing main() entry point")

    declarations, definitions, edges = [], [], {}
    for name, node in functions.items():
        compiler = FunctionCompiler(node, signatures[name], signatures, has_robot)
        declaration, definition = compiler.compile()
        declarations.append(declaration + ";")
        definitions.append(definition)
        edges[name] = compiler.calls

    visiting, done = set(), set()

    def check_cycles(name):
        visiting.add(name)
        for callee, call in edges[name].items():
            if callee in visiting:
                fail(call, "recursive calls are unsupported")
            if callee == "main":
                fail(call, "main is the guest entry point and cannot be called")
            if callee not in done:
                check_cycles(callee)
        visiting.remove(name)
        done.add(name)

    for name in functions:
        if name not in done:
            check_cycles(name)
    return "\n\n".join(['#include "robot_python.h"', "\n".join(declarations), *definitions]) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("-o", "--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        output = compile_source(args.source.read_text(encoding="utf-8-sig"))
        args.output.write_text(output, encoding="utf-8")
    except SyntaxError as error:
        print(f"{args.source}:{error.lineno}:{error.offset}: {error.msg}", file=sys.stderr)
        return 1
    except (CompileError, OSError, UnicodeError, RecursionError) as error:
        print(f"{args.source}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
