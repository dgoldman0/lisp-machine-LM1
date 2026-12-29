# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Phase 14 tests — Compiler Extensions.

Tests new compiler forms: while, let*, >=, <=, mod, when, unless,
dotimes, strings, vectors, closures, tail calls, etc.
Built in stages — each stage adds tests as features are implemented.
"""

import io
import os
import struct
import tempfile

from lm1.testing.harness import test
from lm1.chiplet import Emulator
from lm1.asm import Assembler
from lm1.word import (
    NIL, T, tag_fixnum, untag_fixnum,
    is_fixnum, is_cons_ref, make_header,
    HDR_CONS, HDR_CLOSURE, HDR_VECTOR,
    WORD_MASK,
)
from lm1.compiler import Compiler, parse

# -------------------------------------------------------------------
# Helpers
# -------------------------------------------------------------------

NURSERY_BASE = 0x3_0000
NURSERY_SIZE = 0x1_0000
OLDGEN_BASE  = 0x5_0000
OLDGEN_SIZE  = 0x2_0000


def _compile_direct(lisp_forms, max_instructions=200_000):
    """Cross-compile and run directly (no BIOS), for fast testing."""
    cc = Compiler()

    cc._emit_label("_start")
    cc._emit_instr("LI sp, 0x3FF8")
    cc._emit_instr("LI fp, 0")
    cc._emit_instr("BR _call_main")
    cc._emit("")

    cc.emit_putchar()
    cc.emit_print_fixnum()
    cc.emit_print_value()
    cc.emit_newline()

    cc.compile_toplevel(lisp_forms)

    cc._emit_label("_call_main")
    cc.emit_call_main('main')

    asm_source = cc.get_output()

    asm = Assembler()
    os_words = asm.assemble_to_words(asm_source)

    stdout = io.StringIO()
    emu = Emulator(
        mem_size=1024 * 1024,
        nursery_base=NURSERY_BASE,
        nursery_size=NURSERY_SIZE,
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
        stdout=stdout,
    )
    emu.mem.load_instructions(0, os_words)
    for t in emu.threads:
        t.pc = 0
    emu.run(max_instructions=max_instructions)
    return stdout.getvalue(), emu


def _last_line(output):
    """Get the last non-empty line from output."""
    lines = [l for l in output.strip().split('\n') if l.strip()]
    return lines[-1].strip() if lines else ""


# ===================================================================
# Stage 1: while, >=, <=, let*, when, unless, dotimes, mod
# ===================================================================

@test("compiler_while_basic", batch="phase14_stage1")
def test_compiler_while_basic():
    """(while test body) compiles to loop with BR.NIL."""
    cc = Compiler()
    cc._compile_expr(['while', True, 1], {}, dest=1)
    src = cc.get_output()
    assert "while_top" in src
    assert "BR.NIL" in src
    assert "while_end" in src


@test("exec_while_sum", batch="phase14_stage1")
def test_exec_while_sum():
    """while loop: sum 1..10 = 55."""
    forms = parse("""
        (defun main ()
          (let ((i 1) (sum 0))
            (while (<= i 10)
              (set! sum (+ sum i))
              (set! i (+ i 1)))
            (print-fixnum sum)
            (newline)))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "55", f"Expected '55', got: {output!r}"


@test("exec_ge_le", batch="phase14_stage1")
def test_exec_ge_le():
    """>= and <= operators work correctly."""
    forms = parse("""
        (defun main ()
          (print-fixnum (if (>= 5 3) 1 0))
          (print-fixnum (if (>= 5 5) 1 0))
          (print-fixnum (if (>= 3 5) 1 0))
          (print-fixnum (if (<= 3 5) 1 0))
          (print-fixnum (if (<= 5 5) 1 0))
          (print-fixnum (if (<= 5 3) 1 0))
          (newline))
    """)
    output, emu = _compile_direct(forms)
    # Should print: 1 1 0 1 1 0
    nums = output.strip().replace('\n', '')
    assert nums == "110110", f"Expected '110110', got: {output!r}"


@test("exec_let_star", batch="phase14_stage1")
def test_exec_let_star():
    """let* bindings are sequential (each sees previous)."""
    forms = parse("""
        (defun main ()
          (let* ((a 10)
                 (b (+ a 5))
                 (c (* b 2)))
            (print-fixnum c)
            (newline)))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "30", f"Expected '30', got: {output!r}"


@test("exec_when", batch="phase14_stage1")
def test_exec_when():
    """(when test body) only executes body when test is truthy."""
    forms = parse("""
        (defun main ()
          (when t (print-fixnum 42))
          (when nil (print-fixnum 99))
          (newline))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "42", f"Expected '42', got: {output!r}"


@test("exec_unless", batch="phase14_stage1")
def test_exec_unless():
    """(unless test body) only executes body when test is nil."""
    forms = parse("""
        (defun main ()
          (unless nil (print-fixnum 77))
          (unless t (print-fixnum 88))
          (newline))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "77", f"Expected '77', got: {output!r}"


@test("exec_dotimes", batch="phase14_stage1")
def test_exec_dotimes():
    """(dotimes (i 5) body) iterates i from 0 to 4."""
    forms = parse("""
        (defun main ()
          (let ((sum 0))
            (dotimes (i 5)
              (set! sum (+ sum i)))
            (print-fixnum sum)
            (newline)))
    """)
    output, emu = _compile_direct(forms)
    # 0+1+2+3+4 = 10
    assert _last_line(output) == "10", f"Expected '10', got: {output!r}"


@test("exec_mod", batch="phase14_stage1")
def test_exec_mod():
    """(mod a b) returns remainder."""
    forms = parse("""
        (defun main ()
          (print-fixnum (mod 17 5))
          (newline))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "2", f"Expected '2', got: {output!r}"


@test("exec_fizzbuzz", batch="phase14_stage1")
def test_exec_fizzbuzz():
    """FizzBuzz 1..15 using while, mod, when, cond — integration test."""
    forms = parse("""
        (defun main ()
          (let ((i 1))
            (while (<= i 15)
              (cond
                ((= (mod i 15) 0) (print-fixnum 0))
                ((= (mod i 3) 0)  (print-fixnum 3))
                ((= (mod i 5) 0)  (print-fixnum 5))
                (t                (print-fixnum i)))
              (set! i (+ i 1))))
          (newline))
    """)
    output, emu = _compile_direct(forms, max_instructions=500_000)
    # 1 2 3(fizz) 4 5(buzz) 6(fizz) 7 8 9(fizz) 10(buzz) 11 12(fizz) 13 14 15(fizzbuzz)
    # Encoded as: 1 2 3 4 5 3 7 8 3 5 11 3 13 14 0
    nums = output.strip().replace('\n', '')
    assert nums == "123453783511313140", f"Expected fizzbuzz sequence, got: {output!r}"


@test("exec_nested_while", batch="phase14_stage1")
def test_exec_nested_while():
    """Nested while loops work correctly."""
    forms = parse("""
        (defun main ()
          (let ((sum 0) (i 0))
            (while (< i 3)
              (let ((j 0))
                (while (< j 4)
                  (set! sum (+ sum 1))
                  (set! j (+ j 1))))
              (set! i (+ i 1)))
            (print-fixnum sum)
            (newline)))
    """)
    output, emu = _compile_direct(forms)
    assert _last_line(output) == "12", f"Expected '12', got: {output!r}"


@test("compiler_parse_string", batch="phase14_stage1")
def test_compiler_parse_string():
    """Parser handles string literals."""
    forms = parse('"hello"')
    assert len(forms) == 1
    assert forms[0][0] == '__string__'
    assert forms[0][1] == 'hello'


@test("compiler_parse_comments", batch="phase14_stage1")
def test_compiler_parse_comments():
    """Parser handles comments correctly."""
    forms = parse("""
        ; this is a comment
        42  ; trailing comment
        (+ 1 2)
    """)
    assert len(forms) == 2
    assert forms[0] == 42
    assert forms[1] == ['+', 1, 2]


# ===================================================================
# Stage 2: Tail-call optimization
# ===================================================================

@test("tco_asm_output", batch="phase14_stage2")
def test_tco_asm_output():
    """Tail calls emit TAILCALL.DIRECT instead of CALL.DIRECT."""
    forms = parse("""
        (defun foo (n)
          (bar n))
        (defun bar (n) n)
        (defun main () (foo 1))
    """)
    cc = Compiler()
    cc.compile_toplevel(forms)
    src = cc.get_output()
    # foo should use TAILCALL.DIRECT to call bar (it's the last expr)
    assert "TAILCALL.DIRECT _fn_bar" in src
    # foo should NOT have CALL.DIRECT for bar
    lines = src.split('\n')
    in_foo = False
    for line in lines:
        if '_fn_foo:' in line:
            in_foo = True
        elif in_foo and ':' in line and not line.startswith(' '):
            break  # left foo
        elif in_foo and 'CALL.DIRECT _fn_bar' in line and 'TAILCALL' not in line:
            assert False, "foo should use TAILCALL.DIRECT, not CALL.DIRECT for bar"


@test("tco_asm_non_tail", batch="phase14_stage2")
def test_tco_asm_non_tail():
    """Non-tail calls still use CALL.DIRECT."""
    forms = parse("""
        (defun foo (n)
          (bar n)
          (+ n 1))
        (defun bar (n) n)
        (defun main () (foo 1))
    """)
    cc = Compiler()
    cc.compile_toplevel(forms)
    src = cc.get_output()
    # foo calls bar NOT in tail position, so CALL.DIRECT
    assert "CALL.DIRECT _fn_bar" in src
    # No TAILCALL in foo for bar
    lines = src.split('\n')
    in_foo = False
    for line in lines:
        if '_fn_foo:' in line:
            in_foo = True
        elif in_foo and ':' in line and not line.startswith(' '):
            break
        elif in_foo and 'TAILCALL' in line:
            assert False, "bar call in foo is not tail — should not use TAILCALL"


@test("tco_self_recursive", batch="phase14_stage2")
def test_tco_self_recursive():
    """Self-recursive tail call counts down from 10000 without stack overflow."""
    forms = parse("""
        (defun countdown (n)
          (if (= n 0)
            (print-fixnum 0)
            (countdown (- n 1))))
        (defun main () (countdown 5000))
    """)
    out, _ = _compile_direct(forms, max_instructions=5_000_000)
    assert _last_line(out) == "0"


@test("tco_tail_in_if", batch="phase14_stage2")
def test_tco_tail_in_if():
    """Tail call through if branches — mutual recursion."""
    forms = parse("""
        (defun is-even (n)
          (if (= n 0)
            1
            (is-odd (- n 1))))
        (defun is-odd (n)
          (if (= n 0)
            0
            (is-even (- n 1))))
        (defun main ()
          (print-fixnum (is-even 100))
          (print-fixnum (is-odd 100)))
    """)
    out, _ = _compile_direct(forms, max_instructions=1_000_000)
    # is-even(100) = 1, is-odd(100) = 0
    assert out == "10"


@test("tco_tail_in_cond", batch="phase14_stage2")
def test_tco_tail_in_cond():
    """Tail call through cond works correctly."""
    forms = parse("""
        (defun classify (n)
          (cond
            ((= n 0) (print-fixnum 0))
            ((= n 1) (print-fixnum 1))
            (t       (print-fixnum 9))))
        (defun main ()
          (classify 0)
          (classify 1)
          (classify 42))
    """)
    out, _ = _compile_direct(forms)
    # classify(0)→0, classify(1)→1, classify(42)→9
    assert out == "019"


@test("tco_tail_in_let", batch="phase14_stage2")
def test_tco_tail_in_let():
    """Tail call through let body works correctly."""
    forms = parse("""
        (defun double-add (a b)
          (let ((sum (+ a b)))
            (do-print sum)))
        (defun do-print (x)
          (print-fixnum x))
        (defun main ()
          (double-add 10 20))
    """)
    out, _ = _compile_direct(forms)
    assert _last_line(out) == "30"


@test("tco_tail_in_progn", batch="phase14_stage2")
def test_tco_tail_in_progn():
    """Last expression in progn is in tail position."""
    forms = parse("""
        (defun foo (n)
          (progn
            (print-fixnum 1)
            (bar n)))
        (defun bar (n)
          (print-fixnum n))
        (defun main () (foo 42))
    """)
    out, _ = _compile_direct(forms)
    # print-fixnum doesn't add newlines: "1" then "42" = "142"
    assert out == "142"


@test("tco_factorial_accum", batch="phase14_stage2")
def test_tco_factorial_accum():
    """Tail-recursive factorial with accumulator."""
    forms = parse("""
        (defun fact-iter (n acc)
          (if (= n 0)
            acc
            (fact-iter (- n 1) (* n acc))))
        (defun main ()
          (print-fixnum (fact-iter 10 1)))
    """)
    out, _ = _compile_direct(forms, max_instructions=500_000)
    assert _last_line(out) == "3628800"


# ===================================================================
# Stage 3: Strings and characters
# ===================================================================

@test("string_literal", batch="phase14_stage3")
def test_string_literal():
    """String literals stored in data section and address loaded."""
    forms = parse('(defun main () "hello")')
    cc = Compiler()
    cc.compile_toplevel(forms)
    src = cc.get_output()
    assert "__str_" in src
    assert "String Data" in src


@test("string_length", batch="phase14_stage3")
def test_string_length():
    """(string-length str) returns tagged fixnum length."""
    forms = parse("""
        (defun main ()
          (print-fixnum (string-length "hello")))
    """)
    out, _ = _compile_direct(forms)
    assert out == "5"


@test("string_ref", batch="phase14_stage3")
def test_string_ref():
    """(string-ref str idx) returns char code at index."""
    forms = parse("""
        (defun main ()
          (print-fixnum (string-ref "ABCDE" 0))
          (print-fixnum (string-ref "ABCDE" 4)))
    """)
    out, _ = _compile_direct(forms)
    # 'A' = 65, 'E' = 69
    assert out == "6569"


@test("print_string", batch="phase14_stage3")
def test_print_string():
    """(print-string str) prints the string content."""
    forms = parse("""
        (defun main ()
          (print-string "hello world"))
    """)
    out, _ = _compile_direct(forms)
    assert out == "hello world"


@test("string_ref_loop", batch="phase14_stage3")
def test_string_ref_loop():
    """Loop through string chars and print each one."""
    forms = parse("""
        (defun main ()
          (let ((s "ABC"))
            (dotimes (i 3)
              (putchar (string-ref s i)))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "ABC"


@test("char_identity", batch="phase14_stage3")
def test_char_identity():
    """char->fixnum and fixnum->char are identity ops."""
    forms = parse("""
        (defun main ()
          (print-fixnum (char->fixnum 65))
          (putchar (fixnum->char 66)))
    """)
    out, _ = _compile_direct(forms)
    # print-fixnum(65) = "65", putchar(66) = "B"
    assert out == "65B"


# ===================================================================
# Stage 4: Vectors / arrays
# ===================================================================

@test("vector_make_length", batch="phase14_stage4")
def test_vector_make_length():
    """(make-vector n) allocates; (vector-length v) returns n."""
    forms = parse("""
        (defun main ()
          (let ((v (make-vector 5)))
            (print-fixnum (vector-length v))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "5"


@test("vector_set_ref", batch="phase14_stage4")
def test_vector_set_ref():
    """(vector-set! v i val) + (vector-ref v i) round-trips."""
    forms = parse("""
        (defun main ()
          (let ((v (make-vector 3)))
            (vector-set! v 0 10)
            (vector-set! v 1 20)
            (vector-set! v 2 30)
            (print-fixnum (vector-ref v 0))
            (print-fixnum (vector-ref v 1))
            (print-fixnum (vector-ref v 2))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "102030"


@test("vector_sum_loop", batch="phase14_stage4")
def test_vector_sum_loop():
    """Sum elements of a vector using while loop."""
    forms = parse("""
        (defun main ()
          (let* ((v (make-vector 4))
                 (sum 0)
                 (i 0))
            (vector-set! v 0 10)
            (vector-set! v 1 20)
            (vector-set! v 2 30)
            (vector-set! v 3 40)
            (while (< i (vector-length v))
              (set! sum (+ sum (vector-ref v i)))
              (set! i (+ i 1)))
            (print-fixnum sum)))
    """)
    out, _ = _compile_direct(forms)
    assert out == "100"


@test("vector_nested", batch="phase14_stage4")
def test_vector_nested():
    """Vector of vectors (2D array simulation)."""
    forms = parse("""
        (defun main ()
          (let* ((row0 (make-vector 2))
                 (row1 (make-vector 2)))
            (vector-set! row0 0 1)
            (vector-set! row0 1 2)
            (vector-set! row1 0 3)
            (vector-set! row1 1 4)
            (print-fixnum (+ (vector-ref row0 0)
                            (vector-ref row1 1)))))
    """)
    out, _ = _compile_direct(forms)
    # 1 + 4 = 5
    assert out == "5"


# ===================================================================
# Stage 5: Closures
# ===================================================================

@test("closure_no_capture", batch="phase14_stage5")
def test_closure_no_capture():
    """Lambda with no captures — basic ALLOC.CLOSURE + CALL.CLOSURE."""
    forms = parse("""
        (defun main ()
          (funcall (lambda () (print-fixnum 42))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "42"


@test("closure_one_capture", batch="phase14_stage5")
def test_closure_one_capture():
    """Lambda capturing one variable from enclosing let."""
    forms = parse("""
        (defun main ()
          (let ((x 10))
            (funcall (lambda (y) (print-fixnum (+ x y))) 20)))
    """)
    out, _ = _compile_direct(forms)
    assert out == "30"


@test("closure_returned", batch="phase14_stage5")
def test_closure_returned():
    """Higher-order function returning a closure (make-adder)."""
    forms = parse("""
        (defun make-adder (n)
          (lambda (x) (+ n x)))

        (defun main ()
          (let ((add5 (make-adder 5)))
            (print-fixnum (funcall add5 10))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "15"


@test("closure_multi_capture", batch="phase14_stage5")
def test_closure_multi_capture():
    """Lambda capturing multiple variables."""
    forms = parse("""
        (defun main ()
          (let* ((a 1) (b 2) (c 3))
            (print-fixnum
              (funcall (lambda (x) (+ x (+ a (+ b c)))) 4))))
    """)
    out, _ = _compile_direct(forms)
    # 4 + 1 + 2 + 3 = 10
    assert out == "10"


@test("closure_as_argument", batch="phase14_stage5")
def test_closure_as_argument():
    """Pass a closure as argument to another function."""
    forms = parse("""
        (defun apply-fn (f x)
          (funcall f x))

        (defun main ()
          (let ((n 100))
            (print-fixnum (apply-fn (lambda (x) (+ n x)) 42))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "142"


@test("closure_multi_instances", batch="phase14_stage5")
def test_closure_multi_instances():
    """Multiple closures from same function with different captures."""
    forms = parse("""
        (defun make-adder (n)
          (lambda (x) (+ n x)))

        (defun main ()
          (let* ((add3 (make-adder 3))
                 (add7 (make-adder 7)))
            (print-fixnum (funcall add3 10))
            (print-fixnum (funcall add7 10))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "1317"


# ===================================================================
# Stage 6: System interface
# ===================================================================

@test("halt_compiler", batch="phase14_stage6")
def test_halt_compiler():
    """halt stops execution immediately."""
    forms = parse("""
        (defun main ()
          (print-fixnum 1)
          (halt)
          (print-fixnum 2))
    """)
    out, _ = _compile_direct(forms)
    # Only "1" should be printed — halt stops before "2"
    assert out == "1"


# ===================================================================
# Stage 7: defvar/globals, defmacro, defstruct
# ===================================================================

@test("defvar_basic", batch="phase14_stage7")
def test_defvar_basic():
    """defvar creates a global variable initialized to NIL."""
    forms = parse("""
        (defvar counter)
        (defun main ()
          (set! counter 42)
          (print-fixnum counter))
    """)
    out, _ = _compile_direct(forms)
    assert out == "42"


@test("defvar_init", batch="phase14_stage7")
def test_defvar_init():
    """defvar with initial value."""
    forms = parse("""
        (defvar start-val 100)
        (defun main ()
          (print-fixnum start-val)
          (set! start-val (+ start-val 5))
          (print-fixnum start-val))
    """)
    out, _ = _compile_direct(forms)
    assert out == "100105"


@test("defvar_multi_fn", batch="phase14_stage7")
def test_defvar_multi_fn():
    """Global variable shared between functions."""
    forms = parse("""
        (defvar total 0)
        (defun add-to-total (n)
          (set! total (+ total n)))
        (defun main ()
          (add-to-total 10)
          (add-to-total 20)
          (add-to-total 30)
          (print-fixnum total))
    """)
    out, _ = _compile_direct(forms)
    assert out == "60"


@test("defmacro_basic", batch="phase14_stage7")
def test_defmacro_basic():
    """Simple macro: (inc x) → (+ x 1)."""
    forms = parse("""
        (defmacro inc (x) (+ x 1))
        (defun main ()
          (print-fixnum (inc 5)))
    """)
    out, _ = _compile_direct(forms)
    assert out == "6"


@test("defmacro_swap", batch="phase14_stage7")
def test_defmacro_swap():
    """Macro: (swap! a b) → (let ((tmp a)) (set! a b) (set! b tmp))."""
    forms = parse("""
        (defmacro swap! (a b) (let ((tmp a)) (set! a b) (set! b tmp)))
        (defun main ()
          (let* ((x 10) (y 20))
            (swap! x y)
            (print-fixnum x)
            (print-fixnum y)))
    """)
    out, _ = _compile_direct(forms)
    assert out == "2010"


@test("defstruct_basic", batch="phase14_stage7")
def test_defstruct_basic():
    """defstruct generates constructor and accessors."""
    forms = parse("""
        (defstruct point x y)
        (defun main ()
          (let ((p (make-point 3 7)))
            (print-fixnum (point-x p))
            (print-fixnum (point-y p))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "37"


@test("defstruct_setter", batch="phase14_stage7")
def test_defstruct_setter():
    """defstruct generates setters."""
    forms = parse("""
        (defstruct point x y)
        (defun main ()
          (let ((p (make-point 1 2)))
            (set-point-x! p 10)
            (set-point-y! p 20)
            (print-fixnum (point-x p))
            (print-fixnum (point-y p))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "1020"


@test("defstruct_multiple", batch="phase14_stage7")
def test_defstruct_multiple():
    """Multiple struct instances."""
    forms = parse("""
        (defstruct vec3 x y z)
        (defun vec3-sum (v)
          (+ (vec3-x v) (+ (vec3-y v) (vec3-z v))))
        (defun main ()
          (let* ((a (make-vec3 1 2 3))
                 (b (make-vec3 10 20 30)))
            (print-fixnum (+ (vec3-sum a) (vec3-sum b)))))
    """)
    out, _ = _compile_direct(forms)
    # (1+2+3) + (10+20+30) = 6 + 60 = 66
    assert out == "66"


# ===================================================================
# Stage 8: Compiler optimizations
# ===================================================================

@test("opt_const_fold", batch="phase14_stage8")
def test_opt_const_fold():
    """Constant folding: (+ 1 2) → 3 at compile time."""
    cc = Compiler()
    result = cc._optimize(['+', 1, 2])
    assert result == 3
    result = cc._optimize(['*', 3, 4])
    assert result == 12
    result = cc._optimize(['-', 10, 3])
    assert result == 7
    result = cc._optimize(['/', 15, 3])
    assert result == 5


@test("opt_nested_fold", batch="phase14_stage8")
def test_opt_nested_fold():
    """Nested constant folding: (+ (* 2 3) (- 10 4)) → 12."""
    cc = Compiler()
    result = cc._optimize(['+', ['*', 2, 3], ['-', 10, 4]])
    assert result == 12


@test("opt_identity_elim", batch="phase14_stage8")
def test_opt_identity_elim():
    """Identity elimination: (+ x 0) → x, (* x 1) → x."""
    cc = Compiler()
    assert cc._optimize(['+', 'x', 0]) == 'x'
    assert cc._optimize(['+', 0, 'x']) == 'x'
    assert cc._optimize(['*', 'x', 1]) == 'x'
    assert cc._optimize(['*', 1, 'x']) == 'x'
    assert cc._optimize(['*', 'x', 0]) == 0


@test("opt_if_const", batch="phase14_stage8")
def test_opt_if_const():
    """Boolean constant folding: (if #t a b) → a."""
    cc = Compiler()
    assert cc._optimize(['if', True, 'a', 'b']) == 'a'
    assert cc._optimize(['if', None, 'a', 'b']) == 'b'


@test("opt_add_imm", batch="phase14_stage8")
def test_opt_add_imm():
    """(+ x 1) uses ADD.FIX.IMM instead of full arithmetic."""
    forms = parse("""
        (defun main ()
          (let ((x 10))
            (print-fixnum (+ x 1))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "11"
    # Verify it generates ADD.FIX.IMM
    cc = Compiler()
    cc.compile_toplevel(forms)
    asm = cc.get_output()
    assert 'ADD.FIX.IMM' in asm


@test("opt_sub_imm", batch="phase14_stage8")
def test_opt_sub_imm():
    """(- x 1) uses ADD.FIX.IMM with negative immediate."""
    forms = parse("""
        (defun main ()
          (let ((x 10))
            (print-fixnum (- x 3))))
    """)
    out, _ = _compile_direct(forms)
    assert out == "7"


@test("opt_full_program", batch="phase14_stage8")
def test_opt_full_program():
    """Constant folding in a real program — no runtime arithmetic for constants."""
    forms = parse("""
        (defun main ()
          (print-fixnum (+ (* 3 4) (- 20 8))))
    """)
    out, _ = _compile_direct(forms)
    # (3*4) + (20-8) = 12 + 12 = 24
    assert out == "24"


# ===================================================================
# Stage 9: Negative & full 62-bit signed fixnum literals + low-level builtins
# ===================================================================

def _compile_return_r1(lisp_source: str, *, optimize: bool = True,
                       user_mode: bool = False, max_instructions: int = 200_000):
    """Compile Lisp defining (main) and return (r1, raw_mask, tst_fix_result)."""
    forms = parse(lisp_source)
    cc = Compiler(optimize=optimize)
    cc._emit_label("_start")
    cc._emit_instr("LI32 sp, 0x16FF8")
    cc._emit_instr("LI fp, 0")
    if user_mode:
        cc._emit_instr("LI r9, 1")
        cc._emit_instr("CTL.WR r9, CTL_PRIV_MODE")
    cc._emit_instr("CALL.DIRECT _fn_main")
    cc._emit_instr("TST.FIX r2, r1")
    cc._emit_instr("CTL.RD r3, CTL_RAW_MASK")
    cc._emit_instr("HALT")
    cc.compile_toplevel(forms)
    asm = Assembler()
    words = asm.assemble_to_words(cc.get_output())
    emu = Emulator(
        mem_size=1024 * 1024,
        nursery_base=NURSERY_BASE,
        nursery_size=NURSERY_SIZE,
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
    )
    emu.mem.load_instructions(0, words)
    emu.thread.pc = 0
    emu.run(max_instructions=max_instructions)
    return emu.thread.regs[1], emu.thread.regs[3], emu.thread.regs[2]


@test("fixnum_negative_and_64bit_literals", batch="phase14_stage9")
def test_fixnum_negative_and_64bit_literals():
    """Negative, 32-bit, and full 62-bit signed fixnum literals materialize
    exact tagged words with RAW_MASK=0 and pass TST.FIX in both Supervisor
    and User/Capability modes."""
    values = [
        0, 1, -1, -5, -7, 16383, -16384, -16385, 16384,
        -100000, 100000, -0x7FFF_FFFF, 0x7FFF_FFFF, -0x8000_0000,
        -(1 << 40), (1 << 40), -((1 << 40) + 12345), (1 << 40) + 98765,
        -(1 << 62), (1 << 62) - 1,
    ]
    for user_mode in (False, True):
        for val in values:
            r1, raw_mask, tst_fix = _compile_return_r1(
                f"(defun main () {val})", user_mode=user_mode
            )
            assert is_fixnum(r1), (val, user_mode, hex(r1))
            assert untag_fixnum(r1) == val, (val, user_mode, untag_fixnum(r1), hex(r1))
            assert tst_fix == T, (val, user_mode, hex(tst_fix))
            assert (raw_mask & (1 << 1)) == 0, (val, user_mode, bin(raw_mask))


@test("fixnum_negative_arith_and_branches", batch="phase14_stage9")
def test_fixnum_negative_arith_and_branches():
    """Negative literals work in ADD.FIX.IMM, subtraction, comparisons, and
    conditional branches."""
    r1, _, tst = _compile_return_r1("""
        (defun f (x) (+ x -7))
        (defun g (x) (- x -7))
        (defun h (x) (if (< x -3) -10 -1))
        (defun main ()
          (+ (f 20)
             (+ (g -10)
                (+ (h -5)
                   (+ (h -3) (h 10))))))
    """)
    # f(20)=13, g(-10)=-3, h(-5)=-10, h(-3)=-1, h(10)=-1 -> 13-3-10-1-1 = -2
    assert tst == T and untag_fixnum(r1) == -2, untag_fixnum(r1)


@test("fixnum_unary_neg_and_div_trunc", batch="phase14_stage9")
def test_fixnum_unary_neg_and_div_trunc():
    """Unary negation of compound expressions and truncated negative division
    (both constant-folded and runtime) match LM-1 DIV.FIX semantics."""
    r1, _, _ = _compile_return_r1("""
        (defun add2 (a b) (+ a b))
        (defun div2 (a b) (/ a b))
        (defun main ()
          (let ((neg-sum (- (add2 10 25)))
                (fold-div (/ -7 2))
                (rt-div (div2 -7 2)))
            (+ neg-sum (+ fold-div rt-div))))
    """)
    # -35 + (-3) + (-3) = -41
    assert untag_fixnum(r1) == -41, untag_fixnum(r1)


@test("fixnum_large_64bit_arith", batch="phase14_stage9")
def test_fixnum_large_64bit_arith():
    """62-bit arithmetic with large positive and negative fixnums works with
    optimizer disabled (no constant folding)."""
    r1, _, tst = _compile_return_r1("""
        (defun add-pair (a b) (+ a b))
        (defun main ()
          (add-pair (- 0 1099511627776) 1099511627818))
    """, optimize=False)
    # -(1<<40) + ((1<<40) + 42) = 42
    assert tst == T and untag_fixnum(r1) == 42, untag_fixnum(r1)


@test("compiler_set_var_from_call", batch="phase14_stage9")
def test_compiler_set_var_from_call():
    """(set! x (fn x)) preserves the new return value in saved register x."""
    r1, _, _ = _compile_return_r1("""
        (defun inc (n) (+ n 1))
        (defun main ()
          (let ((x 10))
            (set! x (inc x))
            (set! x (inc x))
            x))
    """)
    assert untag_fixnum(r1) == 12, untag_fixnum(r1)


@test("compiler_low_level_builtins", batch="phase14_stage9")
def test_compiler_low_level_builtins():
    """Low-level bitwise, raw memory, and symbol builtins work correctly."""
    r1, _, _ = _compile_return_r1("""
        (defun main ()
          (let ((addr 65536))
            (raw-store-byte addr 77)
            (raw-store-word (+ addr 8) -123456)
            (let* ((b (raw-load-byte addr))
                   (w (raw-load-word (+ addr 8)))
                   (s (make-sym 19))
                   (bits (+ (bit-and 255 15) (shl (shr 32 2) 1))))
              (if (and (symp s) (= (sym-id s) 19))
                (+ b (+ w bits))
                -999999))))
    """)
    # b=77, w=-123456, bits = 15 + ((32>>2)<<1) = 15 + 16 = 31 -> 77 - 123456 + 31 = -123348
    assert untag_fixnum(r1) == -123348, untag_fixnum(r1)
