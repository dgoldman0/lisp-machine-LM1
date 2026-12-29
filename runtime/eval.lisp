; SPDX-FileCopyrightText: 2026 Daniel Goldman
; SPDX-License-Identifier: Apache-2.0
;
; LM-1 On-Chip Lisp Reader, Symbol Interner, and Metacircular Evaluator.
; Compiled with lm1.compiler.Compiler and linked with boot.s into the
; bootable LM-1 runtime image.

; Error codes returned in rt-error:
;   0 = OK
;   1 = parse error
;   2 = eval / unbound symbol or function
;   3 = arity / type error
;   4 = runtime trap / divide by zero
;   5 = out of memory (symbol table / nursery)

(defvar rt-error 0)
(defvar rt-src-pos 0)
(defvar rt-src-len 0)
(defvar rt-sym-count 0)
(defvar rt-sym-pool 0)
(defvar rt-fn-alist)
(defvar rt-last-defun)

; Memory addresses (matching boot.s):
;   SRC_BUF_BASE    = 0x1F000 = 126976
;   SYM_POOL_LIMIT  = 0x27000 = 159744
;   SYM_INDEX_BASE  = 0x27000 = 159744
;   HOST_ARGS_BASE  = 0x34000 = 212992
;   SB_SYM_BASE_CNT = 0x18B00 + 160 = 101280
;   SB_SYM_BASE_END = 0x18B00 + 168 = 101288

; Sentinel symbols (outside user symbol ID range 0..511):
;   EOF_SYM     = (make-sym 9998)
;   CLOSURE_TAG = (make-sym 9999)

(defun rt-fail (code)
  (when (= rt-error 0)
    (set! rt-error code))
  nil)

; ---------------------------------------------------------------------------
; Character classification & S-expression reader
; ---------------------------------------------------------------------------

(defun rt-is-ws (ch)
  (if (= ch 32) t
    (if (= ch 10) t
      (if (= ch 9) t
        (= ch 13)))))

(defun rt-is-delim (ch)
  (if (rt-is-ws ch) t
    (if (= ch 40) t      ; '('
      (if (= ch 41) t    ; ')'
        (if (= ch 59) t  ; ';'
          (= ch 39)))))) ; '\''

(defun rt-is-digit (ch)
  (if (>= ch 48) (<= ch 57) nil))

(defun rt-src-byte (idx)
  (raw-load-byte (+ 126976 idx)))

(defun rt-skip-ws ()
  (let ((done nil))
    (while (not done)
      (if (>= rt-src-pos rt-src-len)
        (set! done t)
        (let ((ch (rt-src-byte rt-src-pos)))
          (if (rt-is-ws ch)
            (set! rt-src-pos (+ rt-src-pos 1))
            (if (= ch 59)  ; ';' comment to end of line
              (progn
                (set! rt-src-pos (+ rt-src-pos 1))
                (while (and (< rt-src-pos rt-src-len)
                            (not (= (rt-src-byte rt-src-pos) 10)))
                  (set! rt-src-pos (+ rt-src-pos 1))))
              (set! done t)))))))
  nil)

; Compare token in SRC_BUF[start..start+len) against symbol entry at pool-ptr.
(defun rt-sym-matches (pool-ptr start len)
  (if (not (= (raw-load-byte pool-ptr) len))
    nil
    (let ((i 0) (ok t))
      (while (and ok (< i len))
        (if (= (raw-load-byte (+ pool-ptr (+ 1 i)))
               (rt-src-byte (+ start i)))
          (set! i (+ i 1))
          (set! ok nil)))
      ok)))

; Intern token SRC_BUF[start..start+len) into symbol table; return (make-sym id).
(defun rt-intern (start len)
  (if (> len 250)
    (rt-fail 1)
    (let ((id 0) (found -1))
      (while (and (< id rt-sym-count) (< found 0))
        (let ((p (raw-load-word (+ 159744 (* id 8)))))
          (if (rt-sym-matches p start len)
            (set! found id)
            (set! id (+ id 1)))))
      (if (>= found 0)
        (make-sym found)
        ; Add new symbol entry
        (if (or (>= rt-sym-count 512)
                (> (+ rt-sym-pool (+ 1 len)) 159744))
          (rt-fail 5)
          (let ((new-id rt-sym-count)
                (dst rt-sym-pool)
                (i 0))
            (raw-store-word (+ 159744 (* new-id 8)) dst)
            (raw-store-byte dst len)
            (while (< i len)
              (raw-store-byte (+ dst (+ 1 i)) (rt-src-byte (+ start i)))
              (set! i (+ i 1)))
            (set! rt-sym-pool (+ dst (+ 1 len)))
            (set! rt-sym-count (+ new-id 1))
            (make-sym new-id)))))))

; Check if token SRC_BUF[start..end) is a signed decimal integer.
(defun rt-is-int-token (start end)
  (let ((i start) (len (- end start)))
    (if (= len 0)
      nil
      (let ((c0 (rt-src-byte start)))
        (when (or (= c0 45) (= c0 43))
          (set! i (+ i 1)))
        (if (>= i end)
          nil
          (let ((ok t))
            (while (and ok (< i end))
              (if (rt-is-digit (rt-src-byte i))
                (set! i (+ i 1))
                (set! ok nil)))
            ok))))))

; Parse signed 62-bit decimal integer from SRC_BUF[start..end).
(defun rt-parse-int (start end)
  (let ((i start) (neg nil) (acc 0))
    (let ((c0 (rt-src-byte start)))
      (when (= c0 45)
        (set! neg t)
        (set! i (+ i 1)))
      (when (= c0 43)
        (set! i (+ i 1))))
    (while (and (< i end) (= rt-error 0))
      (let ((d (- (rt-src-byte i) 48)))
        (if neg
          (progn
            (if (or (< acc -461168601842738790)
                    (and (= acc -461168601842738790) (> d 4)))
              (rt-fail 1)
              (set! acc (- (* acc 10) d))))
          (progn
            (if (or (> acc 461168601842738790)
                    (and (= acc 461168601842738790) (> d 3)))
              (rt-fail 1)
              (set! acc (+ (* acc 10) d)))))
        (set! i (+ i 1))))
    acc))

; Check for literal "nil" or "t", integer, or interned symbol.
(defun rt-read-atom ()
  (let ((start rt-src-pos))
    (while (and (< rt-src-pos rt-src-len)
                (not (rt-is-delim (rt-src-byte rt-src-pos))))
      (set! rt-src-pos (+ rt-src-pos 1)))
    (let ((end rt-src-pos)
          (len (- rt-src-pos start)))
      (if (and (= len 3)
               (= (rt-src-byte start) 110)          ; 'n'
               (= (rt-src-byte (+ start 1)) 105)    ; 'i'
               (= (rt-src-byte (+ start 2)) 108))   ; 'l'
        nil
        (if (and (= len 1)
                 (= (rt-src-byte start) 116))       ; 't'
          t
          (if (rt-is-int-token start end)
            (rt-parse-int start end)
            (rt-intern start len)))))))

(defun rt-read-list ()
  (let ((head nil) (tail nil) (done nil))
    (while (and (not done) (= rt-error 0))
      (rt-skip-ws)
      (if (>= rt-src-pos rt-src-len)
        (progn (rt-fail 1) (set! done t))
        (if (= (rt-src-byte rt-src-pos) 41)  ; ')'
          (progn
            (set! rt-src-pos (+ rt-src-pos 1))
            (set! done t))
          (let ((elem (rt-read-expr)))
            (when (= rt-error 0)
              (let ((cell (cons elem nil)))
                (if (null head)
                  (progn (set! head cell) (set! tail cell))
                  (progn (set-cdr! tail cell) (set! tail cell)))))))))
    (if (= rt-error 0) head nil)))

(defun rt-read-expr ()
  (rt-skip-ws)
  (if (>= rt-src-pos rt-src-len)
    (make-sym 9998)
    (let ((ch (rt-src-byte rt-src-pos)))
      (if (= ch 40)    ; '('
        (progn
          (set! rt-src-pos (+ rt-src-pos 1))
          (rt-read-list))
        (if (= ch 41)  ; unexpected ')'
          (rt-fail 1)
          (if (= ch 39) ; '\'' -> (quote expr)
            (progn
              (set! rt-src-pos (+ rt-src-pos 1))
              (let ((sub (rt-read-expr)))
                (if (or (not (= rt-error 0)) (eq sub (make-sym 9998)))
                  (rt-fail 1)
                  (cons (make-sym 0) (cons sub nil)))))
            (rt-read-atom)))))))

; ---------------------------------------------------------------------------
; Environments, closures, and function tables
; ---------------------------------------------------------------------------

(defun rt-closurep (x)
  (if (refp x)
    (if (consp x)
      nil
      (eq (vector-ref x 0) (make-sym 9999)))
    nil))

(defun rt-make-closure (params body env)
  (let ((v (make-vector 4)))
    (vector-set! v 0 (make-sym 9999))
    (vector-set! v 1 params)
    (vector-set! v 2 body)
    (vector-set! v 3 env)
    v))

; Find binding cell (sym . val) in alist; returns cell or nil.
(defun rt-assoc (sym alist)
  (let ((cur alist) (res nil))
    (while (and (consp cur) (null res))
      (let ((pair (car cur)))
        (if (eq (car pair) sym)
          (set! res pair)
          (set! cur (cdr cur)))))
    res))

; Bind params list to vals list onto base-env; checks exact arity.
(defun rt-bind-params (params vals base-env)
  (let ((ps params) (vs vals) (env base-env))
    (while (and (consp ps) (consp vs))
      (set! env (cons (cons (car ps) (car vs)) env))
      (set! ps (cdr ps))
      (set! vs (cdr vs)))
    (if (or (consp ps) (consp vs))
      (rt-fail 3)
      env)))

(defun rt-eval-list (exprs env)
  (let ((cur exprs) (head nil) (tail nil))
    (while (and (consp cur) (= rt-error 0))
      (let ((cell (cons (rt-eval (car cur) env) nil)))
        (if (null head)
          (progn (set! head cell) (set! tail cell))
          (progn (set-cdr! tail cell) (set! tail cell))))
      (set! cur (cdr cur)))
    (if (= rt-error 0) head nil)))

(defun rt-eval-progn (forms env)
  (let ((cur forms) (val nil))
    (while (and (consp cur) (= rt-error 0))
      (set! val (rt-eval (car cur) env))
      (set! cur (cdr cur)))
    val))

; ---------------------------------------------------------------------------
; Builtin function application (sym_id 17..50)
; ---------------------------------------------------------------------------

(defun rt-expect-0 (vals)
  (if (null vals) t (progn (rt-fail 3) nil)))

(defun rt-expect-1 (vals)
  (if (and (consp vals) (null (cdr vals))) t (progn (rt-fail 3) nil)))

(defun rt-expect-2 (vals)
  (if (and (consp vals) (consp (cdr vals)) (null (cdr (cdr vals))))
    t
    (progn (rt-fail 3) nil)))

(defun rt-expect-3 (vals)
  (if (and (consp vals)
           (consp (cdr vals))
           (consp (cdr (cdr vals)))
           (null (cdr (cdr (cdr vals)))))
    t
    (progn (rt-fail 3) nil)))

(defun rt-apply-arith (id vals)
  (cond
    ; 17: + (0+ args)
    ((= id 17)
     (let ((cur vals) (acc 0))
       (while (and (consp cur) (= rt-error 0))
         (let ((v (car cur)))
           (if (fixnump v)
             (set! acc (+ acc v))
             (rt-fail 3)))
         (set! cur (cdr cur)))
       acc))
    ; 18: - (1+ args)
    ((= id 18)
     (if (not (consp vals))
       (rt-fail 3)
       (let ((first (car vals)) (rest (cdr vals)))
         (if (not (fixnump first))
           (rt-fail 3)
           (if (null rest)
             (- 0 first)
             (let ((acc first) (cur rest))
               (while (and (consp cur) (= rt-error 0))
                 (let ((v (car cur)))
                   (if (fixnump v)
                     (set! acc (- acc v))
                     (rt-fail 3)))
                 (set! cur (cdr cur)))
               acc))))))
    ; 19: * (0+ args)
    ((= id 19)
     (let ((cur vals) (acc 1))
       (while (and (consp cur) (= rt-error 0))
         (let ((v (car cur)))
           (if (fixnump v)
             (set! acc (* acc v))
             (rt-fail 3)))
         (set! cur (cdr cur)))
       acc))
    ; 20: / (2 args)
    ((= id 20)
     (if (not (rt-expect-2 vals))
       nil
       (let ((a (car vals)) (b (car (cdr vals))))
         (if (or (not (fixnump a)) (not (fixnump b)))
           (rt-fail 3)
           (if (= b 0) (rt-fail 4) (/ a b))))))
    ; 21, 22: mod / rem (2 args)
    (t
     (if (not (rt-expect-2 vals))
       nil
       (let ((a (car vals)) (b (car (cdr vals))))
         (if (or (not (fixnump a)) (not (fixnump b)))
           (rt-fail 3)
           (if (= b 0) (rt-fail 4) (mod a b))))))))

(defun rt-apply-builtin (id vals)
  (cond
    ((= id 39) vals)           ; list (0+ args)
    ((= id 45) (if (rt-expect-0 vals) (rt-tile-ready?) nil))
    ((= id 49)
     (if (not (rt-expect-3 vals))
       nil
       (let ((kid (car vals))
             (cnt (car (cdr vals)))
             (ilen (car (cdr (cdr vals)))))
         (if (or (not (fixnump kid)) (not (fixnump cnt)) (not (fixnump ilen)))
           (rt-fail 3)
           (rt-tile-score kid cnt ilen)))))
    ((or (= id 17) (= id 18) (= id 19)) (rt-apply-arith id vals))
    ((or (= id 29) (= id 30) (= id 32) (= id 33)
         (= id 36) (= id 37) (= id 38) (= id 46) (= id 50))
     (if (rt-expect-1 vals) (rt-fast-builtin-1 id (car vals)) nil))
    (t
     (if (rt-expect-2 vals)
       (rt-fast-builtin-2 id (car vals) (car (cdr vals)))
       nil))))

; ---------------------------------------------------------------------------
; Function application & special forms
; ---------------------------------------------------------------------------

(defun rt-apply (fn vals)
  (if (not (= rt-error 0))
    nil
    (if (rt-closurep fn)
      (let ((new-env (rt-bind-params (vector-ref fn 1) vals (vector-ref fn 3))))
        (if (= rt-error 0)
          (rt-eval-progn (vector-ref fn 2) new-env)
          nil))
      (if (symp fn)
        (let ((def (rt-assoc fn rt-fn-alist)))
          (if (not (null def))
            (let ((spec (cdr def)))
              (let ((new-env (rt-bind-params (car spec) vals nil)))
                (if (= rt-error 0)
                  (rt-eval-progn (cdr spec) new-env)
                  nil)))
            (let ((id (sym-id fn)))
              (if (and (>= id 17) (<= id 50))
                (rt-apply-builtin id vals)
                (rt-fail 2)))))
        (rt-fail 3)))))

(defun rt-eval-if (args env)
  (if (or (not (consp args)) (not (consp (cdr args))))
    (rt-fail 3)
    (let ((tv (rt-eval (car args) env)))
      (if (not (= rt-error 0))
        nil
        (if (null tv)
          (let ((rest (cdr (cdr args))))
            (if (consp rest) (rt-eval (car rest) env) nil))
          (rt-eval (car (cdr args)) env))))))

(defun rt-eval-cond (clauses env)
  (let ((cur clauses) (done nil) (res nil))
    (while (and (consp cur) (not done) (= rt-error 0))
      (let ((cl (car cur)))
        (if (not (consp cl))
          (progn (rt-fail 3) (set! done t))
          (let ((tv (rt-eval (car cl) env)))
            (when (and (= rt-error 0) (not (null tv)))
              (set! done t)
              (if (consp (cdr cl))
                (set! res (rt-eval-progn (cdr cl) env))
                (set! res tv))))))
      (set! cur (cdr cur)))
    res))

(defun rt-eval-let (args env)
  (if (not (consp args))
    (rt-fail 3)
    (let ((binds (car args)) (body (cdr args)) (new-env env))
      (while (and (consp binds) (= rt-error 0))
        (let ((b (car binds)))
          (if (or (not (consp b)) (not (consp (cdr b))) (not (symp (car b))))
            (rt-fail 3)
            (let ((v (rt-eval (car (cdr b)) env)))
              (when (= rt-error 0)
                (set! new-env (cons (cons (car b) v) new-env))))))
        (set! binds (cdr binds)))
      (if (= rt-error 0)
        (rt-eval-progn body new-env)
        nil))))

(defun rt-eval-let-star (args env)
  (if (not (consp args))
    (rt-fail 3)
    (let ((binds (car args)) (body (cdr args)) (cur-env env))
      (while (and (consp binds) (= rt-error 0))
        (let ((b (car binds)))
          (if (or (not (consp b)) (not (consp (cdr b))) (not (symp (car b))))
            (rt-fail 3)
            (let ((v (rt-eval (car (cdr b)) cur-env)))
              (when (= rt-error 0)
                (set! cur-env (cons (cons (car b) v) cur-env))))))
        (set! binds (cdr binds)))
      (if (= rt-error 0)
        (rt-eval-progn body cur-env)
        nil))))

(defun rt-eval-and (args env)
  (let ((cur args) (res t) (done nil))
    (while (and (consp cur) (not done) (= rt-error 0))
      (set! res (rt-eval (car cur) env))
      (when (null res) (set! done t))
      (set! cur (cdr cur)))
    res))

(defun rt-eval-or (args env)
  (let ((cur args) (res nil) (done nil))
    (while (and (consp cur) (not done) (= rt-error 0))
      (let ((v (rt-eval (car cur) env)))
        (when (and (= rt-error 0) (not (null v)))
          (set! res v)
          (set! done t)))
      (set! cur (cdr cur)))
    res))

(defun rt-eval-while (args env)
  (if (not (consp args))
    (rt-fail 3)
    (let ((test (car args)) (body (cdr args)) (go t))
      (while (and go (= rt-error 0))
        (if (null (rt-eval test env))
          (set! go nil)
          (when (= rt-error 0)
            (rt-eval-progn body env))))
      nil)))

(defun rt-eval-set (args env)
  (if (not (rt-expect-2 args))
    nil
    (let ((sym (car args)) (val (rt-eval (car (cdr args)) env)))
      (if (not (= rt-error 0))
        nil
        (let ((pair (rt-assoc sym env)))
          (if (null pair)
            (rt-fail 2)
            (progn (set-cdr! pair val) val)))))))

(defun rt-eval-defun (args)
  (if (or (not (consp args))
          (not (consp (cdr args)))
          (not (consp (cdr (cdr args)))))
    (rt-fail 3)
    (let ((name (car args))
          (params (car (cdr args)))
          (body (cdr (cdr args))))
      (if (or (not (symp name)) (and (not (null params)) (not (consp params))))
        (rt-fail 3)
        (progn
          (set! rt-fn-alist (cons (cons name (cons params body)) rt-fn-alist))
          (set! rt-last-defun name)
          name)))))

(defun rt-eval-special (id args env)
  (cond
    ((= id 0) (if (rt-expect-1 args) (car args) nil))         ; quote
    ((= id 1) (rt-eval-if args env))                          ; if
    ((= id 2) (rt-eval-cond args env))                        ; cond
    ((= id 3) (rt-eval-let args env))                         ; let
    ((= id 4) (rt-eval-let-star args env))                    ; let*
    ((= id 5) (rt-eval-and args env))                         ; and
    ((= id 6) (rt-eval-or args env))                          ; or
    ((= id 7) (rt-eval-while args env))                       ; while
    ((or (= id 8) (= id 9)) (rt-eval-progn args env))         ; progn / begin
    ((= id 10) (rt-eval-defun args))                          ; defun
    ((= id 11)                                                ; lambda
     (if (or (not (consp args)) (not (consp (cdr args))))
       (rt-fail 3)
       (rt-make-closure (car args) (cdr args) env)))
    ((= id 12)                                                ; funcall
     (if (not (consp args))
       (rt-fail 3)
       (let ((fn (rt-eval (car args) env)))
         (if (not (= rt-error 0))
           nil
           (let ((vals (rt-eval-list (cdr args) env)))
             (if (= rt-error 0) (rt-apply fn vals) nil))))))
    ((or (= id 13) (= id 14)) (rt-eval-set args env))         ; set! / setq
    ((= id 15)                                                ; when
     (if (not (consp args))
       (rt-fail 3)
       (if (null (rt-eval (car args) env))
         nil
         (if (= rt-error 0) (rt-eval-progn (cdr args) env) nil))))
    (t                                                        ; 16: unless
     (if (not (consp args))
       (rt-fail 3)
       (if (null (rt-eval (car args) env))
         (if (= rt-error 0) (rt-eval-progn (cdr args) env) nil)
         nil)))))

; Zero-allocation fast paths for 1-arg and 2-arg builtin calls in rt-eval.
(defun rt-fast-builtin-1 (id a)
  (cond
    ((or (= id 29) (= id 30)) (null a))
    ((= id 32) (if (consp a) (car a) (rt-fail 3)))
    ((= id 33) (if (consp a) (cdr a) (rt-fail 3)))
    ((= id 36) (fixnump a))
    ((= id 37) (consp a))
    ((= id 38) (atom a))
    ((= id 18) (if (fixnump a) (- 0 a) (rt-fail 3)))
    ((= id 46)
     (if (not (fixnump a)) (rt-fail 3)
       (if (null (rt-tile-mem-clear a)) (rt-fail 3) t)))
    ((= id 50)
     (if (not (fixnump a)) (rt-fail 3)
       (let ((res (rt-tile-get-i32 a))) (if (null res) (rt-fail 3) res))))
    ((= id 17) (if (fixnump a) a (rt-fail 3)))
    ((= id 19) (if (fixnump a) a (rt-fail 3)))
    ((= id 39) (cons a nil))
    (t (rt-fail 3))))

(defun rt-fast-builtin-2 (id a b)
  (cond
    ((= id 24) (eq a b))
    ((= id 31) (cons a b))
    ((= id 34) (if (consp a) (set-car! a b) (rt-fail 3)))
    ((= id 35) (if (consp a) (set-cdr! a b) (rt-fail 3)))
    ((= id 39) (cons a (cons b nil)))
    (t
     (if (or (not (fixnump a)) (not (fixnump b)))
       (rt-fail 3)
       (cond
         ((= id 17) (+ a b))
         ((= id 18) (- a b))
         ((= id 19) (* a b))
         ((= id 20) (if (= b 0) (rt-fail 4) (/ a b)))
         ((or (= id 21) (= id 22)) (if (= b 0) (rt-fail 4) (mod a b)))
         ((= id 23) (= a b))
         ((= id 25) (< a b))
         ((= id 26) (> a b))
         ((= id 27) (<= a b))
         ((= id 28) (>= a b))
         ((= id 40) (bit-and a b))
         ((= id 41) (bit-or a b))
         ((= id 42) (bit-xor a b))
         ((= id 43) (shl a b))
         ((= id 44) (shr a b))
         ((= id 47)
          (let ((res (rt-tile-put-byte a b))) (if (null res) (rt-fail 3) res)))
         ((= id 48)
          (let ((res (rt-tile-put-word a b))) (if (null res) (rt-fail 3) res)))
         (t (rt-fail 3)))))))

(defun rt-eval-builtin-call (id args env)
  (if (null args)
    (rt-apply-builtin id nil)
    (if (null (cdr args))
      (let ((a (rt-eval (car args) env)))
        (if (= rt-error 0) (rt-fast-builtin-1 id a) nil))
      (if (null (cdr (cdr args)))
        (let ((a (rt-eval (car args) env)))
          (if (not (= rt-error 0))
            nil
            (let ((b (rt-eval (car (cdr args)) env)))
              (if (= rt-error 0) (rt-fast-builtin-2 id a b) nil))))
        (if (and (= id 49) (null (cdr (cdr (cdr args)))))
          (let ((a (rt-eval (car args) env)))
            (if (not (= rt-error 0))
              nil
              (let ((b (rt-eval (car (cdr args)) env)))
                (if (not (= rt-error 0))
                  nil
                  (let ((c (rt-eval (car (cdr (cdr args))) env)))
                    (if (not (= rt-error 0))
                      nil
                      (if (or (not (fixnump a)) (not (fixnump b)) (not (fixnump c)))
                        (rt-fail 3)
                        (rt-tile-score a b c))))))))
          (let ((vals (rt-eval-list args env)))
            (if (= rt-error 0) (rt-apply-builtin id vals) nil)))))))

(defun rt-eval (expr env)
  (if (not (= rt-error 0))
    nil
    (if (or (null expr) (eq expr t) (fixnump expr))
      expr
      (if (symp expr)
        (let ((pair (rt-assoc expr env)))
          (if (not (null pair))
            (cdr pair)
            (if (not (null (rt-assoc expr rt-fn-alist)))
              expr
              (let ((id (sym-id expr)))
                (if (and (>= id 17) (<= id 50))
                  expr
                  (rt-fail 2))))))
        (if (consp expr)
          (let ((op (car expr)) (args (cdr expr)))
            (if (and (symp op) (<= (sym-id op) 16))
              (rt-eval-special (sym-id op) args env)
              (if (and (symp op)
                       (>= (sym-id op) 17)
                       (<= (sym-id op) 50)
                       (null (rt-assoc op rt-fn-alist)))
                (rt-eval-builtin-call (sym-id op) args env)
                (let ((vals (rt-eval-list args env)))
                  (if (not (= rt-error 0))
                    nil
                    (if (symp op)
                      (let ((def (rt-assoc op rt-fn-alist)))
                        (if (not (null def))
                          (rt-apply op vals)
                          (let ((pair (rt-assoc op env)))
                            (if (not (null pair))
                              (rt-apply (cdr pair) vals)
                              (rt-fail 2)))))
                      (let ((fn (rt-eval op env)))
                        (if (= rt-error 0) (rt-apply fn vals) nil))))))))
          expr)))))

; ---------------------------------------------------------------------------
; Top-level entry called from boot.s for TASK_OP_EVAL_LISP
;   src-len: fixnum byte length of source in SRC_BUF_BASE
;   arg0:    tagged value (used when argc == 1)
;   argc:    fixnum (0 = return last form; 1 = invoke last defun with [arg0];
;                    2..8 = invoke last defun with argc words from HOST_ARGS_BASE)
; ---------------------------------------------------------------------------

(defun rt-build-host-args (argc)
  (let ((i (- argc 1)) (acc nil))
    (while (>= i 0)
      (set! acc (cons (raw-load-word (+ 212992 (* i 8))) acc))
      (set! i (- i 1)))
    acc))

(defun rt-eval-request (src-len arg0 argc)
  ; Reset per-request reader, symbol table (preserving pre-interned 0..50),
  ; defun table, and error status.
  (set! rt-error 0)
  (set! rt-src-pos 0)
  (set! rt-src-len src-len)
  (set! rt-sym-count (raw-load-word 101280))
  (set! rt-sym-pool (raw-load-word 101288))
  (set! rt-fn-alist nil)
  (set! rt-last-defun nil)

  ; Read and evaluate all top-level forms in sequence.
  (let ((last-val nil) (done nil))
    (while (and (not done) (= rt-error 0))
      (let ((form (rt-read-expr)))
        (if (not (= rt-error 0))
          (set! done t)
          (if (eq form (make-sym 9998))
            (set! done t)
            (set! last-val (rt-eval form nil))))))

    ; Dispatch return mode per ARG1 (argc).
    (if (not (= rt-error 0))
      nil
      (if (= argc 0)
        last-val
        (if (null rt-last-defun)
          (rt-fail 2)
          (if (= argc 1)
            (rt-apply rt-last-defun (cons arg0 nil))
            (rt-apply rt-last-defun (rt-build-host-args argc))))))))
