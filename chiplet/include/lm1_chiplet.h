// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
/*
 * LM-1 chiplet module: the core model's C interface.
 *
 * The library models LM-1 as the reference emulator in emu/lm1 runs it:
 * tagged words, each tile's memory, every instruction family the reference
 * implements, traps and the trap table, allocation and the write barrier,
 * the minor collection that stands in for an absent runtime, the hardware
 * threads of a tile in round-robin, and a cluster of tiles that route
 * messages to one another.  design/chiplet-module.md is the plan.  This
 * interface serves LM-1's own tests.  The same library exports
 * mp64_chiplet_create, MegaPad's chiplet module interface
 * (shared/accel/chiplet_module.h in MegaPad), through which MegaPad's
 * emulator and simulator attach the model to a chiplet port; the link's
 * functions at the end of this file reach LM-1's end of that link in a
 * model made that way, whose module's self is the model (src/link.cpp
 * describes LM-1's end).
 *
 * A model calls its host only through the callbacks of lm1c_host, or as a
 * chiplet module through MegaPad's services, and only from inside a run or
 * a step, starts no thread and reads no clock, so its results depend only
 * on its state and the calls made to it.  Models share no state, so
 * separate models may be driven from separate threads.
 *
 * Every function that takes a tile or thread index returns LM1C_BAD_INDEX
 * for one the model lacks, and LM1C_OK on success.
 */
#ifndef LM1_CHIPLET_H
#define LM1_CHIPLET_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define LM1C_API __declspec(dllexport)
#else
#define LM1C_API __attribute__((visibility("default")))
#endif

/* Raised when a function of this interface changes or is added. */
#define LM1C_INTERFACE_VERSION 7

#define LM1C_OK          0
#define LM1C_BAD_INDEX  (-1)  /* no such tile, thread, register or entry */
#define LM1C_BAD_FIELD  (-2)  /* no such field, or a field that cannot be set */
#define LM1C_BAD_RANGE  (-3)  /* an address range outside the tile's memory */
#define LM1C_BAD_VALUE  (-4)  /* an argument outside what the call accepts */

typedef struct lm1c_model lm1c_model;

/* Why a run returned. */
enum lm1c_stop {
    LM1C_STOP_BUDGET = 0,  /* it executed the instructions it was given */
    LM1C_STOP_IDLE   = 1,  /* every thread it runs has halted or stalled */
    LM1C_STOP_TRAP   = 2,  /* a trap that no handler answers stands */
    LM1C_STOP_MEMORY = 3,  /* an access fell outside the tile's memory */
    LM1C_STOP_OLDGEN = 4,  /* the collector found old-gen too full to copy */
    LM1C_STOP_HOST   = 5   /* a host callback reported a failure */
};

typedef struct lm1c_result {
    int32_t  stop;      /* enum lm1c_stop */
    uint32_t trap;      /* LM1C_STOP_TRAP: the trap's code */
    uint64_t address;   /* LM1C_STOP_MEMORY: the address outside memory;
                           LM1C_STOP_OLDGEN: the bytes the copy needed */
    uint64_t executed;  /* instructions this call counted */
    uint32_t tile;      /* the tile and thread whose instruction ended it */
    uint32_t thread;
} lm1c_result;

/* What a host callback returns. */
#define LM1C_HOST_OK        0
#define LM1C_HOST_IO_ERROR  1  /* the block device failed: r0 gets fixnum -1 */
#define LM1C_HOST_FAIL      2  /* the host failed: the run stops, LM1C_STOP_HOST */

/*
 * The emulator-level console and block traps reach the host through these
 * callbacks.  They are not part of LM-1's ISA: on the chip, I/O travels
 * the link to MegaPad.  With a null put_char or get_char there is no
 * console, so its traps are unhandled ones and stand: TRAP 0x80, 0x81 and
 * 0x9F end the run with LM1C_STOP_TRAP, as any emulator trap the model
 * lacks does.  A null block_io means no block device is attached, and
 * TRAP 0x82 answers fixnum -1 in r0, as the reference's emulator does.
 */
typedef struct lm1c_host {
    void *context;
    /* TRAP 0x80 and 0x9F on tile TILE (an index): write one character, a
       code point up to 0x1FFFFF. */
    int (*put_char)(void *context, uint32_t tile, uint32_t code_point);
    /* TRAP 0x81: read one character into *code_point, -1 at end of input. */
    int (*get_char)(void *context, uint32_t tile, int64_t *code_point);
    /* TRAP 0x82: read (write == 0) or write one block of size bytes.  A
       read fills data in full, padding past the device's end with zeros. */
    int (*block_io)(void *context, uint32_t tile, int write, uint64_t block,
                    uint8_t *data, uint64_t size);
} lm1c_host;

/* Fields of a hardware thread, read and written as 64-bit values. */
enum lm1c_thread_field {
    LM1C_THREAD_PC = 0,
    LM1C_THREAD_INSTRET,         /* the instructions the thread has retired */
    LM1C_THREAD_HALTED,          /* 0 or 1 */
    LM1C_THREAD_STALLED,         /* 0 or 1 */
    LM1C_THREAD_STALL_QUEUE,     /* the descriptor value, tile * 4 + queue, of the
                                    queue a stalled RECV waits on, or -1 */
    LM1C_THREAD_TRAP_TABLE_BASE,
    LM1C_THREAD_TRAP_CAUSE,
    LM1C_THREAD_TRAP_PC,
    LM1C_THREAD_IN_TRAP,         /* 0 or 1 */
    LM1C_THREAD_TILE_ID,
    LM1C_THREAD_THREAD_ID,
    LM1C_THREAD_SLICE_BASE,      /* where its chunk of the nursery begins; read only */
    LM1C_THREAD_PRIV_MODE,       /* 0 = Supervisor, 1 = User/Capability */
    LM1C_THREAD_SAVED_PRIV_MODE, /* saved privilege mode on trap entry */
    LM1C_THREAD_RAW_MASK,        /* 32-bit uniform raw-register mask for r0..r31 */
    LM1C_THREAD_RSP,             /* untraced raw stack pointer */
    LM1C_THREAD_RSP_BASE,        /* inclusive lower bound of raw stack */
    LM1C_THREAD_RSP_LIMIT,       /* exclusive upper bound of raw stack */
    LM1C_THREAD_FIELDS
};

/* Fields of a tile. */
enum lm1c_tile_field {
    LM1C_TILE_ID = 0,            /* read only */
    LM1C_TILE_MEM_SIZE,          /* bytes; read only */
    LM1C_TILE_THREADS,           /* read only */
    LM1C_TILE_CURRENT_THREAD,    /* the thread lm1c_run runs */
    LM1C_TILE_NURSERY_BASE,
    LM1C_TILE_NURSERY_SIZE,
    LM1C_TILE_OLDGEN_BASE,
    LM1C_TILE_OLDGEN_SIZE,
    LM1C_TILE_OLDGEN_PTR,
    LM1C_TILE_CARD_SHIFT,
    LM1C_TILE_CARD_TABLE_BASE,   /* 0: the card table lives only in the model */
    LM1C_TILE_GEN_BOUNDARY,
    LM1C_TILE_CARD_TABLE_SIZE,   /* entries; read only */
    LM1C_TILE_GC_COUNT,          /* minor collections so far */
    LM1C_TILE_INSTRUCTION_COUNT, /* instructions the core issued: its cycles, which
                                    CYCLE reads */
    LM1C_TILE_NURSERY_CHUNK,     /* bytes of the chunk a thread takes at a time; read only */
    LM1C_TILE_NURSERY_FREE,      /* the nursery's first free byte after the chunks threads hold */
    LM1C_TILE_CYCLES,            /* the cycles the timing model charged the core, which
                                    CYCLE reads */
    LM1C_TILE_OWN_MEM_SIZE,      /* bytes of the tile's own memory; the cluster's shared
                                    memory lies from there to LM1C_TILE_MEM_SIZE; read only */
    LM1C_TILE_FIELDS
};

/* The digest of the sources this library was built from, 64 hex digits:
   the SHA-256 of `sha256sum` over the Makefile, the export list, the
   headers and the sources, followed by MegaPad's chiplet_module.h, which
   the module is built against. */
LM1C_API const char *lm1c_source_digest(void);
LM1C_API uint32_t lm1c_interface_version(void);
/* The MP64_CHIPLET_ABI of the chiplet_module.h the library was built with. */
LM1C_API uint32_t lm1c_chiplet_abi(void);

/*
 * Make a model from a configuration string of comma-separated key=value
 * pairs, numbers in decimal or 0x hex with an optional K, M or G suffix
 * for KiB, MiB or GiB.  Keys and their defaults, the reference's own:
 *   tiles=1 threads=1 mem=4M tile_mem=256K tile_id=0 nursery_base=0x30000
 *   nursery_size=0x10000 oldgen_base=0x80000 oldgen_size=0x40000
 *   card_shift=6 queue_depth=512 nursery_chunk=0x1000
 * threads counts a tile's hardware threads, mem the bytes of memory each
 * tile reaches (a multiple of 8), and tile_id the first tile's ID.  Each
 * tile's own memory lies below tile_mem, at most mem and 256K unless named,
 * and the cluster's shared memory from there to mem: the same words for
 * every tile, at the same addresses (spec/05-memory-gc.md section 6).  An
 * old generation in the shared memory, as the default one lies, is the
 * cluster's, and every tile's collection promotes into it.  A thread takes the
 * nursery in chunks of nursery_chunk bytes, at most an equal slice for each
 * thread, and a fresh chunk from the nursery's free space when its chunk
 * runs out; a minor collection comes only when none is left
 * (spec/04-soc.md section 4.3).  LM-1's end of the
 * link takes these, with the RTL's parameters as defaults:
 *   load_base=0      where in the first tile's memory the image lands
 *   burst_words=8    words to a request of the boot fetch, 1 to 256
 *   lend_ranges=2    entries of the lend table, 1 to 255
 *   quanta=1         instructions a thread runs before the next one's turn
 *   lend=BASE:LENGTH a range of the first tile's memory that the runtime's
 *                    stand-in lends MegaPad for writing once the image is
 *                    in, until LM-1's runtime sends LEND entries; named
 *                    once for each range, at most lend_ranges of them.
 * The same string configures mp64_chiplet_create.  On failure lm1c_create
 * returns NULL and, given room, writes the reason to error.
 */
LM1C_API lm1c_model *lm1c_create(const char *config, char *error, size_t error_size);
LM1C_API void lm1c_destroy(lm1c_model *model);

/* Copies *host; NULL removes the console and the block device. */
LM1C_API void lm1c_set_host(lm1c_model *model, const lm1c_host *host);

LM1C_API uint32_t lm1c_tiles(const lm1c_model *model);

LM1C_API int lm1c_tile_get(const lm1c_model *model, uint32_t tile, int field,
                           uint64_t *value);
LM1C_API int lm1c_tile_set(lm1c_model *model, uint32_t tile, int field,
                           uint64_t value);
/* Performance counter INDEX of a tile's core, the one SYS_INFO 10 reads by
   that number (spec/02-isa.md section 11.6); an index past the counters is
   refused with LM1C_BAD_INDEX. */
LM1C_API int lm1c_tile_perf(const lm1c_model *model, uint32_t tile, uint32_t index,
                            uint64_t *value);

/*
 * The per-function profile (docs/profile.md).  With profile=N in the
 * configuration the model samples each core's current thread every N
 * cycles of its timing model and appends a record of each core's samples to
 * profile_file every profile_interval cycles (100000000 unless set):
 *   profile=0                cycles between samples; 0 for no profile
 *   profile_interval=100000000  cycles a record covers
 *   profile_file=PATH        the file of records, JSON lines; PATH holds no comma
 * A chiplet module reads the symbol table its boot image carries at its end;
 * lm1c_profile_symbols reads it from the SIZE bytes of an image that end
 * with one, or refuses bytes with none with LM1C_BAD_VALUE.
 * lm1c_profile_flush writes each core's record in hand, as destroying the
 * model does.
 */
LM1C_API int lm1c_profile_symbols(lm1c_model *model, const uint8_t *image, size_t size);
LM1C_API int lm1c_profile_flush(lm1c_model *model);
LM1C_API int lm1c_thread_get(const lm1c_model *model, uint32_t tile, uint32_t thread,
                             int field, uint64_t *value);
LM1C_API int lm1c_thread_set(lm1c_model *model, uint32_t tile, uint32_t thread,
                             int field, uint64_t value);
LM1C_API int lm1c_reg_get(const lm1c_model *model, uint32_t tile, uint32_t thread,
                          uint32_t reg, uint64_t *value);
LM1C_API int lm1c_reg_set(lm1c_model *model, uint32_t tile, uint32_t thread,
                          uint32_t reg, uint64_t value);
/* All 32 registers at once. */
LM1C_API int lm1c_regs_get(const lm1c_model *model, uint32_t tile, uint32_t thread,
                           uint64_t *values);
LM1C_API int lm1c_regs_set(lm1c_model *model, uint32_t tile, uint32_t thread,
                           const uint64_t *values);

/* Bytes of a tile's memory, little-endian within each word. */
LM1C_API int lm1c_mem_read(const lm1c_model *model, uint32_t tile, uint64_t address,
                           void *data, uint64_t size);
LM1C_API int lm1c_mem_write(lm1c_model *model, uint32_t tile, uint64_t address,
                            const void *data, uint64_t size);

/* A tile's header-template table, which its threads share. */
LM1C_API uint32_t lm1c_template_count(void);
LM1C_API int lm1c_template_get(const lm1c_model *model, uint32_t tile, uint32_t index,
                               uint64_t *value);
LM1C_API int lm1c_template_set(lm1c_model *model, uint32_t tile, uint32_t index,
                               uint64_t value);

/* COUNT entries of a tile's card table from entry FIRST, one byte each. */
LM1C_API int lm1c_cards_read(const lm1c_model *model, uint32_t tile, uint64_t first,
                             uint8_t *data, uint64_t count);

/* A tile's inline-cache table, keyed by call site and shape. */
LM1C_API int lm1c_ic_install(lm1c_model *model, uint32_t tile, uint64_t callsite,
                             uint64_t shape, uint64_t target);
/* Sets *count to the entries and copies at most CAPACITY of them to
   entries as (callsite, shape, target) triples, ordered by key. */
LM1C_API int lm1c_ic_entries(const lm1c_model *model, uint32_t tile, uint64_t *entries,
                             uint64_t capacity, uint64_t *count);

/* A tile's four message queues.  lm1c_queue_items copies at most CAPACITY
   values, oldest first, and sets *count to the queue's length.  A push
   onto a full queue drops its oldest value. */
LM1C_API int lm1c_queue_items(const lm1c_model *model, uint32_t tile, uint32_t queue,
                              uint64_t *values, uint64_t capacity, uint64_t *count);
LM1C_API int lm1c_queue_push(lm1c_model *model, uint32_t tile, uint32_t queue,
                             uint64_t value);

/*
 * Runs.  MAX_INSTRUCTIONS of 0 runs without a budget.  lm1c_run runs the
 * tile's current thread until it halts or stalls; lm1c_run_round_robin
 * gives each of a tile's runnable threads QUANTA instructions in turn, and
 * lm1c_run_cluster does the same over every tile, until none can run.
 * lm1c_collect runs a minor collection of the tile now.
 */
LM1C_API int lm1c_run(lm1c_model *model, uint32_t tile, uint64_t max_instructions,
                      lm1c_result *result);
LM1C_API int lm1c_run_round_robin(lm1c_model *model, uint32_t tile,
                                  uint64_t max_instructions, uint64_t quanta,
                                  lm1c_result *result);
LM1C_API int lm1c_run_cluster(lm1c_model *model, uint64_t max_instructions,
                              uint64_t quanta, lm1c_result *result);
LM1C_API int lm1c_collect(lm1c_model *model, uint32_t tile, lm1c_result *result);

/*
 * LM-1's end of the link, in a model made by mp64_chiplet_create.  The
 * link reaches the memory and the queues of the first tile.  A doorbell
 * from MegaPad arrives as fixnum(src) on queue LM1C_DOORBELL_IN_QUEUE, and
 * the link rings the participant named by each fixnum from 0 to 255 that
 * LM-1 code sends to queue LM1C_DOORBELL_OUT_QUEUE; any other word sent
 * there names no participant and is dropped.
 */
#define LM1C_LINK_TILE          0
#define LM1C_DOORBELL_IN_QUEUE  0
#define LM1C_DOORBELL_OUT_QUEUE 1

enum lm1c_boot {
    LM1C_BOOT_RESET = 0,    /* held in reset */
    LM1C_BOOT_FETCH = 1,    /* released; the image is still being fetched */
    LM1C_BOOT_RUNNING = 2,  /* the image is in and the runtime is up */
    LM1C_BOOT_FAILED = 3    /* a request or a word of the fetch failed */
};

enum lm1c_link_field {
    LM1C_LINK_BOOT = 0,          /* enum lm1c_boot */
    LM1C_LINK_BOOT_ADDR,
    LM1C_LINK_BOOT_LEN,
    LM1C_LINK_BOOT_ARG,
    LM1C_LINK_FETCHED,           /* words of the image loaded so far */
    LM1C_LINK_STOP_REQ,          /* 0 or 1 */
    LM1C_LINK_READY,             /* READY as MegaPad was last told it */
    LM1C_LINK_STOPPED,           /* STOPPED as MegaPad was last told it */
    LM1C_LINK_RANGES,            /* entries of the lend table */
    LM1C_LINK_FAULTS,            /* threads ended by a trap or a fault */
    LM1C_LINK_DOORBELLS_IN,      /* doorbells taken from MegaPad */
    LM1C_LINK_DOORBELLS_OUT,     /* doorbells rung */
    LM1C_LINK_DOORBELLS_DROPPED, /* words sent for the link that name no participant */
    LM1C_LINK_FIELDS
};

LM1C_API int lm1c_link_get(const lm1c_model *model, int field, uint64_t *value);
/* One entry of the lend table: base, exclusive limit, and the write right. */
LM1C_API int lm1c_link_range(const lm1c_model *model, uint32_t index, uint64_t *base,
                             uint64_t *limit, int *write);
/* The lend port, as LM-1's runtime uses it: install entry INDEX, or with
   WRITE 0 withdraw it.  An index past the table is refused with
   LM1C_BAD_INDEX and changes nothing, and the port takes nothing while
   LM-1 is held in reset (LM1C_BAD_VALUE). */
LM1C_API int lm1c_link_lend(lm1c_model *model, uint32_t index, uint64_t base,
                            uint64_t limit, int write);
/* How the first thread to end on a trap no handler answers, or on a
   fault, ended: a result as lm1c_run gives one, with its tile and thread. */
LM1C_API int lm1c_link_fault(const lm1c_model *model, lm1c_result *first);

/*
 * The stand-in for LM-1's runtime (src/managed.cpp), in a model made by
 * mp64_chiplet_create with runtime=1 in its configuration, which these keys
 * also size, each time in nanoseconds of LM-1's time, of which each step of
 * the module stands for its budget times unit_ns:
 *   runtime=0          1: the stand-in serves the queues the control block
 *                      that the boot argument names, and offers managed data
 *   heap_block=0x40000 bytes of the shared heap's first block, asked for
 *   queue_entries=4    entries asked for in each work queue
 *   region_bytes=4K    a core's allocation region by default
 *   window_limit=1000000 hold_limit=1000000 hold_gap=100000
 *   young_trigger=0    bytes of regions between LM-1's own young
 *                      collections; 0 for half the heap
 *   unit_ns=200        nanoseconds a unit of a step's budget stands for,
 *                      about what MegaPad's emulator and simulator give a
 *                      unit of the default budget of 64
 *   hook_id=0          the number by which lm1c_chiplet_find finds the model
 *
 * Managed data's test hooks (MegaPad's docs/managed-data.md section 15) work
 * between steps and take effect in the next one.
 */
/* The live model that mp64_chiplet_create made with hook_id ID, the most
   recent of them, or NULL.  The model stays the module's: it goes when
   MegaPad destroys the module. */
LM1C_API lm1c_model *lm1c_chiplet_find(uint64_t id);
/* A hold LM-1 takes as soon as HOLD_GAP allows: MODE 0 collects the young
   objects, 1 the whole shared heap, 2 the whole heap moving every object it
   can, and 3 collects nothing.  Once ACTIVE and its work done, it stays
   ACTIVE KEEP_NS more, or for ever with UINT64_MAX.  MODE 4 stores HELD and
   goes no further, as an LM-1 that stopped just after storing it would. */
LM1C_API int lm1c_md_hold(lm1c_model *model, uint32_t mode, uint64_t keep_ns);
/* With ON 0, LM-1 drains no store log when a core rings, as an LM-1 that
   stopped serving would leave a full one; ON 1 restores the draining. */
LM1C_API int lm1c_md_drain(lm1c_model *model, int on);
/* With ON 1, MegaPad's stop request reaches LM-1 at the moment the next
   moving hold writes MOVE reading FLIPPING, as a request made then would
   on the chip.  LM-1 answers a stop only between moves: it finishes the
   hold's moves and rewrites, writes MOVE reading FIXED, and only then
   writes nothing more and says STOPPED, the hold still ACTIVE.  The hook
   acts once; a reset clears it. */
LM1C_API int lm1c_md_stop_at_flip(lm1c_model *model, int on);
/* LM-1 writes VALUE into the word at ADDR in MegaPad's memory, as its own
   store would, through the link and its barrier. */
LM1C_API int lm1c_md_write(lm1c_model *model, uint64_t addr, uint64_t value);
/* LM-1 writes A, then B, then A again, one write a step, TIMES writes in
   all, into the word at ADDR. */
LM1C_API int lm1c_md_churn(lm1c_model *model, uint64_t addr, uint64_t a, uint64_t b,
                           uint64_t times);

/* While ON, record every word the stand-in writes across the link; the
   record, and the switch, outlive a reset of the chiplet.
   lm1c_md_trace_take copies at most CAPACITY (address, value) pairs, oldest
   first, sets *COUNT to the pairs recorded, and forgets what it copied. */
LM1C_API int lm1c_md_trace(lm1c_model *model, int on);
LM1C_API int lm1c_md_trace_take(lm1c_model *model, uint64_t *pairs, uint64_t capacity,
                                uint64_t *count);

enum lm1c_md_field {
    LM1C_MD_PHASE = 0,        /* 0 off, 1 offered, 2 granted, 3 serving, 4 failed, 5 broken */
    LM1C_MD_EPOCH,            /* holds ended */
    LM1C_MD_HOLD,             /* the hold word as LM-1 last wrote it */
    LM1C_MD_MOVE,             /* the move word as LM-1 last wrote it */
    LM1C_MD_LIVE_BYTES,       /* as the last collection found them */
    LM1C_MD_OLD_OBJECTS,      /* old objects in LM-1's index */
    LM1C_MD_YOUNG_OBJECTS,    /* young objects walked and not yet collected */
    LM1C_MD_BLOCKS,           /* blocks of the shared heap */
    LM1C_MD_HEAP_BYTES,
    LM1C_MD_FREE_BYTES,
    LM1C_MD_NOTICES,          /* NOTICE requests LM-1 sent */
    LM1C_MD_NOTICE_KIND,      /* the last one's ARG0, ARG1 and address */
    LM1C_MD_NOTICE_ARG,
    LM1C_MD_NOTICE_ADDR,
    LM1C_MD_MOVED,            /* objects moved so far */
    LM1C_MD_GROWS,            /* GROW requests MegaPad met */
    LM1C_MD_RETURNS,          /* blocks returned */
    LM1C_MD_WHY,              /* why the stand-in stopped serving, 0 while it serves */
    LM1C_MD_WHY_ADDR,
    LM1C_MD_SHAPES,           /* record kinds interned */
    LM1C_MD_CLOCK_NS,         /* LM-1's time */
    LM1C_MD_WAKES,            /* cores rung at a hold's end because they read WAITING */
    LM1C_MD_FIELDS
};
LM1C_API int lm1c_md_get(const lm1c_model *model, int field, uint64_t *value);

#ifdef __cplusplus
}
#endif

#endif /* LM1_CHIPLET_H */
